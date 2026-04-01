#include <Arduino.h>
#include "uart.h"
#include "imxrt.h"
#include <stdint.h>

// Circular buffer for incoming CRSF data
#define RX_BUFFER_SIZE 256 // Must be power of 2 for efficient wrapping
static volatile uint8_t rxBuffer[RX_BUFFER_SIZE];
static volatile uint16_t rxHead = 0; // Write position (ISR writes here)
static volatile uint16_t rxTail = 0; // Read position (application reads here)
volatile uint32_t isrCount = 0;

// ---- WATER register masks ----
#define LPUART_WATER_RXWATER_MASK (0xFFu) // bits [7:0] for RX watermark

// ---- BAUD local masks (Teensy header lacks *_MASK) ----
#define BAUD_SBR_CLEAR (0x00001FFFu) // bits [12:0]
#define BAUD_OSR_CLEAR (0x1Fu << 24) // bits [28:24]

// ---- UART root freq reader from CSCDR1 ----
#define UART_CLK_PODF_POS 0u
#define UART_CLK_PODF_MASK 0x3Fu
#define UART_CLK_SEL_POS 6u
#define UART_CLK_SEL_MASK 0x1u

#ifndef CCM_CCGR_ON
#define CCM_CCGR_ON 3
#endif
#ifndef CCM_CCGR3_LPUART6_MASK
#define CCM_CCGR3_LPUART6_MASK CCM_CCGR3_LPUART6(3)
#endif

// NVIC register addresses for LPUART6 (IRQ 25, not 20!)
#define NVIC_ISER0 (*(volatile uint32_t *)0xE000E100)
#define NVIC_IPR6 (*(volatile uint32_t *)0xE000E418) // Changed from IPR5

static inline uint32_t uart_root_freq_hz(void)
{
    uint32_t c = CCM_CSCDR1;
    uint32_t podf = (c >> UART_CLK_PODF_POS) & UART_CLK_PODF_MASK; // 0..63
    uint32_t sel = (c >> UART_CLK_SEL_POS) & UART_CLK_SEL_MASK;    // 0/1
    uint32_t src = (sel == 0u) ? 80000000u : 24000000u;
    return src / (podf + 1u);
}

static void lpuart_set_baud(IMXRT_LPUART_t *uart, uint32_t srcHz, uint32_t baud)
{
    // Disable TX/RX while reconfiguring
    uart->CTRL &= ~(LPUART_CTRL_TE | LPUART_CTRL_RE);

    // Search OSR=4..32, round SBR, pick smallest error
    uint32_t bestOsr = 16, bestSbr = 1, bestErr = 0xFFFFFFFFu;
    for (uint32_t osr = 4; osr <= 32; ++osr)
    {
        uint32_t sbr = srcHz / (baud * osr);
        if (sbr == 0)
            sbr = 1;

        uint32_t calc0 = srcHz / (osr * sbr);
        uint32_t err0 = (calc0 > baud) ? (calc0 - baud) : (baud - calc0);

        uint32_t calc1 = srcHz / (osr * (sbr + 1));
        uint32_t err1 = (calc1 > baud) ? (calc1 - baud) : (baud - calc1);

        if (err1 < err0)
        {
            sbr++;
            err0 = err1;
        }

        if (err0 < bestErr)
        {
            bestErr = err0;
            bestOsr = osr;
            bestSbr = sbr;
        }
    }

    // Clear OSR, SBR, BOTHEDGE, SBNS; then set OSR & SBR
    uint32_t b = uart->BAUD;
    b &= ~(BAUD_OSR_CLEAR | BAUD_SBR_CLEAR | LPUART_BAUD_BOTHEDGE | LPUART_BAUD_SBNS);
    b |= LPUART_BAUD_OSR(bestOsr - 1); // writer macro from imxrt.h
    b |= LPUART_BAUD_SBR(bestSbr);     // writer macro from imxrt.h
    if (bestOsr <= 7)
        b |= LPUART_BAUD_BOTHEDGE; // only for OSR 4..7
    uart->BAUD = b;

    // Force 8N1 explicitly
    uart->BAUD &= ~LPUART_BAUD_M10; // 8-bit (no 10-bit)
    uart->CTRL &= ~(LPUART_CTRL_PE | LPUART_CTRL_M);

    // Re-enable TX/RX
    uart->CTRL |= (LPUART_CTRL_TE | LPUART_CTRL_RE);
}

extern "C" void lpuart6_isr(void)
{
    uint32_t stat = IMXRT_LPUART6.STAT;

    if (stat & LPUART_STAT_RDRF)
    {
        isrCount++;
        uint8_t data = IMXRT_LPUART6.DATA;

        // Add debug: print first 20 bytes
        static int count = 0;
        if (count < 20)
        {
            Serial.print("0x");
            Serial.print(data, HEX);
            Serial.print(" ");
            count++;
            if (count == 20)
                Serial.println();
        }

        uint16_t nextHead = (rxHead + 1) & (RX_BUFFER_SIZE - 1);
        if (nextHead != rxTail)
        {
            rxBuffer[rxHead] = data;
            rxHead = nextHead;
        }
    }

    // Clear any error flags (moved outside RDRF check)
    if (stat & (LPUART_STAT_OR | LPUART_STAT_NF | LPUART_STAT_FE | LPUART_STAT_PF))
    {
        IMXRT_LPUART6.STAT = stat & (LPUART_STAT_OR | LPUART_STAT_NF |
                                     LPUART_STAT_FE | LPUART_STAT_PF);
    }
}

void UART_Driver::init(void)
{

    /* Configure 0/1 Pins associated with the correct pad to handle TX RX, set correct electricals and DAISY */
    // Configure Pin 0 (GPIO_AD_B0_02) and Pin 1 (GPIO_AD_B0_03) for LPUART6
    // Configure both pins
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_02 = 2; // Pin 0 - TX
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_03 = 2; // Pin 1 - RX

    // Pin 0 (TX) - simple config
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_02 =
        IOMUXC_PAD_DSE(6) |
        IOMUXC_PAD_SPEED(2) |
        IOMUXC_PAD_SRE;

    // Pin 1 (RX) - with pull-up for receiving
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_03 =
        IOMUXC_PAD_DSE(6) |
        IOMUXC_PAD_SPEED(2) |
        IOMUXC_PAD_PKE |
        IOMUXC_PAD_PUE |
        IOMUXC_PAD_PUS(3) |
        IOMUXC_PAD_HYS |
        IOMUXC_PAD_SRE;

    // Select Pin 1 (GPIO_AD_B0_03) as LPUART6 RX input
    IOMUXC_LPUART6_RX_SELECT_INPUT = 1; // ✓ Changed to 1!

    // Enable Clock
    CCM_CCGR3 = (CCM_CCGR3 & ~CCM_CCGR3_LPUART6_MASK) | CCM_CCGR3_LPUART6(CCM_CCGR_ON);

    // Activate Reset Module
    IMXRT_LPUART6.GLOBAL |= LPUART_GLOBAL_RST;
    IMXRT_LPUART6.GLOBAL &= ~LPUART_GLOBAL_RST;

    // Flush FIFO
    IMXRT_LPUART6.FIFO |= LPUART_FIFO_RXFLUSH | LPUART_FIFO_TXFLUSH;

    // Set Baud
    const uint32_t srcHz = uart_root_freq_hz(); // should read back ~80 MHz
    lpuart_set_baud(&IMXRT_LPUART6, srcHz, 416666u);

    // Enable FIFO
    IMXRT_LPUART6.FIFO |= LPUART_FIFO_RXFE | LPUART_FIFO_TXFE;

    // Set FIFO Watermark to 1
    IMXRT_LPUART6.WATER = (IMXRT_LPUART6.WATER & ~LPUART_WATER_RXWATER_MASK) | LPUART_WATER_RXWATER(1);

    // Set priority for IRQ 25 (LPUART6)
    // IRQ 25 is in IPR6 (IRQs 24-27), bits [15:8]
    NVIC_IPR6 = (NVIC_IPR6 & ~(0xFF << 8)) | (0x80 << 8);

    // Enable IRQ 25 in NVIC (set bit 25 of ISER0)
    NVIC_ISER0 = (1 << 25);

    // Write ISR address to vector table
    uint32_t *vector_table = (uint32_t *)SCB_VTOR;
    vector_table[16 + 25] = (uint32_t)&lpuart6_isr; // IRQ 25!

    // Enable Receiver Interrupt
    IMXRT_LPUART6.CTRL |= LPUART_CTRL_RIE;

    // 8 bit words, no word length change
    IMXRT_LPUART6.BAUD &= ~LPUART_BAUD_M10;
}

bool UART_Driver::available(void)
{
    return (rxHead != rxTail);
}

bool UART_Driver::read(uint8_t *data)
{
    if (rxHead == rxTail)
    {
        return false; // No data available
    }

    *data = rxBuffer[rxTail];
    rxTail = (rxTail + 1) & (RX_BUFFER_SIZE - 1);

    return true;
}
