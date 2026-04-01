#include <Arduino.h>
#include <Wire.h> // For I2C reset workaround
#include "imxrt.h"
#include "spi.h"
#include <stdint.h>

// Pin definitions for Teensy 4.1
// LPSPI3 Pins (avoiding damaged Pin 12):
//   MOSI (Pin 26) = GPIO_B1_02
//   MISO (Pin 39) = GPIO_B1_03
//   SCK  (Pin 27) = GPIO_B1_01
//   CS1  (Pin 19) = GPIO_B0_01 (IMU)
//   CS2  (Pin 15) = GPIO_AD_B1_07 (Barometer)

#define CS_IMU_PIN 19  // GPIO_B0_01
#define CS_BARO_PIN 15 // GPIO_AD_B1_07

// Base address for LPSPI3
#define LPSPI3_BASE ((IMXRT_LPSPI_t *)IMXRT_LPSPI3_ADDRESS)
static IMXRT_LPSPI_t *const spi = LPSPI3_BASE;

// GPIO for chip selects
// Pin 19 is on GPIO2 (GPIO_B0_01)
// Pin 15 is on GPIO1 (GPIO_AD_B1_07)
#define GPIO1_DR (*(volatile uint32_t *)0x401B8000)
#define GPIO1_GDIR (*(volatile uint32_t *)0x401B8004)
#define GPIO2_DR (*(volatile uint32_t *)0x401BC000)
#define GPIO2_GDIR (*(volatile uint32_t *)0x401BC004)

// Pin bit positions
#define CS_IMU_BIT 1   // Pin 19 = GPIO_B0_01 = GPIO2_IO01
#define CS_BARO_BIT 23 // Pin 15 = GPIO_AD_B1_07 = GPIO1_IO23

#ifndef CCM_CCGR_ON
#define CCM_CCGR_ON 3
#endif

void SPI_Driver::init(void)
{
    // Enable Clock for LPSPI3
    CCM_CCGR1 = (CCM_CCGR1 & ~CCM_CCGR1_LPSPI3(3)) | CCM_CCGR1_LPSPI3(CCM_CCGR_ON);

    // Configure Pins

    // Configure Pin 27 (SCK) - GPIO_B1_01
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_01 = 1; // ALT1 = LPSPI3_SCK
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_01 =
        IOMUXC_PAD_DSE(6) |   // Drive strength
        IOMUXC_PAD_SPEED(2) | // Medium speed
        IOMUXC_PAD_SRE;       // Fast slew rate

    // Configure Pin 26 (MOSI) - GPIO_B1_02
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_02 = 1; // ALT1 = LPSPI3_SDO
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_02 =
        IOMUXC_PAD_DSE(6) |
        IOMUXC_PAD_SPEED(2) |
        IOMUXC_PAD_SRE;

    // Configure Pin 39 (MISO) - GPIO_B1_03
    // CRITICAL: For MPU9250, this is also the AD0 pin which must be HIGH for SPI mode
    // We enable strong pull-up to ensure AD0 is HIGH at power-up
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_03 = 1; // ALT1 = LPSPI3_SDI
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_03 =
        IOMUXC_PAD_DSE(7) | // Maximum drive strength
        IOMUXC_PAD_SPEED(2) |
        IOMUXC_PAD_PKE |    // Pull/keeper enable
        IOMUXC_PAD_PUE |    // Pull enable
        IOMUXC_PAD_PUS(3) | // 100K pull UP (was 2=47K, now 3=100K for stronger pull)
        IOMUXC_PAD_HYS;     // Hysteresis

    // Select MISO input (LPSPI3_SDI)
    IOMUXC_LPSPI3_SDI_SELECT_INPUT = 1; // GPIO_B1_03

    // Configure Baro CS pin (Pin 15)
    GPIO1_GDIR |= (1 << CS_BARO_BIT); // Pin 15 as output
    GPIO1_DR |= (1 << CS_BARO_BIT);   // BARO HIGH (inactive)

    // Release IMU CS (Pin 19) to HIGH (deselected)
    GPIO2_DR |= (1 << CS_IMU_BIT);
    delay(50); // Delay for MPU9250 to stabilize

    // Configure Peripheral

    // Software Reset
    spi->CR = LPSPI_CR_RST;
    delayMicroseconds(10);
    spi->CR = 0;

    // Module MUST be disabled for configuration
    // Ensure MEN bit is clear
    spi->CR = 0;

    // Configure clock control register (module must be disabled)
    // SCKDIV=4 gives ~10 MHz SPI clock (600MHz / (4+2) / 2)
    spi->CCR = LPSPI_CCR_SCKDIV(4) | LPSPI_CCR_DBT(4);

    // Configure as master (module must be disabled)
    spi->CFGR1 = LPSPI_CFGR1_MASTER | LPSPI_CFGR1_SAMPLE;

    // Configure FIFO control (module must be disabled)
    spi->FCR = LPSPI_FCR_RXWATER(0) | LPSPI_FCR_TXWATER(0);

    // Configure transmit control: 8-bit frame, SPI Mode 3 (CPOL=1, CPHA=1)
    // NOTE: TCR can be written while module is enabled OR disabled
    // Using CONT=1 for continuous transfer (CS controlled by software)
    spi->TCR = LPSPI_TCR_FRAMESZ(7) |  // 8-bit frames (7+1)
               LPSPI_TCR_CPOL |        // Clock polarity = 1
               LPSPI_TCR_CPHA |        // Clock phase = 1
               LPSPI_TCR_PRESCALE(1) | // Prescaler divide by 2
               LPSPI_TCR_PCS(3) |      // PCS3 (all PCS lines, use software CS instead)
               LPSPI_TCR_CONT;         // Continuous transfer - don't toggle PCS

    // NOW enable the module
    spi->CR = LPSPI_CR_MEN;
    delayMicroseconds(10);

    // Clear the FIFOs (can only be done when module is enabled)
    spi->CR = LPSPI_CR_MEN | LPSPI_CR_RTF | LPSPI_CR_RRF;
    delayMicroseconds(1);
    spi->CR = LPSPI_CR_MEN;

    // Clear all error/status flags by writing 1s to W1C bits
    spi->SR = 0x00003F00; // Clear TEF, REF, DMF, WCF, FCF, TCF flags

    deselectAll();
}

void SPI_Driver::deselectAll(void)
{
    // Both CS lines HIGH (inactive)
    GPIO2_DR |= (1 << CS_IMU_BIT);  // IMU HIGH (GPIO2)
    GPIO1_DR |= (1 << CS_BARO_BIT); // BARO HIGH (GPIO1)
    // GPIO write operations provide sufficient delay
}

uint8_t SPI_Driver::transfer(uint8_t data)
{
    while (!(spi->SR & LPSPI_SR_TDF))
        ;

    spi->TDR = data;

    while (!(spi->SR & LPSPI_SR_RDF))
        ;

    return spi->RDR;
}

void SPI_Driver::transfer(uint8_t *txBuffer, uint8_t *rxBuffer, uint16_t length)
{
    // Clear any stale data in FIFOs before transfer
    spi->CR = LPSPI_CR_MEN | LPSPI_CR_RTF | LPSPI_CR_RRF;
    spi->CR = LPSPI_CR_MEN;

    // Small delay to let FIFOs clear
    delayMicroseconds(10);

    // Read and discard any stale data in RX FIFO
    while (spi->SR & LPSPI_SR_RDF)
    {
        (void)spi->RDR;
    }

    for (uint16_t i = 0; i < length; i++)
    {
        // Wait for TDF (Transmit Data Flag) to be set
        // TDF is set when there's room in the TX FIFO (< 4 words)
        uint32_t timeout = 0;
        while (!(spi->SR & LPSPI_SR_TDF))
        {
            if (++timeout > 1000000)
            {
                return;
            }
        }

        // Write to transmit data register
        uint8_t tx = txBuffer ? txBuffer[i] : 0xFF;
        spi->TDR = tx;

        // Wait for receive data
        timeout = 0;
        while (!(spi->SR & LPSPI_SR_RDF))
        {
            // Check for errors
            if (spi->SR & (1 << 9)) // TEF - Transmit Error Flag
            {
                return;
            }

            if (++timeout > 1000000)
            {
                return;
            }
        }

        // Read from receive FIFO
        if (rxBuffer)
        {
            rxBuffer[i] = spi->RDR;
        }
        else
        {
            (void)spi->RDR; // Discard data
        }
    }
}

void SPI_Driver::selectIMU(void)
{
    // Deselect barometer (GPIO1), select IMU (GPIO2)
    GPIO1_DR |= (1 << CS_BARO_BIT); // BARO HIGH
    asm volatile("nop");            // Small delay
    GPIO2_DR &= ~(1 << CS_IMU_BIT); // IMU LOW
}

void SPI_Driver::selectBaro(void)
{
    // Deselect IMU (GPIO2), select barometer (GPIO1)
    GPIO2_DR |= (1 << CS_IMU_BIT);   // IMU HIGH
    asm volatile("nop");             // Small delay
    GPIO1_DR &= ~(1 << CS_BARO_BIT); // BARO LOW
}