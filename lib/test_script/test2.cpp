#include <Arduino.h>

void setup()
{
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n===== SERIAL1 CONFIGURATION TEST =====\n");

    // Start Serial1 (Arduino's UART library)
    Serial1.begin(420000);
    delay(100);

    Serial.println("After Serial1.begin(420000):");
    Serial.println("\nLPUART6 Registers:");
    Serial.print("  CTRL: 0x");
    Serial.println(IMXRT_LPUART6.CTRL, HEX);

    Serial.print("  BAUD: 0x");
    Serial.println(IMXRT_LPUART6.BAUD, HEX);
    Serial.print("    SBR: ");
    Serial.println(IMXRT_LPUART6.BAUD & 0x1FFF);
    Serial.print("    OSR: ");
    Serial.println((IMXRT_LPUART6.BAUD >> 24) & 0x1F);

    Serial.print("  FIFO: 0x");
    Serial.println(IMXRT_LPUART6.FIFO, HEX);

    Serial.print("  WATER: 0x");
    Serial.println(IMXRT_LPUART6.WATER, HEX);

    Serial.println("\nPin Configuration:");
    Serial.print("  GPIO_AD_B0_02 MUX: 0x");
    Serial.println(IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_02, HEX);
    Serial.print("  GPIO_AD_B0_03 MUX: 0x");
    Serial.println(IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_03, HEX);
    Serial.print("  RX SELECT INPUT: 0x");
    Serial.println(IOMUXC_LPUART6_RX_SELECT_INPUT, HEX);

    Serial.println("\n===== Reading from Serial1 =====");
    Serial.println("(Receiver should be connected and transmitting)\n");
}

void loop()
{
    static unsigned long byteCount = 0;
    static unsigned long lastReport = 0;

    // Read from Serial1 (Arduino library)
    while (Serial1.available())
    {
        uint8_t byte = Serial1.read();
        byteCount++;

        if (byteCount <= 200)
        {
            if ((byteCount - 1) % 16 == 0)
            {
                Serial.print("\n");
                Serial.print(byteCount - 1);
                Serial.print(": ");
            }
            if (byte < 0x10)
                Serial.print("0");
            Serial.print(byte, HEX);
            Serial.print(" ");
        }
    }

    if (millis() - lastReport > 2000)
    {
        lastReport = millis();

        Serial.print("\n[");
        Serial.print(millis() / 1000);
        Serial.print("s] Serial1 bytes: ");
        Serial.println(byteCount);

        if (byteCount == 0)
        {
            Serial.println("  NO DATA from Serial1 either!");
            Serial.println("  → Receiver not transmitting or wiring issue");
        }
        else
        {
            Serial.println("  ✓ Serial1 is receiving data!");
            Serial.println("  → Our UART driver config must be different");
        }

        // Also check raw registers
        Serial.print("  STAT: 0x");
        Serial.print(IMXRT_LPUART6.STAT, HEX);
        Serial.print(" | FIFO count: ");
        Serial.println((IMXRT_LPUART6.WATER >> 24) & 0x7);
    }

    digitalWrite(LED_BUILTIN, (millis() / 250) % 2);
}