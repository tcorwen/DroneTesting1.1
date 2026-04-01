#include <stdint.h>
#include "uart.h"
extern UART_Driver uart;
#include <Arduino.h>

// CRSF Protocol Constants
#define CRSF_SYNC_BYTE 0xC8
#define CRSF_FRAME_SIZE_MAX 64
#define CRSF_PAYLOAD_SIZE_MAX 62
#define CRSF_FRAME_RC_CHANNELS 0x16

// CRSF packet structure
#define CRSF_FRAME_HEADER_SIZE 2 // Type + Length
#define CRSF_FRAME_CRC_SIZE 1
#define CRSF_FRAME_NOT_COUNTED_BYTES 2 // Sync + Length

// RC Channels packed format
#define CRSF_RC_CHANNEL_COUNT 16
#define CRSF_CHANNEL_VALUE_MIN 172  // CRSF protocol min
#define CRSF_CHANNEL_VALUE_MID 992  // CRSF protocol mid
#define CRSF_CHANNEL_VALUE_MAX 1811 // CRSF protocol max

// Our target PWM range
#define PWM_MIN 1000
#define PWM_MID 1500
#define PWM_MAX 2000

// CRSF frame parsing state machine
enum CRSFState
{
    CRSF_WAIT_SYNC,
    CRSF_GET_LENGTH,
    CRSF_GET_TYPE,
    CRSF_GET_PAYLOAD,
    CRSF_GET_CRC
};

// Global variables for CRSF parsing
static CRSFState crsfState = CRSF_WAIT_SYNC;
static uint8_t crsfFrame[CRSF_FRAME_SIZE_MAX];
static uint8_t crsfFramePosition = 0;
static uint8_t crsfFrameLength = 0;
uint16_t crsfChannels[CRSF_RC_CHANNEL_COUNT];
unsigned long lastCRSFPacket = 0;

// CRC8 calculation for CRSF (DVB-S2 polynomial)
static uint8_t crsf_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ 0xD5;
            }
            else
            {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

// Unpack 11-bit RC channels from CRSF packet (16 channels packed into 22 bytes)
static void crsfUnpackChannels(const uint8_t *payload)
{
    // CRSF uses 11 bits per channel, packed sequentially
    crsfChannels[0] = ((payload[0] | payload[1] << 8) & 0x07FF);
    crsfChannels[1] = ((payload[1] >> 3 | payload[2] << 5) & 0x07FF);
    crsfChannels[2] = ((payload[2] >> 6 | payload[3] << 2 | payload[4] << 10) & 0x07FF);
    crsfChannels[3] = ((payload[4] >> 1 | payload[5] << 7) & 0x07FF);
    crsfChannels[4] = ((payload[5] >> 4 | payload[6] << 4) & 0x07FF);
    crsfChannels[5] = ((payload[6] >> 7 | payload[7] << 1 | payload[8] << 9) & 0x07FF);
    crsfChannels[6] = ((payload[8] >> 2 | payload[9] << 6) & 0x07FF);
    crsfChannels[7] = ((payload[9] >> 5 | payload[10] << 3) & 0x07FF);
    crsfChannels[8] = ((payload[11] | payload[12] << 8) & 0x07FF);
    crsfChannels[9] = ((payload[12] >> 3 | payload[13] << 5) & 0x07FF);
    crsfChannels[10] = ((payload[13] >> 6 | payload[14] << 2 | payload[15] << 10) & 0x07FF);
    crsfChannels[11] = ((payload[15] >> 1 | payload[16] << 7) & 0x07FF);
    crsfChannels[12] = ((payload[16] >> 4 | payload[17] << 4) & 0x07FF);
    crsfChannels[13] = ((payload[17] >> 7 | payload[18] << 1 | payload[19] << 9) & 0x07FF);
    crsfChannels[14] = ((payload[19] >> 2 | payload[20] << 6) & 0x07FF);
    crsfChannels[15] = ((payload[20] >> 5 | payload[21] << 3) & 0x07FF);
}

// Convert CRSF channel value (172-1811) to PWM (1000-2000)
static unsigned long crsfToPWM(uint16_t crsfValue)
{
    // Map CRSF range to PWM range
    // CRSF: 172-1811 (range of 1639)
    // PWM: 1000-2000 (range of 1000)

    // Constrain input
    if (crsfValue < CRSF_CHANNEL_VALUE_MIN)
        crsfValue = CRSF_CHANNEL_VALUE_MIN;
    if (crsfValue > CRSF_CHANNEL_VALUE_MAX)
        crsfValue = CRSF_CHANNEL_VALUE_MAX;

    // Linear mapping
    return PWM_MIN + ((crsfValue - CRSF_CHANNEL_VALUE_MIN) * (PWM_MAX - PWM_MIN)) /
                         (CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MIN);
}

// Process one byte from CRSF stream
static bool crsfProcessByte(uint8_t byte)
{
    switch (crsfState)
    {
    case CRSF_WAIT_SYNC:
        if (byte == CRSF_SYNC_BYTE)
        {
            crsfFramePosition = 0;
            crsfState = CRSF_GET_LENGTH;
        }
        break;

    case CRSF_GET_LENGTH:
        crsfFrameLength = byte;
        // Validate length (type + payload + CRC)
        if (crsfFrameLength > CRSF_PAYLOAD_SIZE_MAX || crsfFrameLength < 3)
        {
            crsfState = CRSF_WAIT_SYNC;
        }
        else
        {
            crsfFrame[crsfFramePosition++] = byte; // Store length at position 0
            crsfState = CRSF_GET_TYPE;
        }
        break;

    case CRSF_GET_TYPE:
        crsfFrame[crsfFramePosition++] = byte; // Store type at position 1
        crsfState = CRSF_GET_PAYLOAD;
        break;

    case CRSF_GET_PAYLOAD:
        crsfFrame[crsfFramePosition++] = byte;
        // Length byte counts: type + payload + CRC
        // We've stored: length[0], type[1], and now payload bytes
        // When crsfFramePosition == crsfFrameLength, we have everything except CRC
        if (crsfFramePosition >= crsfFrameLength)
        {
            crsfState = CRSF_GET_CRC;
        }
        break;

    case CRSF_GET_CRC:
    {
        // CRC is calculated over type + payload (NOT length, NOT CRC itself)
        // That's crsfFrame[1] through crsfFrame[crsfFrameLength - 1]
        uint8_t crc_calc = crsf_crc8(&crsfFrame[1], crsfFrameLength - 1);
        uint8_t crc_recv = byte;

        static uint32_t totalPackets = 0;
        static uint32_t crcFails = 0;
        totalPackets++;

        if (crc_calc == crc_recv)
        {
            // CRC valid - check if it's an RC channels frame
            if (crsfFrame[1] == CRSF_FRAME_RC_CHANNELS)
            {
                crsfUnpackChannels(&crsfFrame[2]); // Payload starts at position 2
                lastCRSFPacket = micros();
                crsfState = CRSF_WAIT_SYNC;
                return true;
            }
        }
        else
        {
            crcFails++;

            // Debug first 10 failures
            static int debugCount = 0;
            if (debugCount < 10)
            {
                Serial.print("CRC FAIL #");
                Serial.print(debugCount + 1);
                Serial.print(" Len=");
                Serial.print(crsfFrameLength);
                Serial.print(" Frame: ");
                for (int i = 0; i <= crsfFrameLength; i++)
                {
                    Serial.print("0x");
                    if (crsfFrame[i] < 0x10)
                        Serial.print("0");
                    Serial.print(crsfFrame[i], HEX);
                    Serial.print(" ");
                }
                Serial.print("| Calc: 0x");
                Serial.print(crc_calc, HEX);
                Serial.print(" Recv: 0x");
                Serial.println(crc_recv, HEX);
                debugCount++;
            }

            if (totalPackets % 100 == 0)
            {
                Serial.print("CRC: ");
                Serial.print(crcFails);
                Serial.print("/");
                Serial.print(totalPackets);
                Serial.print(" fails (");
                Serial.print((crcFails * 100) / totalPackets);
                Serial.println("%)");
            }
        }
        crsfState = CRSF_WAIT_SYNC;
        break;
    }
    }
    return false;
}

// Main CRSF update function - call this frequently
void updateCRSF()
{
    uint8_t byte;
    // Process all available bytes from UART
    while (uart.read(&byte))
    {
        crsfProcessByte(byte);
    }
}

// Check if CRSF data is still fresh (failsafe check)
bool crsfIsConnected()
{
    // If no packet received in 100ms, consider disconnected
    return (micros() - lastCRSFPacket) < 100000;
}

// Get PWM value for a specific channel (1-6 for your flight controller)
unsigned long getCRSFChannel(uint8_t channel)
{
    if (channel < 1 || channel > CRSF_RC_CHANNEL_COUNT)
    {
        return PWM_MID; // Return center value for invalid channel
    }

    // Convert to 0-indexed and return PWM value
    return crsfToPWM(crsfChannels[channel - 1]);
}
