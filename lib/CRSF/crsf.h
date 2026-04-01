#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>

// CRSF Protocol Constants
#define CRSF_CHANNEL_VALUE_MIN 172
#define CRSF_CHANNEL_VALUE_MID 992
#define CRSF_CHANNEL_VALUE_MAX 1811

// Global CRSF variables
extern uint16_t crsfChannels[16];
extern unsigned long lastCRSFPacket;

// Main CRSF update function - call this frequently in your main loop
// Processes all available bytes from UART and updates channel values
void updateCRSF();

// Check if CRSF receiver is connected and receiving valid data
// Returns: true if packet received within last 100ms, false if disconnected
bool crsfIsConnected();

// Get PWM value for a specific RC channel
// Parameters:
//   channel - channel number (1-16)
// Returns: PWM value in microseconds (1000-2000), or 1500 if invalid channel
unsigned long getCRSFChannel(uint8_t channel);

#endif // CRSF_H