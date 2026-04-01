#ifndef SPI_H
#define SPI_H

#include <stdint.h>

class SPI_Driver
{
public:
    void init(void);
    void deselectAll(void);
    void transfer(uint8_t *txBuffer, uint8_t *rxBuffer, uint16_t length);
    uint8_t transfer(uint8_t data);
    void selectBaro(void);
    void selectIMU(void);
};

#endif // SPI_H
