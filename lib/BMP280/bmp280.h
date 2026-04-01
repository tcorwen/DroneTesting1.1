#ifndef BMP280_H
#define BMP280_H

#include <stdint.h>
#include "../SPI/spi.h"

// BMP280 Register Map
#define BMP280_CHIP_ID 0xD0
#define BMP280_CTRL_MEAS 0xF4
#define BMP280_CONFIG 0xF5
#define BMP280_STATUS 0xF3
#define BMP280_PRESS_MSB 0xF7
#define BMP280_TEMP_MSB 0xFA

#define BMP280_CHIPID_VALUE 0x58

// Barometer data structure
struct BMP280_Data
{
    int32_t pressure_raw;
    int32_t temperature_raw;
};

class BMP280_Driver
{
public:
    void init(SPI_Driver *spi_ptr);
    bool begin(void);
    void read(BMP280_Data *data);
    bool isDataReady(void);

private:
    SPI_Driver *spi;

    uint8_t readRegister(uint8_t reg);
    void writeRegister(uint8_t reg, uint8_t value);
    void readMultipleRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);
};

#endif // BMP280_H