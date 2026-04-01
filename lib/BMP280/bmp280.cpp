#include "BMP280.h"
#include <Arduino.h>

void BMP280_Driver::init(SPI_Driver *spi_ptr)
{
    spi = spi_ptr;
}

uint8_t BMP280_Driver::readRegister(uint8_t reg)
{
    uint8_t txData[2] = {(uint8_t)(reg | 0x80), (0x00)};
    uint8_t rxData[2] = {0};

    spi->selectBaro();
    spi->transfer(txData, rxData, 2);
    spi->deselectAll();

    return rxData[1];
}

void BMP280_Driver::writeRegister(uint8_t reg, uint8_t value)
{
    uint8_t txData[2] = {(uint8_t)(reg & 0x7F), value};

    spi->selectBaro();
    spi->transfer(txData, nullptr, 2);
    spi->deselectAll();
}

void BMP280_Driver::readMultipleRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    uint8_t txData[32] = {0};
    uint8_t rxData[32] = {0};

    txData[0] = reg | 0x80;

    spi->selectBaro();
    spi->transfer(txData, rxData, length + 1);
    spi->deselectAll();

    for (uint8_t i = 0; i < length; i++)
    {
        buffer[i] = rxData[i + 1];
    }
}

bool BMP280_Driver::begin(void)
{
    // Check chip ID
    uint8_t chipid = readRegister(BMP280_CHIP_ID);

    if (chipid != BMP280_CHIPID_VALUE)
    {
        return false;
    }

    // Configure: Normal mode, temp oversampling x2, pressure oversampling x16
    writeRegister(BMP280_CTRL_MEAS, 0xB7);

    // Configure: standby 62.5ms, filter off
    writeRegister(BMP280_CONFIG, 0x10);

    delay(100);

    return true;
}

bool BMP280_Driver::isDataReady(void)
{
    uint8_t status = readRegister(BMP280_STATUS);
    return !(status & 0x08);
}

void BMP280_Driver::read(BMP280_Data *data)
{
    uint8_t raw[6];

    readMultipleRegisters(BMP280_PRESS_MSB, raw, 6);

    data->pressure_raw = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4);
    data->temperature_raw = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4);
}