#include "mpu9250.h"
#include <Arduino.h>

#define GRAVITY 9.80665f // m/s²
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453293f
#endif

void MPU9250_Driver::init(SPI_Driver *spi_ptr)
{
    spi = spi_ptr;
    mag_sensitivity_x = 1.0f;
    mag_sensitivity_y = 1.0f;
    mag_sensitivity_z = 1.0f;
}

uint8_t MPU9250_Driver::readRegister(uint8_t reg)
{

    uint8_t txData[2] = {(uint8_t)(reg | 0x80), 0x00};
    uint8_t rxData[2] = {0};

    spi->selectIMU();
    spi->transfer(txData, rxData, 2);
    spi->deselectAll();

    return rxData[1];
}

void MPU9250_Driver::writeRegister(uint8_t reg, uint8_t value)
{

    uint8_t txData[2] = {(uint8_t)(reg & 0x7F), value};

    spi->selectIMU();
    spi->transfer(txData, nullptr, 2);
    spi->deselectAll();

    delay(10);
}

void MPU9250_Driver::readMultipleRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{

    uint8_t txData[32] = {0};
    uint8_t rxData[32] = {0};

    txData[0] = reg | 0x80;

    spi->selectIMU();
    spi->transfer(txData, rxData, length + 1);
    spi->deselectAll();

    for (uint8_t i = 0; i < length; i++)
    {
        buffer[i] = rxData[i + 1];
    }
}

uint8_t MPU9250_Driver::readAK8963Register(uint8_t reg)
{
    writeRegister(MPU9250_I2C_SLV0_ADDR, AK8963_I2C_ADDR | 0x80);
    writeRegister(MPU9250_I2C_SLV0_REG, reg);
    writeRegister(MPU9250_I2C_SLV0_CTRL, 0x81);

    delay(1);

    return readRegister(MPU9250_EXT_SENS_DATA_00);
}

void MPU9250_Driver::writeAK8963Register(uint8_t reg, uint8_t value)
{
    writeRegister(MPU9250_I2C_SLV0_ADDR, AK8963_I2C_ADDR);
    writeRegister(MPU9250_I2C_SLV0_REG, reg);
    writeRegister(MPU9250_I2C_SLV0_CTRL, 0x81);
    writeRegister(MPU9250_I2C_SLV0_DO, value);

    delay(1);
}

bool MPU9250_Driver::begin(void)
{
    Serial.println("    * Reading WHO_AM_I register...");
    uint8_t whoami = readRegister(MPU9250_WHO_AM_I);

    Serial.print("    * WHO_AM_I = 0x");
    Serial.print(whoami, HEX);
    Serial.print(" (expected 0x");
    Serial.print(MPU9250_WHOAMI_VALUE, HEX);
    Serial.println(")");

    if (whoami != MPU9250_WHOAMI_VALUE)
    {
        Serial.println("    * ERROR: WHO_AM_I mismatch!");
        Serial.println("    * Possible issues:");
        Serial.println("      - Wrong SPI wiring (check MISO/MOSI/SCK/CS)");
        Serial.println("      - Wrong chip select pin");
        Serial.println("      - IMU not powered");
        Serial.println("      - Wrong IMU chip (should be MPU9250/MPU9255)");
        return false;
    }

    Serial.println("    * WHO_AM_I verified!");

    // Reset device
    Serial.println("    * Resetting device...");
    writeRegister(MPU9250_PWR_MGMT_1, 0x80);
    delay(100);

    // Wake up and set clock source to auto
    Serial.println("    * Waking up device...");
    writeRegister(MPU9250_PWR_MGMT_1, 0x01);
    delay(10);

    // Configure gyro: ±250°/s (for better resolution)
    Serial.println("    * Configuring gyro...");
    writeRegister(MPU9250_GYRO_CONFIG, 0x00);

    // Configure accel: ±2g (for better resolution)
    Serial.println("    * Configuring accelerometer...");
    writeRegister(MPU9250_ACCEL_CONFIG, 0x00);

    // Set sample rate divider (1 kHz / (1 + 9) = 100 Hz)
    Serial.println("    * Setting sample rate...");
    writeRegister(MPU9250_SMPLRT_DIV, 9);

    // Configure DLPF: 184 Hz bandwidth (flight optimized)
    Serial.println("    * Configuring filters...");
    writeRegister(MPU9250_CONFIG, 0x01);        // GYRO_DLPF_184
    writeRegister(MPU9250_ACCEL_CONFIG2, 0x01); // ACCEL_DLPF_184

    Serial.println("    * MPU9250 configuration complete!");
    return true;
}

bool MPU9250_Driver::initMagnetometer(void)
{
    // Enable I2C master mode
    writeRegister(MPU9250_USER_CTRL, 0x20);
    delay(10);

    // Set I2C master clock to 400 kHz
    writeRegister(MPU9250_I2C_MST_CTRL, 0x0D);
    delay(10);

    // Check AK8963 WHO_AM_I
    uint8_t whoami = readAK8963Register(AK8963_WHO_AM_I);
    if (whoami != AK8963_WHOAMI_VALUE)
    {
        return false;
    }

    // Reset magnetometer
    writeAK8963Register(AK8963_CNTL2, 0x01);
    delay(100);

    // Set to power down mode before reading sensitivity
    writeAK8963Register(AK8963_CNTL1, 0x00);
    delay(100);

    // Enter Fuse ROM access mode
    writeAK8963Register(AK8963_CNTL1, 0x0F);
    delay(100);

    // Read sensitivity adjustment values from FUSE ROM
    uint8_t asax = readAK8963Register(AK8963_ASAX);
    uint8_t asay = readAK8963Register(AK8963_ASAY);
    uint8_t asaz = readAK8963Register(AK8963_ASAZ);

    // Calculate sensitivity (from datasheet formula)
    mag_sensitivity_x = ((float)asax - 128.0f) / 256.0f + 1.0f;
    mag_sensitivity_y = ((float)asay - 128.0f) / 256.0f + 1.0f;
    mag_sensitivity_z = ((float)asaz - 128.0f) / 256.0f + 1.0f;

    // Power down before mode change
    writeAK8963Register(AK8963_CNTL1, 0x00);
    delay(100);

    // Set to continuous measurement mode 2 (100 Hz) with 16-bit output
    writeAK8963Register(AK8963_CNTL1, 0x16);
    delay(10);

    // Configure MPU to continuously read magnetometer data
    writeRegister(MPU9250_I2C_SLV0_ADDR, AK8963_I2C_ADDR | 0x80);
    writeRegister(MPU9250_I2C_SLV0_REG, AK8963_XOUT_L);
    writeRegister(MPU9250_I2C_SLV0_CTRL, 0x87);

    return true;
}

void MPU9250_Driver::enableInterrupt(void)
{
    writeRegister(MPU9250_INT_PIN_CFG, 0x10);
    writeRegister(MPU9250_INT_ENABLE, 0x01);
}

void MPU9250_Driver::read(MPU9250_Data *data)
{
    uint8_t raw[14];
    readMultipleRegisters(MPU9250_ACCEL_XOUT_H, raw, 14);

    data->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    data->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    data->accel_z = (int16_t)((raw[4] << 8) | raw[5]);

    data->temp_raw = (int16_t)((raw[6] << 8) | raw[7]);

    data->gyro_x = (int16_t)((raw[8] << 8) | raw[9]);
    data->gyro_y = (int16_t)((raw[10] << 8) | raw[11]);
    data->gyro_z = (int16_t)((raw[12] << 8) | raw[13]);
}

void MPU9250_Driver::readMag(MPU9250_Data *data)
{
    uint8_t raw[7];
    readMultipleRegisters(MPU9250_EXT_SENS_DATA_00, raw, 7);

    if (!(raw[6] & 0x08))
    {
        data->mag_x = (int16_t)((raw[1] << 8) | raw[0]);
        data->mag_y = (int16_t)((raw[3] << 8) | raw[2]);
        data->mag_z = (int16_t)((raw[5] << 8) | raw[4]);
    }
}

void MPU9250_Driver::readAll(MPU9250_Data *data)
{
    // Read from ACCEL_XOUT_H (0x3B) through EXT_SENS_DATA_06 (0x4A)
    // Total: 21 bytes to capture accel, temp, gyro, and magnetometer data
    uint8_t raw[21];
    readMultipleRegisters(MPU9250_ACCEL_XOUT_H, raw, 21);

    // Parse accel (bytes 0-5)
    data->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    data->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    data->accel_z = (int16_t)((raw[4] << 8) | raw[5]);

    // Parse temp (bytes 6-7)
    data->temp_raw = (int16_t)((raw[6] << 8) | raw[7]);

    // Parse gyro (bytes 8-13)
    data->gyro_x = (int16_t)((raw[8] << 8) | raw[9]);
    data->gyro_y = (int16_t)((raw[10] << 8) | raw[11]);
    data->gyro_z = (int16_t)((raw[12] << 8) | raw[13]);

    // Parse mag (bytes 14-20) - mag is at EXT_SENS_DATA_00 = 0x49 (offset +14 from 0x3B)
    // Check ST2 register (byte 20) for data validity
    if (!(raw[20] & 0x08))
    { // Check HOFL bit (magnetic overflow)
        // AK8963 is little-endian for mag data
        data->mag_x = (int16_t)((raw[15] << 8) | raw[14]);
        data->mag_y = (int16_t)((raw[17] << 8) | raw[16]);
        data->mag_z = (int16_t)((raw[19] << 8) | raw[18]);
    }
}

// Calibration
bool MPU9250_Driver::calibrateGyro(MPU9250_Calibration *cal, uint16_t samples)
{
    MPU9250_Data data;

    uint8_t current_gyro_config = readRegister(MPU9250_GYRO_CONFIG);
    uint8_t current_dlpf = readRegister(MPU9250_CONFIG);
    uint8_t current_srd = readRegister(MPU9250_SMPLRT_DIV);

    // Set to 250 DPS range for best resolution during calibration
    writeRegister(MPU9250_GYRO_CONFIG, 0x00); // ±250°/s

    // Set to 20 Hz DLPF for noise reduction during calibration
    writeRegister(MPU9250_CONFIG, 0x04); // DLPF 20Hz

    // Set sample rate divider to 19 (1kHz / (1+19) = 50Hz)
    writeRegister(MPU9250_SMPLRT_DIV, 19);

    delay(100); // Let settings stabilize

    // Use double precision for accumulation
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;

    // Gyro scale for 250°/s range
    float gyro_scale = (250.0f / 32768.0f) * DEG_TO_RAD;

    // Iterative bias refinement (adds to existing bias)
    for (uint16_t i = 0; i < samples; i++)
    {
        read(&data);

        // Convert to rad/s and add existing bias for refinement
        float gx = data.gyro_x * gyro_scale;
        float gy = data.gyro_y * gyro_scale;
        float gz = data.gyro_z * gyro_scale;

        sum_x += (gx + cal->gyro_bias_x) / (double)samples;
        sum_y += (gy + cal->gyro_bias_y) / (double)samples;
        sum_z += (gz + cal->gyro_bias_z) / (double)samples;

        delay(20); // 50 Hz sampling
    }

    // Update biases
    cal->gyro_bias_x = (float)sum_x;
    cal->gyro_bias_y = (float)sum_y;
    cal->gyro_bias_z = (float)sum_z;

    // Restore original settings
    writeRegister(MPU9250_GYRO_CONFIG, current_gyro_config);
    writeRegister(MPU9250_CONFIG, current_dlpf);
    writeRegister(MPU9250_SMPLRT_DIV, current_srd);

    delay(100); // Let settings stabilize

    return true;
}

bool MPU9250_Driver::calibrateMag(MPU9250_Calibration *cal, uint16_t max_samples)
{
    // FILTERED MAG CALIBRATION
    // Rotate sensor in figure-8 pattern until calibration completes

    MPU9250_Data data;

    // Store current sample rate divider
    uint8_t current_srd = readRegister(MPU9250_SMPLRT_DIV);

    // Set sample rate divider to 19 (50 Hz)
    writeRegister(MPU9250_SMPLRT_DIV, 19);
    delay(100);

    // Get initial reading
    read(&data);
    readMag(&data);

    float mag_scale = 4912.0f / 32760.0f; // µT scale

    // Initialize filtered values and min/max
    float hx_filt = data.mag_x * mag_scale * mag_sensitivity_x;
    float hy_filt = data.mag_y * mag_scale * mag_sensitivity_y;
    float hz_filt = data.mag_z * mag_scale * mag_sensitivity_z;

    float hx_max = hx_filt, hx_min = hx_filt;
    float hy_max = hy_filt, hy_min = hy_filt;
    float hz_max = hz_filt, hz_min = hz_filt;

    // Calibration parameters
    const float filter_coeff = 10.0f;      // Low-pass filter coefficient
    const float delta_thresh = 1.0f;       // Motion detection threshold (µT)
    const uint16_t stable_count_req = 100; // Samples needed with no motion

    uint16_t stable_counter = 0;
    float frame_delta = 0.0f;

    for (uint16_t i = 0; i < max_samples; i++)
    {
        read(&data);
        readMag(&data);

        // Convert to µT with sensitivity correction
        float hx = data.mag_x * mag_scale * mag_sensitivity_x;
        float hy = data.mag_y * mag_scale * mag_sensitivity_y;
        float hz = data.mag_z * mag_scale * mag_sensitivity_z;

        // Apply low-pass filter
        hx_filt = (hx_filt * (filter_coeff - 1.0f) + (hx / cal->mag_scale_x + cal->mag_bias_x)) / filter_coeff;
        hy_filt = (hy_filt * (filter_coeff - 1.0f) + (hy / cal->mag_scale_y + cal->mag_bias_y)) / filter_coeff;
        hz_filt = (hz_filt * (filter_coeff - 1.0f) + (hz / cal->mag_scale_z + cal->mag_bias_z)) / filter_coeff;

        // Track maximum change in this frame
        frame_delta = 0.0f;
        float delta = 0.0f;

        // Check for new max/min values and track delta
        if (hx_filt > hx_max)
        {
            delta = hx_filt - hx_max;
            hx_max = hx_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }
        if (hx_filt < hx_min)
        {
            delta = abs(hx_filt - hx_min);
            hx_min = hx_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }

        if (hy_filt > hy_max)
        {
            delta = hy_filt - hy_max;
            hy_max = hy_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }
        if (hy_filt < hy_min)
        {
            delta = abs(hy_filt - hy_min);
            hy_min = hy_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }

        if (hz_filt > hz_max)
        {
            delta = hz_filt - hz_max;
            hz_max = hz_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }
        if (hz_filt < hz_min)
        {
            delta = abs(hz_filt - hz_min);
            hz_min = hz_filt;
            if (delta > frame_delta)
                frame_delta = delta;
        }

        // Motion detection: reset counter if significant change detected
        if (frame_delta > delta_thresh)
        {
            stable_counter = 0;
        }
        else
        {
            stable_counter++;
        }

        // Exit if stable for required count
        if (stable_counter > stable_count_req)
        {
            break;
        }

        delay(20); // 50 Hz sampling
    }

    // Calculate hard iron bias (offset)
    cal->mag_bias_x = (hx_max + hx_min) / 2.0f;
    cal->mag_bias_y = (hy_max + hy_min) / 2.0f;
    cal->mag_bias_z = (hz_max + hz_min) / 2.0f;

    // Calculate soft iron scale factors (ellipsoid correction)
    float hx_range = (hx_max - hx_min) / 2.0f;
    float hy_range = (hy_max - hy_min) / 2.0f;
    float hz_range = (hz_max - hz_min) / 2.0f;
    float avg_range = (hx_range + hy_range + hz_range) / 3.0f;

    cal->mag_scale_x = avg_range / hx_range;
    cal->mag_scale_y = avg_range / hy_range;
    cal->mag_scale_z = avg_range / hz_range;

    // Restore original sample rate
    writeRegister(MPU9250_SMPLRT_DIV, current_srd);
    delay(100);

    return true;
}

// ========================================
// Scaled Data Output (with calibration)
// ========================================

float MPU9250_Driver::getAccelX_mss(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    // ±2g range: scale = 9.80665 * 2.0 / 32768.0
    float scale = GRAVITY * 2.0f / 32768.0f;
    return (data->accel_x * scale - cal->accel_bias_x) * cal->accel_scale_x;
}

float MPU9250_Driver::getAccelY_mss(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = GRAVITY * 2.0f / 32768.0f;
    return (data->accel_y * scale - cal->accel_bias_y) * cal->accel_scale_y;
}

float MPU9250_Driver::getAccelZ_mss(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = GRAVITY * 2.0f / 32768.0f;
    return (data->accel_z * scale - cal->accel_bias_z) * cal->accel_scale_z;
}

float MPU9250_Driver::getGyroX_rads(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    // ±250°/s range: scale = (250.0 / 32768.0) * (π/180)
    float scale = (250.0f / 32768.0f) * DEG_TO_RAD;
    return data->gyro_x * scale - cal->gyro_bias_x;
}

float MPU9250_Driver::getGyroY_rads(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = (250.0f / 32768.0f) * DEG_TO_RAD;
    return data->gyro_y * scale - cal->gyro_bias_y;
}

float MPU9250_Driver::getGyroZ_rads(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = (250.0f / 32768.0f) * DEG_TO_RAD;
    return data->gyro_z * scale - cal->gyro_bias_z;
}

float MPU9250_Driver::getMagX_uT(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    // 4912 µT full scale / 32760 counts
    float scale = 4912.0f / 32760.0f;
    float mag = data->mag_x * scale * mag_sensitivity_x;
    return (mag - cal->mag_bias_x) * cal->mag_scale_x;
}

float MPU9250_Driver::getMagY_uT(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = 4912.0f / 32760.0f;
    float mag = data->mag_y * scale * mag_sensitivity_y;
    return (mag - cal->mag_bias_y) * cal->mag_scale_y;
}

float MPU9250_Driver::getMagZ_uT(MPU9250_Data *data, MPU9250_Calibration *cal)
{
    float scale = 4912.0f / 32760.0f;
    float mag = data->mag_z * scale * mag_sensitivity_z;
    return (mag - cal->mag_bias_z) * cal->mag_scale_z;
}

float MPU9250_Driver::getTemp_C(MPU9250_Data *data)
{
    // Temperature formula from datasheet
    // Temp_degC = ((TEMP_OUT - RoomTemp_Offset)/Temp_Sensitivity) + 21
    return (data->temp_raw - 0.0f) / 333.87f + 21.0f;
}
