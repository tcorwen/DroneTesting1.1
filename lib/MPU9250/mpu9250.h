#ifndef MPU9250_H
#define MPU9250_H

#include <stdint.h>
#include "../SPI/spi.h"

// MPU-9250 Register Map
#define MPU9250_WHO_AM_I 0x75
#define MPU9250_PWR_MGMT_1 0x6B
#define MPU9250_PWR_MGMT_2 0x6C
#define MPU9250_INT_PIN_CFG 0x37
#define MPU9250_INT_ENABLE 0x38
#define MPU9250_INT_STATUS 0x3A
#define MPU9250_ACCEL_XOUT_H 0x3B
#define MPU9250_GYRO_XOUT_H 0x43
#define MPU9250_CONFIG 0x1A
#define MPU9250_GYRO_CONFIG 0x1B
#define MPU9250_ACCEL_CONFIG 0x1C
#define MPU9250_ACCEL_CONFIG2 0x1D
#define MPU9250_SMPLRT_DIV 0x19
#define MPU9250_USER_CTRL 0x6A
#define MPU9250_I2C_MST_CTRL 0x24
#define MPU9250_I2C_SLV0_ADDR 0x25
#define MPU9250_I2C_SLV0_REG 0x26
#define MPU9250_I2C_SLV0_CTRL 0x27
#define MPU9250_I2C_SLV0_DO 0x63
#define MPU9250_EXT_SENS_DATA_00 0x49

#define MPU9250_WHOAMI_VALUE 0x71

// AK8963 (Magnetometer) Register Map
#define AK8963_I2C_ADDR 0x0C
#define AK8963_WHO_AM_I 0x00
#define AK8963_INFO 0x01
#define AK8963_ST1 0x02
#define AK8963_XOUT_L 0x03
#define AK8963_XOUT_H 0x04
#define AK8963_YOUT_L 0x05
#define AK8963_YOUT_H 0x06
#define AK8963_ZOUT_L 0x07
#define AK8963_ZOUT_H 0x08
#define AK8963_ST2 0x09
#define AK8963_CNTL1 0x0A
#define AK8963_CNTL2 0x0B
#define AK8963_ASTC 0x0C
#define AK8963_ASAX 0x10
#define AK8963_ASAY 0x11
#define AK8963_ASAZ 0x12

#define AK8963_WHOAMI_VALUE 0x48

// IMU data structure (raw counts)
struct MPU9250_Data
{
    int16_t accel_x, accel_y, accel_z;
    int16_t gyro_x, gyro_y, gyro_z;
    int16_t mag_x, mag_y, mag_z;
    int16_t temp_raw;
};

// Calibration data structure
struct MPU9250_Calibration
{
    // Gyro bias (rad/s)
    float gyro_bias_x, gyro_bias_y, gyro_bias_z;

    // Accel bias (m/s²) and scale factors
    float accel_bias_x, accel_bias_y, accel_bias_z;
    float accel_scale_x, accel_scale_y, accel_scale_z;

    // Accel min/max for 6-position calibration
    float accel_min_x, accel_min_y, accel_min_z;
    float accel_max_x, accel_max_y, accel_max_z;

    // Mag bias (µT) and scale factors
    float mag_bias_x, mag_bias_y, mag_bias_z;
    float mag_scale_x, mag_scale_y, mag_scale_z;
};

class MPU9250_Driver
{
public:
    void init(SPI_Driver *spi_ptr);
    bool begin(void);
    bool initMagnetometer(void);
    void enableInterrupt(void);

    // Data reading
    void read(MPU9250_Data *data);    // Read accel + gyro + temp (14 bytes)
    void readMag(MPU9250_Data *data); // Read mag only (7 bytes)
    void readAll(MPU9250_Data *data); // Read all 9 axes + temp (21 bytes)

    // Calibration (Bolder Flight style)
    bool calibrateGyro(MPU9250_Calibration *cal, uint16_t samples = 1000); // Iterative refinement
    bool calibrateAccel(MPU9250_Calibration *cal, uint16_t samples = 500); // 6-position method
    bool calibrateMag(MPU9250_Calibration *cal, uint16_t samples = 3000);  // Filtered figure-8

    // Scaled data output (applies calibration)
    float getAccelX_mss(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getAccelY_mss(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getAccelZ_mss(MPU9250_Data *data, MPU9250_Calibration *cal);

    float getGyroX_rads(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getGyroY_rads(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getGyroZ_rads(MPU9250_Data *data, MPU9250_Calibration *cal);

    float getMagX_uT(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getMagY_uT(MPU9250_Data *data, MPU9250_Calibration *cal);
    float getMagZ_uT(MPU9250_Data *data, MPU9250_Calibration *cal);

    float getTemp_C(MPU9250_Data *data);

private:
    SPI_Driver *spi;

    // AK8963 sensitivity adjustment values (from FUSE ROM)
    float mag_sensitivity_x, mag_sensitivity_y, mag_sensitivity_z;

    // Low-level register access
    uint8_t readRegister(uint8_t reg);
    void writeRegister(uint8_t reg, uint8_t value);
    void readMultipleRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);

    // Magnetometer I2C functions (via MPU9250 I2C master)
    uint8_t readAK8963Register(uint8_t reg);
    void writeAK8963Register(uint8_t reg, uint8_t value);
};

#endif // MPU9250_H