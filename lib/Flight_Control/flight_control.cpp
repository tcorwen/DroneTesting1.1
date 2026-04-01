#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "../MPU9250/mpu9250.h"
#include "../BMP280/bmp280.h"
#include "../SPI/spi.h"

class FlightController
{
public:
    FlightController()
    {
        spi.init();
        imu.init(&spi);
        baro.init(&spi);

        if (!imu.begin())
        {
            Serial.println("ERROR: MPU9250 init failed");
            return;
        }
        Serial.println("MPU9250 initialized");

        if (!baro.begin())
        {
            Serial.println("ERROR: BMP280 init failed");
            return;
        }
        Serial.println("BMP280 initialized");

        imu.enableInterrupt();

        start_time_us = micros();
        last_update_us = start_time_us;
        Serial.println("FlightController started");
    }

    void Update()
    {
        uint32_t now_us = micros();
        float dt = (now_us - last_update_us) * 1e-6f;
        last_update_us = now_us;

        if (dt < 0.0001f || dt > 0.1f) return;

        ReadSensors();
        EstimateState(dt);
        RunController(dt);

        if (++print_counter % 50 == 0)
        {
            PrintDebug();
        }
    }

    void GetMotorCommands(float motors[4])
    {
        motors[0] = motor_cmd[0];
        motors[1] = motor_cmd[1];
        motors[2] = motor_cmd[2];
        motors[3] = motor_cmd[3];
    }

private:
    SPI_Driver spi;
    MPU9250_Driver imu;
    BMP280_Driver baro;
    MPU9250_Calibration imu_cal = {0};

    uint32_t start_time_us = 0;
    uint32_t last_update_us = 0;
    uint32_t print_counter = 0;

    struct Vec3
    {
        float x{0.0f}, y{0.0f}, z{0.0f};
        Vec3() = default;
        Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
        Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
        Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
        Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
        Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    };

    struct Quat
    {
        float w{1.0f}, x{0.0f}, y{0.0f}, z{0.0f};
        Quat() = default;
        Quat(float w_, float x_, float y_, float z_)
            : w(w_), x(x_), y(y_), z(z_) {}
        void NormalizeInPlace()
        {
            const float n = sqrtf(w * w + x * x + y * y + z * z);
            if (n < 1e-6f)
            {
                w = 1.0f;
                x = y = z = 0.0f;
                return;
            }
            w /= n;
            x /= n;
            y /= n;
            z /= n;
        }
        Quat Conjugate() const { return {w, -x, -y, -z}; }
        Quat Inverse() const { return Conjugate(); }
        Quat operator*(const Quat &o) const
        {
            return {w * o.w - x * o.x - y * o.y - z * o.z,
                    w * o.x + x * o.w + y * o.z - z * o.y,
                    w * o.y - x * o.z + y * o.w + z * o.x,
                    w * o.z + x * o.y - y * o.x + z * o.w};
        }
        Vec3 Rotate(const Vec3 &v) const
        {
            const Quat qv(0.0f, v.x, v.y, v.z);
            const Quat qr = (*this) * qv * this->Inverse();
            return {qr.x, qr.y, qr.z};
        }
        Quat Canonical() const
        {
            if (w < 0.0f)
            {
                return {-w, -x, -y, -z};
            }
            return *this;
        }
    };

    MPU9250_Data imu_data;
    BMP280_Data baro_data;

    Vec3 gyro_body{0, 0, 0};
    Vec3 accel_body{0, 0, 0};
    float altitude_m = 0;
    float altitude_vel_mps = 0;

    Quat attitude{1, 0, 0, 0};
    Vec3 accel_world{0, 0, 0};

    Vec3 vel_int{0, 0, 0};
    Vec3 rate_int{0, 0, 0};
    Vec3 omega_prev{0, 0, 0};
    float altitude_prev = 0;

    float motor_cmd[4] = {0, 0, 0, 0};

    static constexpr float max_omega = 800.0f;
    static constexpr float motor_constant = 8.54858e-06f;
    static constexpr float mass_kg = 1.5f;
    static constexpr float max_thrust_total_n = 4.0f * motor_constant * max_omega * max_omega;
    static constexpr float g = 9.81f;

    static float Dot(const Vec3 &a, const Vec3 &b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }
    static Vec3 Cross(const Vec3 &a, const Vec3 &b)
    {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x};
    }
    static float Norm(const Vec3 &v) { return sqrtf(Dot(v, v)); }
    static Vec3 Normalize(const Vec3 &v)
    {
        const float n = Norm(v);
        if (n < 1e-6f)
        {
            return {0.0f, 0.0f, 1.0f};
        }
        return v / n;
    }

    static float Clamp(const float v, const float lo, const float hi)
    {
        return max(lo, min(hi, v));
    }

    static float WrapPi(float a)
    {
        while (a > M_PI)
            a -= 2.0f * M_PI;
        while (a < -M_PI)
            a += 2.0f * M_PI;
        return a;
    }

    static float YawFromQuat(const Quat &q_in)
    {
        Quat q = q_in;
        q.NormalizeInPlace();
        return atan2f(2.0f * (q.w * q.z + q.x * q.y),
                      1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    }

    void ReadSensors()
    {
        imu.read(&imu_data);
        baro.read(&baro_data);

        gyro_body.x = imu.getGyroX_rads(&imu_data, &imu_cal);
        gyro_body.y = imu.getGyroY_rads(&imu_data, &imu_cal);
        gyro_body.z = imu.getGyroZ_rads(&imu_data, &imu_cal);

        accel_body.x = imu.getAccelX_mss(&imu_data, &imu_cal);
        accel_body.y = imu.getAccelY_mss(&imu_data, &imu_cal);
        accel_body.z = imu.getAccelZ_mss(&imu_data, &imu_cal);
    }

    void EstimateState(float dt)
    {
        // Complementary filter for attitude
        const float alpha = 0.98f;

        // Integrate gyro
        Quat dq(1.0f,
                gyro_body.x * dt * 0.5f,
                gyro_body.y * dt * 0.5f,
                gyro_body.z * dt * 0.5f);
        Quat q_gyro = attitude * dq;
        q_gyro.NormalizeInPlace();

        // Accel correction
        Vec3 accel_norm = Normalize(accel_body);
        Vec3 down_body{0.0f, 0.0f, -1.0f};
        Vec3 down_world_est = attitude.Rotate(down_body);
        Vec3 correction_axis = Cross(accel_norm, down_body);
        float correction_mag = Norm(correction_axis) * (1.0f - alpha);

        if (correction_mag > 1e-6f)
        {
            correction_axis = Normalize(correction_axis);
            float half_angle = correction_mag * 0.5f;
            Quat q_correction(cosf(half_angle),
                              correction_axis.x * sinf(half_angle),
                              correction_axis.y * sinf(half_angle),
                              correction_axis.z * sinf(half_angle));
            attitude = q_gyro * q_correction;
        }
        else
        {
            attitude = q_gyro;
        }
        attitude.NormalizeInPlace();

        // World accel
        Vec3 accel_body_corrected = accel_body - Vec3{0, 0, g};
        accel_world = attitude.Rotate(accel_body_corrected);

        // Altitude from barometer (simplified, needs pressure-to-altitude conversion)
        float altitude_new = 0.0f;
        altitude_vel_mps = (altitude_new - altitude_prev) / dt;
        altitude_prev = altitude_new;
        altitude_m = altitude_new;
    }

    void RunController(float dt)
    {
        // Altitude setpoint
        const float alt_sp = 1.0f;
        const float yaw_sp = 0.0f;

        // Altitude control
        const float alt_kp = 2.0f;
        const float alt_kd = 1.5f;
        const float alt_err = alt_sp - altitude_m;
        const float climb_sp = alt_kp * alt_err - alt_kd * altitude_vel_mps;
        const float climb_sp_clamped = Clamp(climb_sp, -2.0f, 2.0f);

        // Desired thrust
        const float thrust_total_n = mass_kg * (g + climb_sp_clamped);
        const float thrust_total_n_clamped = Clamp(thrust_total_n, 0.0f, max_thrust_total_n);

        // Desired attitude (level for now)
        const Vec3 body_z{0.0f, 0.0f, 1.0f};
        Quat q_sp{1.0f, 0.0f, 0.0f, 0.0f};

        // Rate setpoint from attitude error
        const Vec3 att_p_gain{6.0f, 6.0f, 2.5f};
        const Quat qe = (attitude.Inverse() * q_sp).Canonical();
        Vec3 rate_sp{2.0f * qe.x * att_p_gain.x,
                     2.0f * qe.y * att_p_gain.y,
                     2.0f * qe.z * att_p_gain.z};

        const Vec3 rate_limit{6.0f, 6.0f, 3.5f};
        rate_sp.x = Clamp(rate_sp.x, -rate_limit.x, rate_limit.x);
        rate_sp.y = Clamp(rate_sp.y, -rate_limit.y, rate_limit.y);
        rate_sp.z = Clamp(rate_sp.z, -rate_limit.z, rate_limit.z);

        // Rate control
        const Vec3 rate_kp{0.15f, 0.15f, 0.20f};
        const Vec3 rate_ki{0.20f, 0.20f, 0.10f};
        const Vec3 rate_kd{0.003f, 0.003f, 0.0f};
        const Vec3 rate_i_lim{0.30f, 0.30f, 0.30f};

        const Vec3 omega_dot = (gyro_body - omega_prev) / dt;
        omega_prev = gyro_body;

        const Vec3 rate_err = rate_sp - gyro_body;
        rate_int.x = Clamp(rate_int.x + rate_err.x * rate_ki.x * dt, -rate_i_lim.x, rate_i_lim.x);
        rate_int.y = Clamp(rate_int.y + rate_err.y * rate_ki.y * dt, -rate_i_lim.y, rate_i_lim.y);
        rate_int.z = Clamp(rate_int.z + rate_err.z * rate_ki.z * dt, -rate_i_lim.z, rate_i_lim.z);

        Vec3 torque_cmd = {
            rate_err.x * rate_kp.x + rate_int.x - omega_dot.x * rate_kd.x,
            rate_err.y * rate_kp.y + rate_int.y - omega_dot.y * rate_kd.y,
            rate_err.z * rate_kp.z + rate_int.z - omega_dot.z * rate_kd.z};

        torque_cmd.x = Clamp(torque_cmd.x, -1.0f, 1.0f);
        torque_cmd.y = Clamp(torque_cmd.y, -1.0f, 1.0f);
        torque_cmd.z = Clamp(torque_cmd.z, -1.0f, 1.0f);

        // Mixing
        const float omega_sq_per_motor = thrust_total_n_clamped / (4.0f * motor_constant);
        float collective_sq_norm = omega_sq_per_motor / (max_omega * max_omega);
        collective_sq_norm = Clamp(collective_sq_norm, 0.0f, 1.0f);

        const float roll_factor[4] = {-0.5f, 0.5f, 0.5f, -0.5f};
        const float pitch_factor[4] = {-0.5f, 0.5f, -0.5f, 0.5f};
        const float yaw_factor[4] = {-0.5f, -0.5f, 0.5f, 0.5f};

        float motor_sq_norm[4];
        for (int i = 0; i < 4; i++)
        {
            motor_sq_norm[i] = collective_sq_norm +
                               torque_cmd.x * roll_factor[i] +
                               torque_cmd.y * pitch_factor[i] +
                               torque_cmd.z * yaw_factor[i];
            motor_sq_norm[i] = Clamp(motor_sq_norm[i], 0.0f, 1.0f);
        }

        motor_cmd[0] = sqrtf(motor_sq_norm[0]) * max_omega;
        motor_cmd[1] = sqrtf(motor_sq_norm[1]) * max_omega;
        motor_cmd[2] = sqrtf(motor_sq_norm[2]) * max_omega;
        motor_cmd[3] = sqrtf(motor_sq_norm[3]) * max_omega;
    }

    void PrintDebug()
    {
        float t = (micros() - start_time_us) * 1e-6f;
        float yaw = YawFromQuat(attitude) * 180.0f / M_PI;

        Serial.print("t=");
        Serial.print(t, 3);
        Serial.print(" | alt=");
        Serial.print(altitude_m, 3);
        Serial.print(" | yaw=");
        Serial.print(yaw, 1);
        Serial.print(" | gyro=(");
        Serial.print(gyro_body.x, 2);
        Serial.print(",");
        Serial.print(gyro_body.y, 2);
        Serial.print(",");
        Serial.print(gyro_body.z, 2);
        Serial.print(") | accel=(");
        Serial.print(accel_body.x, 2);
        Serial.print(",");
        Serial.print(accel_body.y, 2);
        Serial.print(",");
        Serial.print(accel_body.z, 2);
        Serial.print(") | motors=[");
        Serial.print((int)motor_cmd[0]);
        Serial.print(",");
        Serial.print((int)motor_cmd[1]);
        Serial.print(",");
        Serial.print((int)motor_cmd[2]);
        Serial.print(",");
        Serial.print((int)motor_cmd[3]);
        Serial.println("]");
    }
};
