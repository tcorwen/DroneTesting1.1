#include <Arduino.h>
#include <Servo.h>

// ---------- User config ----------
#define LED_PIN 13
#define ELRS_SERIAL Serial1 // EP1 on pins 0/1
#define CRSF_BAUD 420000

// ESC signal pins (M1..M4)
#define ESC1_PIN 3
#define ESC2_PIN 4
#define ESC3_PIN 5
#define ESC4_PIN 6

// Servo pulse limits
#define PULSE_MIN 1000 // µs
#define PULSE_MAX 2000 // µs
#define SAFE_IDLE 1000 // µs at startup

// ---------- CRSF basics ----------
#define CRSF_ADDR 0xC8
#define CRSF_RC_TYPE 0x16
#define PKT_MAX 64

uint8_t buf[PKT_MAX];
uint8_t idx = 0;
uint16_t rc[16] = {0};
uint16_t thr_us = SAFE_IDLE;
elapsedMillis dbgTimer;

// Generate real 1–2 ms pulses
Servo esc1, esc2, esc3, esc4;

static inline uint16_t map_u16(uint16_t x, uint16_t in_min, uint16_t in_max,
                               uint16_t out_min, uint16_t out_max)
{
    if (x <= in_min)
        return out_min;
    if (x >= in_max)
        return out_max;
    return (uint32_t)(x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void decodeRC(const uint8_t *p)
{
    // p[0]=addr, p[1]=len, p[2]=type, payload @ p[3]
    uint32_t bits = 0;
    uint8_t bitCount = 0;
    uint8_t off = 3;
    for (int i = 0; i < 16; i++)
    {
        while (bitCount < 11)
        {
            bits |= (uint32_t)p[off++] << bitCount;
            bitCount += 8;
            if (off >= PKT_MAX)
                return;
        }
        rc[i] = bits & 0x7FF; // 172..1811
        bits >>= 11;
        bitCount -= 11;
    }
    thr_us = map_u16(rc[3], 172, 1811, PULSE_MIN, PULSE_MAX); // throttle = ch3
}

void setup()
{
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    Serial.begin(115200);
    ELRS_SERIAL.begin(CRSF_BAUD);

    // Attach ESCs with explicit 1000–2000 µs range (≈50 Hz refresh, ideal for arming)
    esc1.attach(ESC1_PIN, PULSE_MIN, PULSE_MAX);
    esc2.attach(ESC2_PIN, PULSE_MIN, PULSE_MAX);
    esc3.attach(ESC3_PIN, PULSE_MIN, PULSE_MAX);
    esc4.attach(ESC4_PIN, PULSE_MIN, PULSE_MAX);

    // Hold minimum for arming
    esc1.writeMicroseconds(SAFE_IDLE);
    esc2.writeMicroseconds(SAFE_IDLE);
    esc3.writeMicroseconds(SAFE_IDLE);
    esc4.writeMicroseconds(SAFE_IDLE);

    Serial.println("SEQURE AM32 4-in-1 PWM test: props OFF, throttle MIN, then power ESCs.");
}

void loop()
{
    // Read CRSF frames
    while (ELRS_SERIAL.available())
    {
        uint8_t b = ELRS_SERIAL.read();
        if (idx == 0 && b != CRSF_ADDR)
            continue;
        buf[idx++] = b;
        if (idx > 2)
        {
            uint8_t frameLen = buf[1] + 2; // len + addr + CRC
            if (idx == frameLen)
            {
                if (buf[2] == CRSF_RC_TYPE)
                    decodeRC(buf);
                idx = 0;
            }
            else if (idx >= PKT_MAX)
                idx = 0;
        }
    }

    // Drive all four motors with the same throttle
    esc1.writeMicroseconds(thr_us);
    esc2.writeMicroseconds(thr_us);
    esc3.writeMicroseconds(thr_us);
    esc4.writeMicroseconds(thr_us);

    // Alive blink + debug
    static uint32_t lastBlink = 0;
    static bool led = false;
    uint32_t now = millis();
    if (now - lastBlink > 250)
    {
        lastBlink = now;
        led = !led;
        digitalWrite(LED_PIN, led);
    }

    if (dbgTimer > 500)
    {
        Serial.print("Throttle(us): ");
        Serial.println(thr_us);
        dbgTimer = 0;
    }
}
