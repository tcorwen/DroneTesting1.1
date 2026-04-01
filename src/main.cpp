#include <Arduino.h>

const int SENSOR_PIN = A3;
const int LED_PIN = LED_BUILTIN;

void setup()
{
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(LED_PIN, OUTPUT);

  // Disable internal pulldown - using external circuit
  // pinMode(SENSOR_PIN, INPUT_PULLDOWN);

  while (!Serial)
  {
  }
  Serial.println("Velostat test - Pin 17/A3 - 2.2k pulldown");
  Serial.println("Testing: Connect pin 17 to 3.3V = should read ~4095");
  Serial.println("         Connect pin 17 to GND = should read ~0");
}

void loop()
{
  // Toggle LED to show script is running
  static bool ledState = false;
  ledState = !ledState;
  digitalWrite(LED_PIN, ledState);

  // Read raw sensor value directly
  int raw = analogRead(SENSOR_PIN);

  // Track min/max values
  static int minRaw = 4095;
  static int maxRaw = 0;
  if (raw < minRaw) minRaw = raw;
  if (raw > maxRaw) maxRaw = raw;

  float voltage = raw * 3.3 / 4095.0;
  float rVelostat = 2200.0 * (3.3 - voltage) / voltage;

  Serial.print("Raw: ");
  Serial.print(raw);
  Serial.print(" [Min:");
  Serial.print(minRaw);
  Serial.print(" Max:");
  Serial.print(maxRaw);
  Serial.print("]\tV: ");
  Serial.print(voltage, 3);
  Serial.print("V\tR: ");

  if (voltage < 0.01) {
    Serial.println("~0 (shorted)");
  } else if (voltage > 3.29) {
    Serial.println("INF (open)");
  } else {
    Serial.print(rVelostat / 1000.0, 1);
    Serial.println("k");
  }

  delay(100);
}