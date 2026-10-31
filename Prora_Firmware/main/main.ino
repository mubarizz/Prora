#include <Arduino.h>

// Built-in LED on standard 30-pin ESP32 DevKit boards
#define LED_PIN 2

void setup() {
  // Initialize serial communication for debugging
  Serial.begin(115200);
  delay(1000); // Wait for the serial connection to stabilize

  // Configure the LED pin as an output
  pinMode(LED_PIN, OUTPUT);

  Serial.println("=========================================");
  Serial.println("   ESP32 DevKit Initial Blink Test       ");
  Serial.println("=========================================");
}

void loop() {
  // Turn LED ON
  digitalWrite(LED_PIN, HIGH);
  Serial.println("[Status] LED ON  (GPIO 2 HIGH)");
  delay(1000); // Wait 1 second

  // Turn LED OFF
  digitalWrite(LED_PIN, LOW);
  Serial.println("[Status] LED OFF (GPIO 2 LOW)");
  delay(1000); // Wait 1 second
}

//Hello