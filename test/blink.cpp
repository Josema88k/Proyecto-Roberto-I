#include <Arduino.h>

// Blink the onboard LED of an ESP32 (usually GPIO2).
// Adjust LED_PIN if your board uses a different pin.
const uint8_t LED_PIN = 2;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200); // Start serial communication at 115200 baud rate
}

void loop() {
  digitalWrite(LED_PIN, HIGH); // LED on
  delay(500);
  digitalWrite(LED_PIN, LOW);  // LED off
  delay(500);
  Serial.println("Blinking LED..."); // Print message to Serial Monitor
}