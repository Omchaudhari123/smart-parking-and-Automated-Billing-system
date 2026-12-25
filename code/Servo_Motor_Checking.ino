#include <Servo.h>

#define SERVO_PIN 7

Servo gateServo;

void setup() {
  Serial.begin(9600);
  gateServo.attach(SERVO_PIN);
  gateServo.write(0);   // start in closed position
  Serial.println("Gate servo ready. Closed position: 0");
}

void loop() {
  // Open gate
  Serial.println("Opening gate...");
  for (int pos = 0; pos <= 90; pos++) {
    gateServo.write(pos);
    delay(15);
  }

  delay(2000);  // keep gate open for 2 seconds

  // Close gate
  Serial.println("Closing gate...");
  for (int pos = 90; pos >= 0; pos--) {
    gateServo.write(pos);
    delay(15);
  }

  delay(2000);  // keep gate closed for 2 seconds
}
