// Drive gateway: RC manual mode or Pi serial commands "throttle_us,steering_us\n" (115200 baud).

#include <Servo.h>

Servo esc;
Servo steering;

const int escPin   = 10;
const int servoPin = 9;

const int switchPin     = 8;   // RC mode channel: pulse > 1500 us = Pi mode
const int rcThrottlePin = 7;
const int rcSteerPin    = 6;

const bool invertSteering = true;
const int  steerMinLimit  = 1200;   // mechanical limits
const int  steerMaxLimit  = 1800;

int piThrottle = 1500;
int piSteering = 1500;
unsigned long lastPiCommandTime = 0;
const int failsafeTimeout = 500;    // ms

void setup() {
  Serial.begin(115200);

  pinMode(switchPin, INPUT);
  pinMode(rcThrottlePin, INPUT);
  pinMode(rcSteerPin, INPUT);

  esc.attach(escPin, 1000, 2000);
  steering.attach(servoPin, 1000, 2000);

  esc.writeMicroseconds(1500);
  steering.writeMicroseconds(1500);
  delay(3000);                        // ESC arming at neutral
}

void loop() {
  unsigned long switchPulse = pulseIn(switchPin, HIGH, 50000);
  bool isPiMode = (switchPulse > 1500);

  int finalThrottle = 1500;
  int finalSteering = 1500;

  if (isPiMode) {
    if (Serial.available() > 0) {
      String data = Serial.readStringUntil('\n');
      int commaIndex = data.indexOf(',');
      if (commaIndex > 0) {
        piThrottle = data.substring(0, commaIndex).toInt();
        piSteering = data.substring(commaIndex + 1).toInt();
        lastPiCommandTime = millis();
      }
    }
    if (millis() - lastPiCommandTime > failsafeTimeout) {
      piThrottle = 1500;
    }
    finalThrottle = piThrottle;
    finalSteering = piSteering;

  } else {
    unsigned long rcThrottle = pulseIn(rcThrottlePin, HIGH, 50000);
    unsigned long rcSteer    = pulseIn(rcSteerPin, HIGH, 50000);
    if (rcThrottle == 0) rcThrottle = 1500;   // no pulse
    if (rcSteer == 0)    rcSteer    = 1500;
    finalThrottle = rcThrottle;
    finalSteering = rcSteer;
  }

  finalThrottle = constrain(finalThrottle, 1000, 2000);
  if (invertSteering) finalSteering = 3000 - finalSteering;
  finalSteering = constrain(finalSteering, steerMinLimit, steerMaxLimit);

  esc.writeMicroseconds(finalThrottle);
  steering.writeMicroseconds(finalSteering);
}
