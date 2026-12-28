#include <Servo.h>

// Pin assignments

const int trig1 = 22;
const int echo1 = 23;
const int trig2 = 24;
const int echo2 = 25;

const int lightPin = A0;

const int buzzer = 4;

const int servoPin = 5;
Servo bridgeServo;

const int whiteLED1 = 6;
const int whiteLED2 = 7;
const int whiteLED3 = 8;
const int whiteLED4 = 9;

const int greenLED = 10;
const int yellowLED = 11;
const int redLED = 12;

// Sensor readings and thresholds

float distance1 = 0;
float distance2 = 0;
int lightValue = 0;

// Streetlight hysteresis prevents flickering near the threshold.
const int lightOnThreshold = 550;
const int lightOffThreshold = 600;

bool lightsOn = false;
// Separate detection and clearance distances (cm)
const float sensor1Detect = 4.5;
const float sensor1Clear = 5.0;

const float sensor2Detect = 4.5;
const float sensor2Clear = 5.0;

bool boatDetected1 = false;
bool boatDetected2 = false;

bool sensor1Valid = false;
bool sensor2Valid = false;

// Bridge states and timing

enum BridgeState {
  NORMAL,
  WARNING,
  TRAFFIC_STOP,
  RAISING,
  BOAT_PASSING,
  LOWERING
};

BridgeState bridgeState = NORMAL;

unsigned long stateStartTime = 0;

// State durations and passage timeout (ms)
const unsigned long warningTime = 3000;
const unsigned long trafficStopTime = 1000;
const unsigned long movementTime = 3000;
const unsigned long clearanceTime = 3000;
const unsigned long passageTimeout = 30000;

// Track the entry side, exit detection and completed passages
int entrySensor = 0;
bool exitDetected = false;
unsigned long boatCount = 0;

bool clearanceStarted = false;
unsigned long clearanceStartTime = 0;

int servoAngle = 0;

bool alarmActive = false;
// Manual control and serial commands

bool manualMode = false;

bool raiseRequest = false;
bool lowerRequest = false;
bool manualCycle = false;
bool passageAmbiguous = false;

char commandBuffer[8];
byte commandLength = 0;

bool commandOverflow = false;

unsigned long lastCommandTime = 0;
const unsigned long commandTimeout = 3000;

const int bridgeDown = 0;
const int bridgeUp = 90;

// Initial hardware and serial setup

void setup() {

  Serial.begin(9600);

  pinMode(trig1, OUTPUT);
  pinMode(echo1, INPUT);
  pinMode(trig2, OUTPUT);
  pinMode(echo2, INPUT);

  pinMode(lightPin, INPUT);

  pinMode(whiteLED1, OUTPUT);
  pinMode(whiteLED2, OUTPUT);
  pinMode(whiteLED3, OUTPUT);
  pinMode(whiteLED4, OUTPUT);

  pinMode(greenLED, OUTPUT);
  pinMode(yellowLED, OUTPUT);
  pinMode(redLED, OUTPUT);

  pinMode(buzzer, OUTPUT);

  digitalWrite(greenLED, HIGH);
  digitalWrite(yellowLED, LOW);
  digitalWrite(redLED, LOW);
  digitalWrite(buzzer, LOW);

  digitalWrite(whiteLED1, LOW);
  digitalWrite(whiteLED2, LOW);
  digitalWrite(whiteLED3, LOW);
  digitalWrite(whiteLED4, LOW);

  bridgeServo.attach(servoPin);
  bridgeServo.write(bridgeDown);
}

// Read ultrasonic distance in centimetres

float readDistance(int trigPin, int echoPin) {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  unsigned long duration =
    pulseIn(echoPin, HIGH, 30000);

  // Return -1 if no echo is received.
  if (duration == 0) {
    return -1;
  }

  // Convert round-trip travel time to one-way distance in cm.
  return duration * 0.0343 / 2.0;
}

// Switch streetlights using light level hysteresis

void updateStreetlights() {

  if (lightValue < lightOnThreshold) {
    lightsOn = true;
  }

  else if (lightValue > lightOffThreshold) {
    lightsOn = false;
  }

  digitalWrite(whiteLED1, lightsOn);
  digitalWrite(whiteLED2, lightsOn);
  digitalWrite(whiteLED3, lightsOn);
  digitalWrite(whiteLED4, lightsOn);
}

// Update boat detection and sensor validity

void updateBoatDetection() {

  // Accept distance readings from 2 to 400 cm
  sensor1Valid = distance1 >= 2 && distance1 <= 400;
  sensor2Valid = distance2 >= 2 && distance2 <= 400;

  if (sensor1Valid) {

    if (distance1 < sensor1Detect) {
      boatDetected1 = true;
    }

    else if (distance1 > sensor1Clear) {
      boatDetected1 = false;
    }
  }

  if (sensor2Valid) {

    if (distance2 < sensor2Detect) {
      boatDetected2 = true;
    }

    else if (distance2 > sensor2Clear) {
      boatDetected2 = false;
    }
  }
}

// Read newline-terminated mode and movement commands from LabVIEW.
void receiveCommands() {

  while (Serial.available() > 0) {

    char incoming = Serial.read();

    if (incoming == '\r') {
      continue;
    }

    if (incoming == '\n') {

      commandBuffer[commandLength] = '\0';

      if (!commandOverflow) {

        if (strcmp(commandBuffer, "A") == 0 ||
            strcmp(commandBuffer, "AU") == 0 ||
            strcmp(commandBuffer, "AD") == 0 ||
            strcmp(commandBuffer, "AUD") == 0) {

          manualMode = false;
          raiseRequest = false;
          lowerRequest = false;

          lastCommandTime = millis();
        }

        else if (strcmp(commandBuffer, "M") == 0) {

          manualMode = true;
          lastCommandTime = millis();
        }

        else if (strcmp(commandBuffer, "MU") == 0) {

          manualMode = true;
          raiseRequest = true;
          lowerRequest = false;

          lastCommandTime = millis();
        }

        else if (strcmp(commandBuffer, "MD") == 0) {

          manualMode = true;
          lowerRequest = true;
          raiseRequest = false;

          lastCommandTime = millis();
        }

        else if (strcmp(commandBuffer, "MUD") == 0) {

          manualMode = true;
          raiseRequest = false;
          lowerRequest = false;

          lastCommandTime = millis();
        }
      }

      commandLength = 0;
      commandOverflow = false;
    }

    else if (commandLength <
             sizeof(commandBuffer) - 1) {

      commandBuffer[commandLength++] = incoming;
    }

    else {
      commandOverflow = true;
    }
  }

  // Clear pending movement requests after a serial command timeout
  if (manualMode &&
      millis() - lastCommandTime >= commandTimeout) {

    raiseRequest = false;
    lowerRequest = false;
  }
}

// Bridge control and traffic sequence

void updateBridgeControl() {

  unsigned long currentTime = millis();
  unsigned long elapsed = currentTime - stateStartTime;

  // Clearance requires both sensors to be valid and clear.
  bool sensorsValid = sensor1Valid && sensor2Valid;

  bool bothClear =
    sensorsValid && !boatDetected1 && !boatDetected2;

  bool manualConnected =
    manualMode &&
    (currentTime - lastCommandTime < commandTimeout);

  bool requestUp = manualConnected && raiseRequest;
  bool requestDown = manualConnected && lowerRequest;

  raiseRequest = false;
  lowerRequest = false;

  if (requestUp && requestDown) {
    requestUp = false;
    requestDown = false;
  }

  // Track entry and exit while a bridge cycle is active
  if (bridgeState != NORMAL) {

    if (entrySensor == 0 && sensorsValid) {

      if (boatDetected1 && !boatDetected2) {
        entrySensor = 1;
      }

      else if (boatDetected2 && !boatDetected1) {
        entrySensor = 2;
      }

      else if (boatDetected1 && boatDetected2) {
        passageAmbiguous = true;
      }
    }

    if (entrySensor == 1 &&
        sensor2Valid && boatDetected2) {
      exitDetected = true;
    }

    if (entrySensor == 2 &&
        sensor1Valid && boatDetected1) {
      exitDetected = true;
    }
  }

  // Bridge state machine

  switch (bridgeState) {

    // Normal: bridge down, waiting for a boat or manual request

    case NORMAL:

      servoAngle = bridgeDown;

      alarmActive =
        !sensorsValid ||
        (boatDetected1 && boatDetected2);

      if (manualMode) {

        if (boatDetected1 || boatDetected2) {
          alarmActive = true;
        }

        if (!manualConnected) {
          alarmActive = true;
        }

        if (requestUp && sensorsValid &&
            !(boatDetected1 && boatDetected2)) {

          manualCycle = true;
          passageAmbiguous = false;
          exitDetected = false;
          clearanceStarted = false;

          entrySensor = 0;

          if (boatDetected1) {
            entrySensor = 1;
          }

          else if (boatDetected2) {
            entrySensor = 2;
          }

          bridgeState = WARNING;
          stateStartTime = currentTime;
        }
      }

      else {

        if (sensorsValid &&
            (boatDetected1 != boatDetected2)) {

          manualCycle = false;
          passageAmbiguous = false;
          exitDetected = false;
          clearanceStarted = false;

          if (boatDetected1) {
            entrySensor = 1;
          }

          else {
            entrySensor = 2;
          }

          bridgeState = WARNING;
          stateStartTime = currentTime;
        }
      }

      break;

    // Warning: wait before switching to the red signal

    case WARNING:

      alarmActive = !sensorsValid || passageAmbiguous;

      if (elapsed >= warningTime) {

        bridgeState = TRAFFIC_STOP;
        stateStartTime = currentTime;
      }

      break;

    // Traffic stop: allow raising after the delay if sensors are valid

    case TRAFFIC_STOP:

      alarmActive = !sensorsValid || passageAmbiguous;

      if (elapsed >= trafficStopTime &&
          sensorsValid && !passageAmbiguous) {

        bridgeState = RAISING;
        stateStartTime = currentTime;
      }

      break;

    // Raising: ramp the commanded servo angle over the movement time

    case RAISING:

      servoAngle = map(
        min(elapsed, movementTime),
        0, movementTime,
        bridgeDown, bridgeUp
      );

      alarmActive = !sensorsValid || passageAmbiguous;

      if (elapsed >= movementTime) {

        servoAngle = bridgeUp;

        bridgeState = BOAT_PASSING;
        stateStartTime = currentTime;

        clearanceStarted = false;
      }

      break;

    // Boat passing: hold the bridge up until clearance is confirmed

    case BOAT_PASSING: {

      servoAngle = bridgeUp;

      alarmActive =
        !sensorsValid ||
        passageAmbiguous ||
        (entrySensor != 0 &&
         !exitDetected &&
         elapsed >= passageTimeout);

      if (manualMode && !manualConnected) {
        alarmActive = true;
      }

      // Require an exit detection if a boat has entered.
      bool passageComplete =
        (entrySensor == 0 || exitDetected);

      if (bothClear &&
          passageComplete &&
          !passageAmbiguous) {

        if (!clearanceStarted) {

          clearanceStarted = true;
          clearanceStartTime = currentTime;
        }
      }

      else {
        clearanceStarted = false;
      }

      // Require uninterrupted clearance for the configured delay.
      bool safeToLower =
        clearanceStarted &&
        bothClear &&
        passageComplete &&
        !passageAmbiguous &&
        (currentTime - clearanceStartTime
         >= clearanceTime);

      if (safeToLower) {

        if (manualMode && requestDown) {

          bridgeState = LOWERING;
          stateStartTime = currentTime;
          clearanceStarted = false;
        }

        else if (!manualMode &&
                 (!manualCycle || entrySensor != 0)) {

          bridgeState = LOWERING;
          stateStartTime = currentTime;
          clearanceStarted = false;
        }
      }

      break;
    }

    // Lowering: return the servo to the lowered position

    case LOWERING:

      // Command the raised position again if clearance is lost
      if (!bothClear || passageAmbiguous) {

        servoAngle = bridgeUp;

        bridgeState = BOAT_PASSING;
        stateStartTime = currentTime;

        clearanceStarted = false;

        break;
      }

      servoAngle = map(
        min(elapsed, movementTime),
        0, movementTime,
        bridgeUp, bridgeDown
      );

      if (elapsed >= movementTime) {

        servoAngle = bridgeDown;

        // Increment the count only if entry and exit were recorded
        if (entrySensor != 0 && exitDetected) {
          boatCount++;
        }

        entrySensor = 0;
        exitDetected = false;
        manualCycle = false;
        passageAmbiguous = false;
        alarmActive = false;

        bridgeState = NORMAL;
        stateStartTime = currentTime;
      }

      break;
  }

  // Set traffic signals and buzzer from the current state

  bool greenOn =
    bridgeState == NORMAL && !alarmActive;

  bool yellowOn =
    bridgeState == WARNING;

  bool redOn =
    !greenOn && !yellowOn;

  digitalWrite(greenLED, greenOn);
  digitalWrite(yellowLED, yellowOn);
  digitalWrite(redLED, redOn);

  digitalWrite(buzzer, yellowOn);

  bridgeServo.write(servoAngle);
}

// Send comma-separated telemetry to LabVIEW

void sendData() {

  // Keep the 14 fields in the order expected by LabVIEW.
  Serial.print(distance1);
  Serial.print(",");

  Serial.print(distance2);
  Serial.print(",");

  Serial.print(lightValue);
  Serial.print(",");

  Serial.print(boatDetected1);
  Serial.print(",");

  Serial.print(boatDetected2);
  Serial.print(",");

  Serial.print(sensor1Valid);
  Serial.print(",");

  Serial.print(sensor2Valid);
  Serial.print(",");

  Serial.print(bridgeState);
  Serial.print(",");

  Serial.print(servoAngle);
  Serial.print(",");

  Serial.print(entrySensor);
  Serial.print(",");

  Serial.print(exitDetected);
  Serial.print(",");

  Serial.print(boatCount);
  Serial.print(",");

  Serial.print(alarmActive);
Serial.print(",");

Serial.println(manualMode);
}

// Main control loop

void loop() {
receiveCommands();
  distance1 = readDistance(trig1, echo1);

  // Separate ultrasonic triggers to reduce interference.
  delay(60);

  distance2 = readDistance(trig2, echo2);

  lightValue = analogRead(lightPin);

  updateStreetlights();
updateBoatDetection();
updateBridgeControl();
  sendData();

  delay(150);
}