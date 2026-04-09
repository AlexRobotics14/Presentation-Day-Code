#include <Wire.h>
#include <Motoron.h>
#include <Servo.h>
#include <SparkFun_GridEYE_Arduino_Library.h>

MotoronI2C mc1(17);
MotoronI2C mc2(18);
Servo myservo;
GridEYE grideye; 

//Pins
const int servoPin = 5;
const uint8_t sensorPin = 10;   // Distance sensor output pin
const int PIR_PIN = 4;          // Proximity sensor

//Encoder inputs
const int ENC_FR = 12;          // Front Right
const int ENC_BL = 8;           // Back Left
const int ENC_BR = 11;          // Back Right
const int ENC_FL = 9;           // Front Left

//Servo positions - these angles tell the servo where to point the sensors
//Sensors are on a rotating platform connected to servo
const int ANGLE_LEFT = 180;
const int ANGLE_FORWARD = 90;
const int ANGLE_RIGHT = 0;

//A direction is safe only if the measured distance is greater than this minimum value
const int MIN_CLEAR_DISTANCE = 20;

//Encoder control
//Wheel order used in arrays: 0 = FR, 1 = BL, 2 = BR, 3 = FL
//These variables store encoder pulse counts and motor speed values
//so the robot can compare actual and expected wheel movements.
volatile long encoderCount[4] = {0, 0, 0, 0};
long lastEncoderCount[4] = {0, 0, 0, 0};
int lastEncoderState[4] = {LOW, LOW, LOW, LOW};

int commandedSpeed[4] = {0, 0, 0, 0};

const unsigned long CONTROL_INTERVAL_MS = 100;
const float Kp = 3.0;
const float TARGET_COUNTS_AT_800 = 20.0;

//These helper functions simplify motor control by grouping common actions
//like setting wheel speeds and stopping the robot
// Motor mapping:
// mc1(1) = Front Right
// mc1(2) = Back Left
// mc2(1) = Back Right
// mc2(2) = Front Left

//Sends speed commands to all 4 wheels
void setAllMotors(int fr, int bl, int br, int fl)
{
    mc1.setSpeed(1, fr);
    mc1.setSpeed(2, bl);
    mc2.setSpeed(1, br);
    mc2.setSpeed(2, fl);
}

//takes 4 motor speed values from an array 
//and sends them to the 4 wheels
void applyMotorArray(int speeds[4])
{
    setAllMotors(speeds[0], speeds[1], speeds[2], speeds[3]);
}

//stops all 4 motors immediately
void stopMotors()
{
    setAllMotors(0, 0, 0, 0);
}

//Proximity sensor check
//if motion is detected, the robot treats it as a safety stop condition
bool isHumanInWay()
{
    return digitalRead(PIR_PIN) == HIGH;
}

//Encoder functions
// Reads each encoder input and counts a pulse whenever the signal changes
// from LOW to HIGH. This is used to estimate how much each wheel has rotated.
void updateEncoderPolling()
{
    int encoderPins[4] = {ENC_FR, ENC_BL, ENC_BR, ENC_FL};

    for (int i = 0; i < 4; i++)
    {
        int state = digitalRead(encoderPins[i]);

        if (lastEncoderState[i] == LOW && state == HIGH)
        {
            encoderCount[i]++;
        }

        lastEncoderState[i] = state;
    }
}

// Converts the requested motor speed into a target number of encoder pulses
// for one control interval
float speedToTargetCounts(int baseSpeed)
{
    return (abs(baseSpeed) / 800.0) * TARGET_COUNTS_AT_800;
}

//Sets the starting motor commands and stores the encoder values
//at the beginning of a movement step
void initializeControlCommands(int fr, int bl, int br, int fl)
{
    commandedSpeed[0] = fr;
    commandedSpeed[1] = bl;
    commandedSpeed[2] = br;
    commandedSpeed[3] = fl;

    for (int i = 0; i < 4; i++)
    {
        lastEncoderCount[i] = encoderCount[i];
    }
}

// Proportional control - compares actual encoder pulses
// with target pulses for each wheel. Ensures all 4 wheels move evenly.
// if a wheel is slower than expected, increase speed slightly
// if it is faster than expected, reduce speed slightly
void updateClosedLoopControl(int baseFR, int baseBL, int baseBR, int baseFL)
{
    int baseSpeed[4] = {baseFR, baseBL, baseBR, baseFL};

    for (int i = 0; i < 4; i++)
    {
        long delta = encoderCount[i] - lastEncoderCount[i];
        lastEncoderCount[i] = encoderCount[i];

        float targetCounts = speedToTargetCounts(baseSpeed[i]);
        float error = targetCounts - delta;

        int sign = (baseSpeed[i] >= 0) ? 1 : -1;
        int magnitude = abs(commandedSpeed[i]);

        magnitude += (int)(Kp * error);
        magnitude = constrain(magnitude, 0, 800);

        commandedSpeed[i] = sign * magnitude;
    }

    applyMotorArray(commandedSpeed);
}

// Movement
// Runs the motors for a fixed time while continuously checking encoder feedback.
// During the move, the code adjusts wheel speeds
// and stops early if the proximity sensor detects a human
void runMotorsControlled(int fr, int bl, int br, int fl, unsigned long durationMs = 1000)
{
    initializeControlCommands(fr, bl, br, fl);

    unsigned long startTime = millis();
    unsigned long lastControlTime = millis();

    applyMotorArray(commandedSpeed);

    while (millis() - startTime < durationMs)
    {
        // Safety stop during movement
        if (isHumanInWay())
        {
            Serial.println("Human detected! Stopping.");
            stopMotors();
            return;
        }

        updateEncoderPolling();

        if (millis() - lastControlTime >= CONTROL_INTERVAL_MS)
        {
            updateClosedLoopControl(fr, bl, br, fl);
            lastControlTime = millis();
        }

        delay(2);
    }

    stopMotors();
}

// Moves the robot forward for one short step
void moveForwardStep()
{
    Serial.println("MOVING FORWARD");
    runMotorsControlled(800, 800, 800, 800, 1000);
}

// Moves the robot sideways to the left for one short step
void strafeLeftStep()
{
    Serial.println("STRAFING LEFT");
    runMotorsControlled(800, 800, -800, -800, 1000);
}

// Moves the robot sideways to the right for one short step.
void strafeRightStep()
{
    Serial.println("STRAFING RIGHT");
    runMotorsControlled(-800, -800, 800, 800, 1000);
}

// Distance sensor
// Reads the pulse-based distance sensor and converts the pulse width
// into a distance value used to check if there are any obstacles in the way.
int getDistance()
{
    int pulseWidth = pulseIn(sensorPin, HIGH, 30000);

    if (pulseWidth == 0)
        return -1;

    int distance = (pulseWidth - 1000) * 2;

    if (distance < 0)
        distance = 0;

    return distance;
}

// Thermal camera
// Scans all 64 pixels of the GridEYE thermal sensor
// and returns the hottest temperature detected
float getHottestTemperature()
{
    float hottest = -1000;

    for (int i = 0; i < 64; i++)
    {
        float temp = grideye.getPixelTemperature(i);

        if (temp > hottest)
        {
            hottest = temp;
        }
    }

    return hottest;
}

// Scanning
// Turns the servo, waits for it to settle and then reads temperature and distance.
void scanDirection(int angle, const char *label, float &temp, int &distance)
{
    myservo.write(angle);
    delay(2000);

    temp = getHottestTemperature();
    distance = getDistance();

    Serial.print(label);
    Serial.print(" | Temp: ");
    Serial.print(temp);
    Serial.print(" | Dist: ");
    Serial.println(distance);
}

void setup()
{
    Serial.begin(115200);

    Wire.begin();
    Wire1.begin();

    mc1.reinitialize();
    mc1.disableCrc();
    mc1.clearResetFlag();

    mc2.reinitialize();
    mc2.disableCrc();
    mc2.clearResetFlag();

    mc1.setMaxAcceleration(1, 0);
    mc1.setMaxDeceleration(1, 0);
    mc1.setMaxAcceleration(2, 0);
    mc1.setMaxDeceleration(2, 0);

    mc2.setMaxAcceleration(1, 0);
    mc2.setMaxDeceleration(1, 0);
    mc2.setMaxAcceleration(2, 0);
    mc2.setMaxDeceleration(2, 0);

    grideye.begin(0x69, Wire1);

    myservo.attach(servoPin);

    pinMode(sensorPin, INPUT);
    pinMode(PIR_PIN, INPUT);

    // Sets encoder pins as inputs so wheel pulses can be counted during movement
    pinMode(ENC_FR, INPUT);
    pinMode(ENC_BL, INPUT);
    pinMode(ENC_BR, INPUT);
    pinMode(ENC_FL, INPUT);
    // Stores the initial encoder states so pulse changes can be detected
    lastEncoderState[0] = digitalRead(ENC_FR);
    lastEncoderState[1] = digitalRead(ENC_BL);
    lastEncoderState[2] = digitalRead(ENC_BR);
    lastEncoderState[3] = digitalRead(ENC_FL);

    Serial.println("ROBOT SYSTEM STARTED");
}

// MAIN LOOP
// 1. Stop if human motion is detected
// 2. Scan left, forward, and right
// 3. Compare temperature and distance in each direction
// 4. Move toward the hottest direction that is also clear
void loop()
{
    // Safety check comes first so the robot does not move if a person is in the way
    if (isHumanInWay())
    {
        Serial.println("Human detected! Stopping.");
        stopMotors();
        delay(200);
        return;
    }

    float leftTemp, forwardTemp, rightTemp;
    int leftDist, forwardDist, rightDist;
    // Scan all three directions to collect temperature and distance data
    scanDirection(ANGLE_LEFT, "LEFT", leftTemp, leftDist);
    scanDirection(ANGLE_FORWARD, "FORWARD", forwardTemp, forwardDist);
    scanDirection(ANGLE_RIGHT, "RIGHT", rightTemp, rightDist);

    // A direction is only considered safe if the measured distance
    // is greater than the minimum clear distance threshold
    bool leftClear = leftDist > MIN_CLEAR_DISTANCE;
    bool forwardClear = forwardDist > MIN_CLEAR_DISTANCE;
    bool rightClear = rightDist > MIN_CLEAR_DISTANCE;

    Serial.println("Decision:");
    // Choose the hottest direction, but only if that path is clear
    if (leftClear && leftTemp >= forwardTemp && leftTemp >= rightTemp)
    {
        Serial.println("Chosen direction: LEFT");
        strafeLeftStep();
    }
    else if (forwardClear && forwardTemp >= leftTemp && forwardTemp >= rightTemp)
    {
        Serial.println("Chosen direction: FORWARD");
        moveForwardStep();
    }
    else if (rightClear && rightTemp >= leftTemp && rightTemp >= forwardTemp)
    {
        Serial.println("Chosen direction: RIGHT");
        strafeRightStep();
    }
    else
    {
        // If no safe direction is available, stop the robot to avoid collision
        Serial.println("NO CLEAR PATH -> STOP");
        stopMotors();
    }

    Serial.println("----------------------");
    delay(2000);
}