
#include <Arduino.h>
#include <ESP32Encoder.h>
#include <QuickPID.h>

#include <math.h>
#include "DriveController.h"


// Function declarations
void setMotorA(float targetRightAngular, float output);
void setMotorB(float targetLeftAngular, float output);

// 1. Motor Driver Configuration
// D153C
#define PWMA 4
#define AIN1 6
#define AIN2 5
#define STBY 7

#define BIN1 16
#define BIN2 17
#define PWMB 18

// PWM
#define PWM_FREQ 20000
#define PWM_RESOLUTION 8



// 2. Encoder Configuration
// Encoder specifications (provisional)
#define ENCODER_PPR 11
#define ENCODER_DECODE 4
#define GEAR_RATIO 45

#define COUNTS_PER_REVOLUTION \
    (ENCODER_PPR * ENCODER_DECODE * GEAR_RATIO)

// Sampling interval
#define ENCODER_SAMPLE_TIME 100

// Motor safety timeout
#define COMMAND_TIMEOUT 700



// 3. Encoder Objects
ESP32Encoder encoderRight;
ESP32Encoder encoderLeft;



// 4. Speed Variables
// Target angular velocity
float targetRightAngular = 0.0f;
float targetLeftAngular = 0.0f;

// Actual angular velocity
float actualRightAngular = 0.0f;
float actualLeftAngular = 0.0f;

// PID output
float rightPWM = 0.0f;
float leftPWM = 0.0f;

// PID input and setpoint
float rightPIDInput = 0.0f;
float rightPIDSetpoint = 0.0f;

float leftPIDInput = 0.0f;
float leftPIDSetpoint = 0.0f;

// PID gains
const float Kp = 10.0f;
const float Ki = 0.0f;
const float Kd = 0.0f;

// 5. Encoder Sampling Variables
// Previous encoder counts
int64_t previousRightCount = 0;
int64_t previousLeftCount = 0;

// Previous sampling time
unsigned long lastEncoderUpdate = 0;

// Last received command
unsigned long lastCommandTime = 0;

// PWM compensation
const float PWM_BASE = 40.0f;

// 6. PID Objects
QuickPID pidRight(
    &rightPIDInput,
    &rightPWM,
    &rightPIDSetpoint
);

QuickPID pidLeft(
    &leftPIDInput,
    &leftPWM,
    &leftPIDSetpoint
);

// 7. Calculate Angular Speed
float calculateAngularSpeed(
    int64_t currentCount,
    int64_t previousCount,
    float dt
) {

    if (dt <= 0.0f) {
        return 0.0f;
    }

    float deltaCount = currentCount - previousCount;

    return (deltaCount * 2.0f * PI) /
           (COUNTS_PER_REVOLUTION * dt);
}

// 8. Update Encoder Speed
void updateEncoderSpeed() {

    unsigned long now = millis();

    unsigned long elapsed = now - lastEncoderUpdate;

    // Check sampling interval
    if (elapsed < ENCODER_SAMPLE_TIME) {
        return;
    }

    // Read current encoder counts
    int64_t currentRightCount = encoderRight.getCount();

    int64_t currentLeftCount = encoderLeft.getCount();

    // static unsigned long lastDebug = 0;
    // if (millis() - lastDebug >= 1000){
    //     lastDebug = millis();
    //     addWebLog(String(currentRightCount) + " | " + String(currentLeftCount));
    // }

    // Convert milliseconds to seconds
    float dt = elapsed / 1000.0f;
    

    // Calculate actual angular velocity
    actualRightAngular = calculateAngularSpeed(
        currentRightCount,
        previousRightCount,
        dt
    );
    
    actualLeftAngular = calculateAngularSpeed(
        currentLeftCount,
        previousLeftCount,
        dt
    );

    // Save current counts
    previousRightCount = currentRightCount;

    previousLeftCount = currentLeftCount;

    // Save sampling time
    lastEncoderUpdate = now;
}



// 9. Initialize Drive Controller
void setupDriveController() {

    // Configure motor pins
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);

    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    pinMode(STBY, OUTPUT);

    // Keep motors disabled
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);

    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);

    digitalWrite(STBY, LOW);

    // Initialize PWM
    ledcAttach(
        PWMA,
        PWM_FREQ,
        PWM_RESOLUTION
    );

    ledcAttach(
        PWMB,
        PWM_FREQ,
        PWM_RESOLUTION
    );

    // Initial PWM = 0
    ledcWrite(PWMA, 0);
    ledcWrite(PWMB, 0);


    // Initialize encoders
    encoderRight.attachFullQuad(9, 10);

    encoderLeft.attachFullQuad(12, 11);

    // Reset counters
    encoderRight.clearCount();

    encoderLeft.clearCount();

    // Save initial counts
    previousRightCount = encoderRight.getCount();

    previousLeftCount = encoderLeft.getCount();

    // Initialize sampling time
    lastEncoderUpdate = millis();

    //right PID
    pidRight.SetOutputLimits(0, 255);
    pidRight.SetSampleTimeUs(100000);
    //left PID
    pidLeft.SetOutputLimits(0, 255);
    pidLeft.SetSampleTimeUs(100000);
    
    // Set PID gains
    pidRight.SetTunings(Kp, Ki, Kd);
    pidLeft.SetTunings(Kp, Ki, Kd);

    // Set PID mode to automatic
    pidRight.SetMode(QuickPID::Control::automatic);
    pidLeft.SetMode(QuickPID::Control::automatic);

    // Initialize command timer
    lastCommandTime = millis();
}



// 10. Set Target Angular Velocity
void setTargetAngular(float left, float right) {

    targetLeftAngular = left;

    targetRightAngular = right;

    // Update command timer
    lastCommandTime = millis();
    
    digitalWrite(STBY, HIGH);
}



// 11. Update Drive Controller
void updateDriveController() {

    // Update actual wheel speed
    updateEncoderSpeed();

    // Right PID input
    float rightDirection =
        targetRightAngular >= 0 ? 1.0f : -1.0f;

    rightPIDSetpoint = fabsf(targetRightAngular);

    rightPIDInput = actualRightAngular * rightDirection;


    // Left PID input
    float leftDirection =
        targetLeftAngular >= 0 ? 1.0f : -1.0f;

    leftPIDSetpoint = fabsf(targetLeftAngular);

    leftPIDInput = actualLeftAngular * leftDirection;
    
    // PID calculation
    pidRight.Compute();
    pidLeft.Compute();

    setMotorA(targetRightAngular, rightPWM);
    setMotorB(targetLeftAngular, leftPWM);

    // //debug
    // static unsigned long lastDebug = 0;
    // if (millis() - lastDebug >= 1000){
    //     lastDebug = millis();
    //     addWebLog(String(currentRightCount) + " | " + String(currentLeftCount));
    // }

    // Safety timeout
    if (
        (targetLeftAngular != 0.0f ||
         targetRightAngular != 0.0f) &&

        millis() - lastCommandTime > COMMAND_TIMEOUT
    ) {

        // Clear target speeds
        targetLeftAngular = 0.0f;

        targetRightAngular = 0.0f;

        // Clear PWM
        rightPWM = 0.0f;

        leftPWM = 0.0f;

        ledcWrite(PWMA, 0);

        ledcWrite(PWMB, 0);

        // Disable motor driver
        digitalWrite(STBY, LOW);
    }
    // static unsigned long lastDebug = 0;

    // if (millis() - lastDebug >= 1000) {

    //     lastDebug = millis();

    //     String debugMessage =
    //         "Target L/R: " +
    //         String(targetLeftAngular, 2) +
    //         " / " +
    //         String(targetRightAngular, 2) +
    //         " | Actual L/R: " +
    //         String(actualLeftAngular, 2) +
    //         " / " +
    //         String(actualRightAngular, 2) +
    //         " | PWM L/R: " +
    //         String(leftPWM, 1) +
    //         " / " +
    //         String(rightPWM, 1);

    //     addWebLog(debugMessage);
    // }
}



// Get Actual Angular Velocity
float getActualRightAngular() {

    return actualRightAngular;
}
float getActualLeftAngular() {

    return actualLeftAngular;
}

// Get Current Count
int64_t getCurrentRightCount() {

    return encoderRight.getCount();
}
int64_t getCurrentLeftCount() {

    return encoderLeft.getCount();
}


void setMotorA(float targetRightAngular, float output) {
    if(targetRightAngular > 0.01f) {
        digitalWrite(AIN1, LOW);
        digitalWrite(AIN2, HIGH);
    } else if(targetRightAngular < -0.01f) {
        digitalWrite(AIN1, HIGH);
        digitalWrite(AIN2, LOW);
    } else {
        ledcWrite(PWMA, 0);
        digitalWrite(AIN1, LOW);
        digitalWrite(AIN2, LOW);
        return;
    }
    int pwmValue = constrain((int)output + PWM_BASE, 0, 255);
    ledcWrite(PWMA, pwmValue);
}

void setMotorB(float targetLeftAngular, float output) {

    if(targetLeftAngular > 0.01f) {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    } else if(targetLeftAngular < -0.01f) {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
    } else {
        ledcWrite(PWMB, 0);
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, LOW);
        return;
    }
    int pwmValue = constrain((int)output + PWM_BASE, 0, 255);
    ledcWrite(PWMB, pwmValue);
}