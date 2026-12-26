#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
// =====================================================
// BLUETOOTH
// =====================================================
#define DEVICE_NAME "ROBOT_ESP32"
#define SERVICE_UUID \
"12345678-1234-1234-1234-1234567890AB"
#define CHARACTERISTIC_UUID \
"12345678-1234-1234-1234-1234567890AC"
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
SemaphoreHandle_t motorMutex;
// =====================================================
// ROBOT PARAMETERS
// =====================================================
const float TRACK_WIDTH = 0.20f;
const float MAX_LINEAR = 0.30f;
const float MAX_YAW = 0.50f;
const float WHEEL_SPEED_AT_MAX_PWM = 0.30f;
const int MAX_PWM = 120;
const int PWM_STEP = 3;
// Pivots drag the tyres sideways and need more torque than driving. Only a
// pivot may use this higher limit. 200 of 255 is about 6 V from 7.7 V.
const int MAX_PIVOT_PWM = 200;
const int PIVOT_STEP = 8;
// No pivot until the laptop supplies a verified setting while disarmed.
int PIVOT_PWM = 0;
String reply = "IDLE";
const unsigned long WATCHDOG_TIMEOUT = 400;
const unsigned long MOTOR_UPDATE_INTERVAL = 20;
// =====================================================
// MOTOR PINS
// =====================================================
const int LF_IN1 = 18;
const int LF_IN2 = 19;
const int LF_PWM = 23;
const int LR_IN1 = 21;
const int LR_IN2 = 22;
const int LR_PWM = 25;
const int RF_IN1 = 26;
const int RF_IN2 = 27;
const int RF_PWM = 32;
const int RR_IN1 = 16;
const int RR_IN2 = 17;
const int RR_PWM = 33;
const int STBY = 4;
// =====================================================
// DIRECTION CONFIGURATION
// =====================================================
const bool INVERT_LF = true;
const bool INVERT_LR = true;
const bool INVERT_RF = false;
const bool INVERT_RR = false;
// =====================================================
// STATE
// =====================================================
bool deviceConnected = false;
bool robotArmed = false;
bool emergencyStop = false;
int targetLeftPWM = 0;
int targetRightPWM = 0;
int currentLeftPWM = 0;
int currentRightPWM = 0;
unsigned long lastCommandTime = 0;
unsigned long lastMotorUpdate = 0;
// =====================================================
// DRIVER CONTROL
// =====================================================
void enableDrivers() {
    digitalWrite(STBY, HIGH);
}
void disableDrivers() {
    digitalWrite(STBY, LOW);
}
// =====================================================
// INDIVIDUAL MOTOR
// =====================================================
void setMotor(
    int in1,
    int in2,
    int pwmPin,
    int signedPWM,
    bool invert
) {
    signedPWM = constrain(
        signedPWM,
        -MAX_PIVOT_PWM,
        MAX_PIVOT_PWM
    );
    if (signedPWM == 0) {
        analogWrite(pwmPin, 0);
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
        return;
    }
    bool forward = signedPWM > 0;
    if (invert) {
        forward = !forward;
    }
    digitalWrite(
        in1,
        forward ? HIGH : LOW
    );
    digitalWrite(
        in2,
        forward ? LOW : HIGH
    );
    analogWrite(
        pwmPin,
        abs(signedPWM)
    );
}
// =====================================================
// ALL MOTOR OUTPUTS
// =====================================================
void applyMotorOutputs(
    int leftPWM,
    int rightPWM
) {
    setMotor(
        LF_IN1, LF_IN2, LF_PWM,
        leftPWM, INVERT_LF
    );
    setMotor(
        LR_IN1, LR_IN2, LR_PWM,
        leftPWM, INVERT_LR
    );
    setMotor(
        RF_IN1, RF_IN2, RF_PWM,
        rightPWM, INVERT_RF
    );
    setMotor(
        RR_IN1, RR_IN2, RR_PWM,
        rightPWM, INVERT_RR
    );
}
// =====================================================
// STOP AND DISARM
// =====================================================
void stopMotors() {
    disableDrivers();
    targetLeftPWM = 0;
    targetRightPWM = 0;
    currentLeftPWM = 0;
    currentRightPWM = 0;
    applyMotorOutputs(0, 0);
}
void disarmRobot() {
    robotArmed = false;
    reply = "DISARMED";
    stopMotors();
    Serial.println(
        "Robot stopped and disarmed"
    );
}
// =====================================================
// SPEED CONVERSION
// =====================================================
int velocityToPWM(float velocity) {
    float ratio =
        velocity / WHEEL_SPEED_AT_MAX_PWM;
    ratio = constrain(
        ratio,
        -1.0f,
        1.0f
    );
    return round(ratio * MAX_PWM);
}
// =====================================================
// MOVEMENT CONTROL
// =====================================================
void driveVelocity(
    float velocity,
    float yawRate
) {
    if (
        !deviceConnected ||
        !robotArmed ||
        emergencyStop
    ) {
        stopMotors();
        Serial.println("Robot not armed");
        return;
    }
    if (
        !isfinite(velocity) ||
        !isfinite(yawRate)
    ) {
        disarmRobot();
        return;
    }
    if (
        fabs(velocity) > MAX_LINEAR + 0.0001f ||
        fabs(yawRate) > MAX_YAW + 0.0001f
    ) {
        disarmRobot();
        Serial.println(
            "Command exceeds configured limits"
        );
        return;
    }
    lastCommandTime = millis();
    // Temporary stop without disarming.
    if (
        fabs(velocity) < 0.0001f &&
        fabs(yawRate) < 0.0001f
    ) {
        stopMotors();
        return;
    }
    // Separate full pivot control.
    bool pivot = (
        fabs(velocity) < 0.0001f &&
        fabs(yawRate) >= 0.0001f
    );
    if (pivot) {
        if (!PIVOT_PWM) {
            disarmRobot();
            reply = "ERR,PWM";
            return;
        }
        // Full yaw is the full pivot setting. The laptop asks for less
        // once the robot is turning quickly.
        int pwm = round(PIVOT_PWM * yawRate / MAX_YAW);
        targetLeftPWM = pwm;
        targetRightPWM = -pwm;
    } else {
        float leftVelocity =
            velocity +
            yawRate * TRACK_WIDTH / 2.0f;
        float rightVelocity =
            velocity -
            yawRate * TRACK_WIDTH / 2.0f;
        float peak = fmaxf(
            fabsf(leftVelocity),
            fabsf(rightVelocity)
        );
        if (peak > WHEEL_SPEED_AT_MAX_PWM) {
            float scale =
                WHEEL_SPEED_AT_MAX_PWM / peak;
            leftVelocity *= scale;
            rightVelocity *= scale;
        }
        targetLeftPWM = velocityToPWM(
            leftVelocity
        );
        targetRightPWM = velocityToPWM(
            rightVelocity
        );
    }
}
// =====================================================
// PWM RAMPING
// =====================================================
int rampPWM(
    int current,
    int target
) {
    // Reversing a wheel or running a pivot ramps faster than driving off.
    int step = (
        abs(target) > MAX_PWM ||
        abs(current) > MAX_PWM ||
        (current > 0 && target < 0) ||
        (current < 0 && target > 0)
    ) ? PIVOT_STEP : PWM_STEP;
    if (
        (current > 0 && target < 0) ||
        (current < 0 && target > 0)
    ) {
        target = 0;
    }
    if (current < target) {
        current += step;
        if (current > target) {
            current = target;
        }
    } else if (current > target) {
        current -= step;
        if (current < target) {
            current = target;
        }
    }
    return current;
}
void updateMotors() {
    if (
        !deviceConnected ||
        !robotArmed ||
        emergencyStop
    ) {
        disableDrivers();
        return;
    }
    currentLeftPWM = rampPWM(
        currentLeftPWM,
        targetLeftPWM
    );
    currentRightPWM = rampPWM(
        currentRightPWM,
        targetRightPWM
    );
    if (
        currentLeftPWM == 0 &&
        currentRightPWM == 0
    ) {
        disableDrivers();
    } else {
        enableDrivers();
    }
    applyMotorOutputs(
        currentLeftPWM,
        currentRightPWM
    );
}
// =====================================================
// COMMAND PROCESSING
// =====================================================
void processCommand(String command) {
    command.trim();
    command.toUpperCase();
    reply = "ERR";
    if (command.startsWith("P,")) {
        String value = command.substring(2);
        long setting = value.toInt();
        if (deviceConnected && !robotArmed && !emergencyStop &&
            setting > 0 && setting <= MAX_PIVOT_PWM && String(setting) == value) {
            PIVOT_PWM = (int)setting;
            reply = String("OK,P,") + String(PIVOT_PWM);
        } else {
            disarmRobot();
        }
        return;
    }
    if (command == "E") {
        emergencyStop = true;
        disarmRobot();
        reply = "OK,E";
        return;
    }
    if (command == "S") {
        disarmRobot();
        reply = emergencyStop ? "OK,E" : "OK,S";
        return;
    }
    if (command == "A") {
        stopMotors();
        robotArmed = false;
        if (deviceConnected && !emergencyStop) {
            robotArmed = true;
            lastCommandTime = millis();
            reply = "OK,A";
            Serial.println("Robot armed");
        } else {
            Serial.println("Arming rejected");
        }
        return;
    }
    if (command.startsWith("V,")) {
        if (robotArmed && millis() - lastCommandTime >= WATCHDOG_TIMEOUT) {
            disarmRobot();
            return;
        }
        float velocity;
        float yawRate;
        int parsedLength = 0;
        int parsed = sscanf(
            command.c_str(),
            "V,%f,%f%n",
            &velocity,
            &yawRate,
            &parsedLength
        );
        if (
            parsed == 2 &&
            parsedLength == command.length()
        ) {
            driveVelocity(
                velocity,
                yawRate
            );
        } else {
            disarmRobot();
            Serial.println(
                "Invalid velocity packet"
            );
        }
        return;
    }
    disarmRobot(); // Reject unrecognized commands.
}
// =====================================================
// BLE SERVER CALLBACKS
// =====================================================
class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* server) override {
        xSemaphoreTake(
            motorMutex,
            portMAX_DELAY
        );
        deviceConnected = true;
        PIVOT_PWM = 0;
        disarmRobot();
        Serial.println("Laptop connected");
        xSemaphoreGive(motorMutex);
    }
    void onDisconnect(BLEServer* server) override {
        xSemaphoreTake(
            motorMutex,
            portMAX_DELAY
        );
        deviceConnected = false;
        disarmRobot();
        Serial.println("Laptop disconnected");
        xSemaphoreGive(motorMutex);
        server->getAdvertising()->start();
    }
};
// =====================================================
// BLE CHARACTERISTIC CALLBACK
// =====================================================
class MyCharacteristicCallbacks
    : public BLECharacteristicCallbacks {
    void onRead(BLECharacteristic* characteristic) override {
        xSemaphoreTake(motorMutex, portMAX_DELAY);
        String snapshot = reply;
        xSemaphoreGive(motorMutex);
        characteristic->setValue(snapshot.c_str());
    }
    void onWrite(
        BLECharacteristic* characteristic
    ) override {
        auto value = characteristic->getValue();
        String command = String(
            value.c_str()
        );
        xSemaphoreTake(
            motorMutex,
            portMAX_DELAY
        );
        if (
            value.length() > 0 &&
            value.length() <= 20 &&
            command.length() == value.length()
        ) {
            processCommand(command);
        } else {
            disarmRobot();
            Serial.println(
                "Invalid BLE packet length"
            );
        }
        xSemaphoreGive(motorMutex);
    }
};
// =====================================================
// SETUP
// =====================================================
void setup() {
    Serial.begin(115200);
    pinMode(STBY, OUTPUT);
    disableDrivers();
    pinMode(LF_IN1, OUTPUT);
    pinMode(LF_IN2, OUTPUT);
    pinMode(LF_PWM, OUTPUT);
    pinMode(LR_IN1, OUTPUT);
    pinMode(LR_IN2, OUTPUT);
    pinMode(LR_PWM, OUTPUT);
    pinMode(RF_IN1, OUTPUT);
    pinMode(RF_IN2, OUTPUT);
    pinMode(RF_PWM, OUTPUT);
    pinMode(RR_IN1, OUTPUT);
    pinMode(RR_IN2, OUTPUT);
    pinMode(RR_PWM, OUTPUT);
    stopMotors();
    motorMutex = xSemaphoreCreateMutex();
    if (motorMutex == nullptr) {
        Serial.println("Mutex initialization failed");
        while (true) {
            delay(1000);
        }
    }
    BLEDevice::init(DEVICE_NAME);
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(
        new MyServerCallbacks()
    );
    BLEService* service =
        pServer->createService(
            SERVICE_UUID
        );
    pCharacteristic =
        service->createCharacteristic(
            CHARACTERISTIC_UUID,
            BLECharacteristic::PROPERTY_READ |
            BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_WRITE_NR |
            BLECharacteristic::PROPERTY_NOTIFY
        );
    pCharacteristic->setCallbacks(
        new MyCharacteristicCallbacks()
    );
    pCharacteristic->addDescriptor(
        new BLE2902()
    );
    pCharacteristic->setValue("Robot Ready");
    service->start();
    pServer->getAdvertising()->addServiceUUID(SERVICE_UUID);
    pServer->getAdvertising()->setScanResponse(true);
    pServer->getAdvertising()->start();
    Serial.println("========================");
    Serial.println("SBOT CONTROLLER READY");
    Serial.println("BLE: ROBOT_ESP32");
    Serial.print("Maximum linear command: ");
    Serial.println(MAX_LINEAR);
    Serial.print("Maximum yaw command: ");
    Serial.println(MAX_YAW);
    Serial.print("Pivot PWM limit: ");
    Serial.println(MAX_PIVOT_PWM);
    Serial.print("Pivot PWM: ");
    Serial.println(PIVOT_PWM);
    Serial.println("Robot disarmed");
    Serial.println("========================");
}
// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
    xSemaphoreTake(
        motorMutex,
        portMAX_DELAY
    );
    unsigned long now = millis();
    if (
        robotArmed &&
        now - lastCommandTime >= WATCHDOG_TIMEOUT
    ) {
        disarmRobot();
        Serial.println("Watchdog timeout");
    }
    if (
        now - lastMotorUpdate >= MOTOR_UPDATE_INTERVAL
    ) {
        lastMotorUpdate = now;
        updateMotors();
    }
    xSemaphoreGive(motorMutex);
    delay(5);
}
