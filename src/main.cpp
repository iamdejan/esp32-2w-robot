#include <Arduino.h>
#include <Bluepad32.h>

// ================================
// Motor driver pin configuration
// ================================

// Left motor
constexpr int ENA = 25;
constexpr int IN1 = 26;
constexpr int IN2 = 27;

// Right motor
constexpr int ENB = 23;
constexpr int IN3 = 32;
constexpr int IN4 = 33;

// ================================
// Control configuration
// ================================

constexpr int AXIS_MAX = 512; // TODO dejan: remove this later in lieu of normalization
constexpr int DEADZONE = 50; // Larger deadzone means less tolerance of small differences between motors.
constexpr int MAX_PWM = 150;

constexpr unsigned long TIMEOUT_MS = 500;

ControllerPtr myController = nullptr;
unsigned long lastUpdate = 0;
bool armed = false;

// ================================
// Ultrasonic sensor configuration
// ================================

constexpr int TRIG = 5;
constexpr int ECHO = 18;
constexpr unsigned long MEASUREMENT_INTERVAL_MS = 70;
constexpr unsigned long RUMBLE_DURATION_MS = 250;
constexpr unsigned long RUMBLE_INTERVAL_MS = 350;
constexpr unsigned long ECHO_TIMEOUT_MS = 30000UL;
constexpr double SOUND_SPEED = 0.034;
constexpr double TOO_CLOSE_DISTANCE_CM = 8.0;

unsigned long lastMeasurement = 0;
unsigned long lastRumble = 0;
unsigned long lastLEDChangeToRed = 0;

// ================================
// Motor control
// ================================

void setMotor(
    int enablePin,
    int input1,
    int input2,
    int speed
) {
    speed = constrain(speed, -255, 255);

    // Disable motor before changing direction
    analogWrite(enablePin, 0);

    if (speed > 0) {
        digitalWrite(input1, HIGH);
        digitalWrite(input2, LOW);
    } else if (speed < 0) {
        digitalWrite(input1, LOW);
        digitalWrite(input2, HIGH);
    } else {
        digitalWrite(input1, LOW);
        digitalWrite(input2, LOW);
    }

    analogWrite(enablePin, abs(speed));
}

void stopMotors() {
    setMotor(ENA, IN1, IN2, LOW);
    setMotor(ENB, IN3, IN4, LOW);
}

void drive(int leftSpeed, int rightSpeed) {
    setMotor(ENA, IN1, IN2, leftSpeed);
    setMotor(ENB, IN3, IN4, rightSpeed);
}

// ================================
// Bluetooth callbacks
// ================================

void onConnectedController(ControllerPtr ctl) {
    Console.printf(
        "CALLBACK: Controller connected, index=%d\n",
        ctl->index()
    );

    auto properties = ctl->getProperties();

    Console.printf(
        "Model: %s, VID=0x%04x, PID=0x%04x\n",
        ctl->getModelName(),
        properties.vendor_id,
        properties.product_id
    );

    if (myController == nullptr) {
        myController = ctl;
        armed = false;
        lastUpdate = millis();

        stopMotors();

        Console.println("Gamepad is connected!");
    }
}

void onDisconnectedController(ControllerPtr ctl) {
    if (myController == ctl) {
        myController = nullptr;
        armed = false;

        stopMotors();

        Console.println("Gamepad is disconnected");
    }
}

// ================================
// Joystick processing
// ================================

float normalizeAxis(int value) {
    if (abs(value) < DEADZONE) {
        return 0.0f;
    }

    return constrain(
        static_cast<float>(value) / AXIS_MAX,
        -1.0f,
        1.0f
    );
}

void processController(ControllerPtr ctl) {
    float forward = normalizeAxis(-(ctl->axisRY()));
    float steering = normalizeAxis(ctl->axisX());

    // Require neutral sticks after connection or communication timeout
    if (!armed) {
        stopMotors();

        if (forward == 0.0f && steering == 0.0f) {
            armed = true;
        }

        return;
    }

    // Differential drive mixing
    float left = forward - steering;
    float right = forward + steering;

    // Preserve the left/right speed ratio.
    float scale = max(
        1.0f,
        max(abs(left), abs(right))
    );

    left /= scale;
    right /= scale;

    // Convert normalized values to signed PWM.
    int leftSpeed = roundf(left * MAX_PWM);
    int rightSpeed = roundf(right * MAX_PWM);

    drive(leftSpeed, rightSpeed);
}

void processUltrasonicSensor(ControllerPtr ctl) {
    unsigned long now = millis();

    // recommended interval between measurement is 60 ms.
    if (now - lastMeasurement < MEASUREMENT_INTERVAL_MS) {    
        return;
    }

    lastMeasurement = now;

    // read the distance from the ultrasonic sensor,
    // then vibrate the controller.
    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);

    // Reads the echoPin, returns the sound wave travel time in microseconds
    long duration = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_MS);

    // handle missing echoes
    if (duration == 0) {
        Serial.println("No echo received");
        return;
    }

    // Calculate distance
    double distanceCm = duration * SOUND_SPEED / 2.0;
    Serial.printf("Distance: %.2f cm\n", distanceCm);

    if (distanceCm < TOO_CLOSE_DISTANCE_CM) {
        if (lastRumble == 0 || (now - lastRumble) > RUMBLE_INTERVAL_MS) {
            ctl->setColorLED(255, 0, 0);
            lastLEDChangeToRed = now;
            
            ctl->playDualRumble(
                0 /* delayedStartMs */,
                RUMBLE_DURATION_MS,
                0x80 /* weakMagnitude */,
                0x40 /* strongMagnitude */
            );

            lastRumble = now;
            return;
        }
    }

    if ((now - lastLEDChangeToRed) > RUMBLE_DURATION_MS) {
        ctl->setColorLED(0, 0, 255);
    }
}

// ================================
// Arduino setup
// ================================

void setup() {
    Serial.begin(115200);

    // Configure enable pins first
    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    digitalWrite(ENA, LOW);
    digitalWrite(ENB, LOW);

    // Configure direction pins
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    stopMotors();

    Console.printf("Firmware: %s\n", BP32.firmwareVersion());

    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableVirtualDevice(false);
    BP32.enableBLEService(false);
    BP32.forgetBluetoothKeys();

    Console.println("Robot ready");
    
    // Configure ultrasonic sensor
    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    digitalWrite(TRIG, LOW);
}

// ================================
// Arduino main loop
// ================================

void loop() {
    bool dataUpdated = BP32.update();

    if (myController && myController->isConnected()) {
        if (dataUpdated && myController->hasData()) {
            // Check whether/not it's a gamepad, but only after callback.
            // If it's checked at the callback, it will always return false.
            if (myController->isGamepad()) {
                lastUpdate = millis();
                processController(myController);
                processUltrasonicSensor(myController);
            } else {
                stopMotors();
                armed = false;

                Console.println("Unsupported controller type");
            }
        }

        // Stop if controller data becomes stale
        if (millis() - lastUpdate > TIMEOUT_MS) {
            stopMotors();
            armed = false;
        }
    } else {
        stopMotors();
        armed = false;
    }

    delay(10);
}
