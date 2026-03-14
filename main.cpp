#include "mbed.h"
#include "C12832.h"
#include "QEI.h"

// PID Control Parameters
#define Kp 0.12      // Proportional gain for line following
#define Kd 0.07      // Derivative gain for line following
#define Kps 0.0      // Proportional gain for speed control (currently disabled)

// Physical Constants
#define PI 3.14159265359
#define WHEEL_DIAMETER 0.079              // Wheel diameter in meters
#define WHEEL_CIRCUMFERENCE (PI * WHEEL_DIAMETER)
#define PWM_PERIOD 0.00005f               // PWM period in seconds (20kHz)

// Hardware Pin Definitions
PwmOut MotorR(PC_8), MotorL(PB_14);
DigitalOut En(PB_12);
DigitalOut Direction1(PB_13), Bipolar1(PA_13);
DigitalOut Direction2(PB_15), Bipolar2(PA_14);

// Timers
Timer blackTimer;      // Timer for detecting black line timeout
Timer speedTimer;      // Timer for speed calculation

// Display and Communication
C12832 lcd(D11, D13, D12, D7, D4);        // OLED display
Serial pc(USBTX, USBRX);                  // Serial for debugging
Serial hm10(PA_11, PA_12);                // HM-10 Bluetooth module

// Infrared Line Sensors
AnalogIn s1(A5), s2(A4), s3(A2), s4(A3), s5(A1);

// Quadrature Encoders
QEI WheelR(PC_2, PC_3, NC, 624);         // Right wheel encoder (624 pulses per revolution)
QEI WheelL(PC_5, PC_4, NC, 624);         // Left wheel encoder

// Global Variables
float current_speed_ms_left_motor = 0.0f;
float current_speed_ms_right_motor = 0.0f;
int prev_pulses_R = 0, prev_pulses_L = 0;
bool stopped = false;
bool blackTimerRunning = false;
int current_pulses_R = 0, current_pulses_L = 0;
float target_speed_L = 0.0f, target_speed_R = 0.0f;
float pwm_correction_L = 0.0f, pwm_correction_R = 0.0f;
bool paused_from_black = false;

/**
 * Performs a 180-degree turn by rotating the robot in place
 */
void turn_around() {
    // Set motor directions (both forward if motors are physically mirrored)
    Direction1 = 1;
    Direction2 = 1;
    Bipolar1 = 1;
    Bipolar2 = 1;

    // Reset encoders
    WheelR.reset();
    WheelL.reset();

    int target_pulses = 700; // Adjust this value to fine-tune 180° turn

    while (WheelR.getPulses() < target_pulses) {
        MotorL.write(0.35f); // Left motor slower
        MotorR.write(0.75f); // Right motor faster
    }

    // Stop motors
    MotorL.write(0.5f);
    MotorR.write(0.5f);
    wait(0.5);
}

/**
 * Checks for Bluetooth commands and updates robot behavior accordingly
 * @param base_Speed Reference to base speed variable to modify
 */
void check_bluetooth(float &base_Speed) {
    if (hm10.readable()) {
        char c = hm10.getc();
        if (c == 'A') {
            base_Speed = 0.3f; // Set low speed when 'A' is received
            stopped = false;
            lcd.locate(0, 30);
            lcd.printf("BT:A");
        } else if (c == 'B') {
            base_Speed = 0.25f; // Set high speed when 'B' is received
            stopped = false;
            lcd.locate(0, 30);
            lcd.printf("BT:B");
        } else if (c == 'S') {
            stopped = true;
            lcd.locate(0, 30);
            lcd.printf("BT:S");
        } else if (c == 'T') {
            turn_around(); // Perform 180-degree turn when 'T' is received
            lcd.locate(0, 30);
            lcd.printf("BT:T");
        }
    }
}

/**
 * Main program entry point
 */
int main() {
    // Initialize hardware
    En = 1;
    Direction1 = 1;
    Direction2 = 1;
    Bipolar1 = 1;
    Bipolar2 = 1;
    MotorR.period(PWM_PERIOD);
    MotorL.period(PWM_PERIOD);
    hm10.baud(9600); // Set baud rate to 9600
    speedTimer.start();

    // Control variables
    float base_Speed = 0.5f;
    float left_Speed, right_Speed;
    float left_speed_error, right_speed_error;
    float pwm_left, pwm_right;
    float correction, error = 0, last_error = 0, derivative;

    // Main control loop
    while (1) {
        wait_us(5000); // Control frequency ~200Hz

        // Check for Bluetooth commands
        check_bluetooth(base_Speed);

        // Stop motors if stopped flag is set
        if (stopped == true) {
            MotorL.write(0.5f);
            MotorR.write(0.5f);
            continue;
        }

        // Read infrared sensor values (inverted: 1 = white, 0 = black)
        float s1_value = 1 - s1.read();
        float s2_value = 1 - s2.read();
        float s3_value = 1 - s3.read();
        float s4_value = 1 - s4.read();
        float s5_value = 1 - s5.read();

        // Handle pause from black line detection
        if (paused_from_black == true) {
            bool still_all_black = s1_value < 0.5 && s2_value < 0.5 && 
                                   s3_value < 0.5 && s4_value < 0.5 && 
                                   s5_value < 0.25;
            if (still_all_black) {
                MotorL.write(0.5f);
                MotorR.write(0.5f);
                continue;
            } else {
                paused_from_black = false; // Resume only if line is found
            }
        }

        // Detect if all sensors see black (line lost)
        bool all_black = s1_value < 0.5 && s2_value < 0.5 && 
                        s3_value < 0.5 && s4_value < 0.5 && 
                        s5_value < 0.25;

        if (all_black) {
            if (!blackTimerRunning) {
                blackTimer.start();
                blackTimerRunning = true;
            }

            // If black detected for more than 0.1 seconds, pause
            if (blackTimer.read() >= 0.1f) {
                MotorL.write(0.5f);
                MotorR.write(0.5f);
                paused_from_black = true;
                blackTimer.stop();
                blackTimer.reset();
                blackTimerRunning = false;
                continue;
            }
        } else {
            // Reset black timer if line is detected
            if (blackTimerRunning) {
                blackTimer.stop();
                blackTimer.reset();
                blackTimerRunning = false;
                paused_from_black = false;
            }
        }

        // Calculate wheel speeds from encoders
        float delta_time = speedTimer.read();
        speedTimer.reset();

        current_pulses_R = WheelR.getPulses();
        current_pulses_L = WheelL.getPulses();

        float delta_r = current_pulses_R - prev_pulses_R;
        float delta_l = current_pulses_L - prev_pulses_L;

        prev_pulses_R = current_pulses_R;
        prev_pulses_L = current_pulses_L;

        float rpm_R = (delta_r / 624.0f) * (60.0f / delta_time);
        float rpm_L = (delta_l / 624.0f) * (60.0f / delta_time);

        current_speed_ms_right_motor = (rpm_R * WHEEL_CIRCUMFERENCE) / 60.0f;
        current_speed_ms_left_motor = (rpm_L * WHEEL_CIRCUMFERENCE) / 60.0f;

        // Line following PID control
        last_error = error;
        error = s1_value * (2) + s2_value * (1) + s5_value * 0 + 
                s3_value * (-1) + s4_value * (-2);
        derivative = error - last_error;
        correction = Kp * error + Kd * derivative;

        // Calculate target speeds for each motor
        left_Speed = base_Speed - correction;
        right_Speed = base_Speed + correction;

        target_speed_L = left_Speed;
        target_speed_R = right_Speed;

        // Speed control (currently disabled with Kps = 0)
        float speed_error_L = target_speed_L - current_speed_ms_left_motor;
        float speed_error_R = target_speed_R - current_speed_ms_right_motor;

        float max_speed = 2.44f; // Max speed in m/s corresponding to PWM = 1.0

        float target_pwm_L = target_speed_L / max_speed;
        float target_pwm_R = target_speed_R / max_speed;

        pwm_correction_L = target_pwm_L + Kps * speed_error_L;
        pwm_correction_R = target_pwm_R + Kps * speed_error_R;

        // Clamp PWM values to valid range [0.0, 1.0]
        pwm_left = (pwm_correction_L > 1.0f) ? 1.0f : 
                   ((pwm_correction_L < 0.0f) ? 0.0f : pwm_correction_L);
        pwm_right = (pwm_correction_R > 1.0f) ? 1.0f : 
                    ((pwm_correction_R < 0.0f) ? 0.0f : pwm_correction_R);

        // Apply PWM to motors
        MotorL.write(pwm_left);
        MotorR.write(pwm_right);

        // Display sensor values on LCD
        lcd.locate(0, 0);
        lcd.printf("%.2f, %.2f, %.2f, %.2f, %.2f",
                   s1_value, s2_value, s3_value, s4_value, s5_value);
    }
}
