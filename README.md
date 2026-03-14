# STM32 Line-Following Robot

An autonomous line-following robot built with STM32 mbed platform, featuring PID control, Bluetooth remote control, and encoder-based speed feedback.

## Features

- **Line Following**: Uses 5 infrared sensors with PID control for accurate line tracking
- **Bluetooth Control**: HM-10 Bluetooth module for remote control and commands
- **Speed Feedback**: Quadrature encoders (QEI) for real-time wheel speed measurement
- **OLED Display**: C12832 LCD display for sensor readings and status
- **Automatic Recovery**: Detects and handles line loss scenarios
- **180° Turn**: Bluetooth-triggered turn-around functionality

## Hardware Requirements

### Microcontroller
- STM32 mbed-compatible board (e.g., NUCLEO-F401RE, DISCO-L476VG)

### Sensors
- 5x Infrared line sensors (analog output)
  - Connected to pins: A5, A4, A2, A3, A1

### Motors
- 2x DC motors with motor drivers
- Right Motor: PC_8 (PWM), PB_13 (Direction), PA_13 (Bipolar)
- Left Motor: PB_14 (PWM), PB_15 (Direction), PA_14 (Bipolar)
- Enable pin: PB_12

### Encoders
- 2x Quadrature encoders (624 pulses per revolution)
  - Right encoder: PC_2, PC_3
  - Left encoder: PC_5, PC_4

### Communication
- HM-10 Bluetooth module: PA_11 (TX), PA_12 (RX), 9600 baud
- USB Serial: USBTX, USBRX (for debugging)

### Display
- C12832 OLED LCD: D11, D13, D12, D7, D4

## Software Requirements

- [mbed OS](https://os.mbed.com/) or mbed Classic
- mbed compiler or mbed Studio
- Required mbed libraries:
  - `C12832` (LCD display library)
  - `QEI` (Quadrature Encoder Interface library)

## Installation

1. Clone this repository:
```bash
git clone <your-repo-url>
cd STM32
```

2. Import the project into mbed Studio or mbed online compiler

3. Add required libraries:
   - C12832 LCD library
   - QEI encoder library

4. Compile and flash to your STM32 board

## Configuration

### PID Parameters
Adjust these constants in `main.cpp` to tune line-following performance:
```cpp
#define Kp 0.12      // Proportional gain
#define Kd 0.07      // Derivative gain
#define Kps 0.0      // Speed control gain (currently disabled)
```

### Physical Constants
```cpp
#define WHEEL_DIAMETER 0.079  // Wheel diameter in meters
```

### Turn Parameters
Adjust `target_pulses` in `turn_around()` function to fine-tune 180° turn:
```cpp
int target_pulses = 700; // Adjust for your robot's turning radius
```

## Bluetooth Commands

The robot accepts the following Bluetooth commands via HM-10 module:

- **'A'**: Set low speed (0.3) and start/resume movement
- **'B'**: Set medium speed (0.25) and start/resume movement
- **'S'**: Stop the robot
- **'T'**: Perform 180-degree turn

## Operation

1. Power on the robot
2. Place robot on a line-following track
3. Send Bluetooth command 'A' or 'B' to start
4. Robot will follow the line autonomously
5. If line is lost for >0.1 seconds, robot pauses and waits for line recovery
6. Send 'S' to stop at any time

## Control Algorithm

### Line Following
- Uses weighted sensor reading: `error = s1*2 + s2*1 + s3*(-1) + s4*(-2)`
- PID controller calculates correction: `correction = Kp*error + Kd*derivative`
- Motor speeds: `left = base_speed - correction`, `right = base_speed + correction`

### Speed Control
- Encoders measure wheel RPM
- Converts to linear speed: `speed = (RPM * circumference) / 60`
- Speed control loop available but currently disabled (Kps = 0)

### Black Line Detection
- If all sensors detect black for >0.1s, robot pauses
- Automatically resumes when line is detected again

## Display Information

The OLED display shows:
- Line 1: Real-time sensor values (s1, s2, s3, s4, s5)
- Line 2: Current Bluetooth command status (BT:A, BT:B, BT:S, BT:T)

## Troubleshooting

### Robot doesn't follow line accurately
- Adjust Kp and Kd PID parameters
- Calibrate sensor thresholds (currently 0.5 for s1-s4, 0.25 for s5)
- Check sensor mounting height and alignment

### Robot stops unexpectedly
- Check if all sensors are detecting black (line lost)
- Verify Bluetooth connection if using remote control
- Check encoder connections if speed feedback is enabled

### Turn function not accurate
- Adjust `target_pulses` value in `turn_around()` function
- Verify motor directions and encoder polarity

## Project Structure

```
STM32/
├── main.cpp          # Main program code
├── README.md         # This file
└── .gitignore        # Git ignore file
```

## License

This project is provided as-is for educational purposes.

## Contributing

Feel free to submit issues or pull requests for improvements!

## Author

Jerry Wang
