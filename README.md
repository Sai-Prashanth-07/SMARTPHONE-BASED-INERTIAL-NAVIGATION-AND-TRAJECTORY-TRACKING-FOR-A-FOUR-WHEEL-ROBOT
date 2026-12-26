# Smartphone-Based Inertial Navigation and Trajectory Tracking for a Four-Wheel Robot

A four-wheel robot that follows a path drawn on a laptop dashboard. An Android phone mounted on the robot acts as its navigation unit and camera. The phone estimates the position and heading of the robot from its motion sensors using an inertial navigation system (INS). Phone GPS is available as a separate mode for comparison.

Internship project at CVRDE, Avadi.

## How it works

```mermaid
flowchart LR
    A[Android phone<br/>INS, GPS, camera] -- "Position, UDP 5005" --> B[Laptop server<br/>and dashboard]
    A -- "Video, HTTP 8080" --> B
    B -- "Speed and turn commands, BLE" --> C[ESP32]
    C -- "Direction and PWM" --> D[2 x TB6612FNG<br/>motor drivers]
    D --> E[4 BO motors]
```

1. The user draws a path on the dashboard.
2. The phone sends its live position and heading to the laptop.
3. The server compares the position with the path and sends speed and turn commands to the ESP32.
4. The ESP32 drives the left and right motors to keep the robot on the path.

## Features

- Two localization modes: phone GPS and INS
- INS with quaternion orientation, an error-state Kalman filter and corrections at rest
- Freehand paths up to 5 m long, plus straight and L-shaped presets
- Look-ahead steering, with turns on the spot at sharp corners
- Live camera view from the phone
- Dry runs with the motors off
- INS against GPS accuracy test, saved to `logs/accuracy_tests.csv`
- Stop and emergency stop, with automatic stops for lost data, no progress or leaving the path

## Repository structure

| Folder | Contents |
|---|---|
| `ANDROID APP CODE` | Kotlin source for the phone app: INS, GPS, sensors, camera and data export |
| `ESP32 CODE` | `SbotDrive.ino`, the motor control and BLE firmware |
| `SERVER AND DASHBOARD CODE` | Python server, path tracking and web dashboard |

## Hardware

- ESP32 development board
- 2 x TB6612FNG motor driver modules
- 4 x BO geared DC motors, wheels and chassis
- 2-cell battery (7.4 V nominal)
- LM2596 buck converter, set to 5 V for the ESP32
- Android phone (tested on a Redmi Note 8 Pro)
- Laptop with Wi-Fi and Bluetooth

### Motor driver wiring

| Motor | Driver inputs | ESP32 GPIO |
|---|---|---|
| Front left | AIN1, AIN2, PWMA (left driver) | 18, 19, 23 |
| Rear left | BIN1, BIN2, PWMB (left driver) | 21, 22, 25 |
| Front right | AIN1, AIN2, PWMA (right driver) | 26, 27, 32 |
| Rear right | BIN1, BIN2, PWMB (right driver) | 16, 17, 33 |
| Both drivers | STBY | 4 |

Connect the battery to VM on both drivers and to the LM2596 input. Connect ESP32 3V3 to VCC on both drivers. All grounds must be common.

## Setup

### 1. ESP32

1. Keep the motor power off and the wheels off the ground.
2. Open `SbotDrive.ino` in the Arduino IDE with ESP32 board support installed. If the IDE asks to put the file in a folder named `SbotDrive`, accept.
3. Select your board and port, then upload.

### 2. Android app

The folder contains the Kotlin source files only. To build the app, use an Android Studio project with:

- Package name `com.example.robotnavigation` and minimum SDK 26 (Android 8)
- The `.kt` files from `ANDROID APP CODE`
- The app layout `activity_main.xml` and the camera, location and network permissions in the manifest
- CameraX 1.4.2 (`camera-core`, `camera-camera2`, `camera-lifecycle`, `camera-view`) and `play-services-location` 21.4.0

### 3. Server and dashboard

Use Python 3.11 or 3.12. In a terminal, from the main folder of the repository:

```bash
cd "SERVER AND DASHBOARD CODE"
pip install -r requirements.txt
python selftest.py
python server.py --all --pivot-pwm 120 --pivot-max 200
```

Open http://127.0.0.1:8000 in a browser on the laptop.

## Running the robot

1. Connect the phone and laptop to the same Wi-Fi network or hotspot. Allow Python through the firewall if asked.
2. Mount the phone firmly and upright, with the charging port down and the rear camera facing forward.
3. In the app, select **Mode 2: INS algorithm**. Press **START CAMERA** if you want live video.
4. Keep the robot still until the app shows READY, then press **START RECORDING**. Enter the Android destination shown on the dashboard (laptop IP and port 5005) and press **Start**.
5. On the dashboard, choose a preset or press **Draw Path** and then **Process Path**.
6. Press **Send Trajectory**.
7. Test the path with **Offline dry run** or **Phone dry run**.
8. Press **Connect ESP32**.
9. Place the robot facing along the first leg, wait until it is still and press **Execute trajectory**.

On the map, orange is the planned path, blue is the INS trail and green is the phone GPS trail.

## Result

In a completed outdoor run, phone GPS reported an accuracy of ±3.02 m, which is larger than the width and height of the drawn path. The INS trail stayed close to the path and ended with a path error of 0.039 m. This error is based on the INS position and still needs to be confirmed with taped distances.

## Limitations

- The robot has no wheel encoders, so the INS cannot detect wheel slip.
- The INS detects driving from floor vibration. A loose phone mount or a very smooth floor can affect it.
- The sensor calibration is for one Redmi Note 8 Pro. Other phones may give larger errors.

## Safety

- Keep the wheels off the ground for the first motor test.
- Keep at least 1.5 m clear around the path and the power switch within reach.
- Stop if a motor hums without turning, or if a motor or driver gets hot.

## Team

1. Vishnu Vijay
2. Sai Prashanth P
3. Sudarshan Rajesh
