# Cat-And-Mouse-H335

This project presents a dual-microcontroller robotic system designed for autonomous target tracking. An **ESP32-S3** camera module captures visual data and runs a custom Core-Halo co-occurrence algorithm to detect a green laser, while an **Arduino Nano 33 BLE** processes the tracking coordinates to manage differential-drive locomotion through an **L293D** motor driver (Built with a team of 2).

---

## 📂 Table of Contents

* [1. Arduino Nano Motor Controller (`ArduinoNanoSense/GestureDrivenCar/`)](#1-arduino-nano-motor-controller-arduinonanosensegesturedrivencar)
  * [`GestureDrivenCar.ino`](#gesturedrivencarino)
* [2. ESP32-S3 Vision System (`ESP32S3/`)](#2-esp32-s3-vision-system-esp32s3)
  * [`main.cpp`](#maincpp)
  * [`recording.py`](#recordingpy)

---

## 1. Arduino Nano Motor Controller (`ArduinoNanoSense/GestureDrivenCar/`)

### `GestureDrivenCar.ino`

This firmware runs on an **Arduino Nano 33 BLE** to act as the differential-drive motor controller for the green laser-dot tracking robot. It receives real-time tracking coordinates via serial communication (`Serial1`) from the **ESP32-S3 camera** vision system, processes them through a Proportional-Derivative (PD) control loop, and drives DC motors using an L293D motor driver.

#### 📌 Pinout & Hardware Configuration

The controller interfaces with the L293D motor driver via dedicated digital and PWM pins:

| Component / Function | Pin Assignment | Description |
| :--- | :--- | :--- |
| **Left Motor IN1** | `D2` | Direction control pin 1 |
| **Left Motor IN2** | `D3` | Direction control pin 2 |
| **Left Motor Enable** | `D6` | PWM speed control (EN) |
| **Right Motor IN1** | `D4` | Direction control pin 1 |
| **Right Motor IN2** | `D5` | Direction control pin 2 |
| **Right Motor Enable** | `D7` | PWM speed control (EN) |
| **Polarity & Steering** | `L_INVERT`, `R_INVERT`, `STEER_INVERT` | Hardware inversion flags ensuring forward motion and proper steering orientation |

#### 🎛️ Tuning & Control Parameters

Robot speed, steering responsiveness, and movement characteristics are defined by the following global tuning constants:

* **Speed & PWM Settings**
  * `BASE_SPEED = 145`: Default cruising PWM speed (range 0–255)
  * `MIN_PWM = 95`: Minimum PWM floor applied to overcome the voltage drop of the L293D driver
* **PD Controller Gains**
  * `KP = 120.0f`: Proportional steering gain for responsive tracking adjustment
  * `KD = 30.0f`: Derivative damping gain to minimize oscillation and smooth transitions
* **Deadzones & Thresholds**
  * `DEADZONE = 0.08f`: Straight-ahead tolerance range where no steering correction is applied
  * `PIVOT_THRESH = 0.70f`: Error threshold that triggers an in-place pivot maneuver when the target offset is sharp

#### 📡 Serial Communication Protocol

The Arduino listens on `Serial1` at a baud rate of `115200` for comma-delimited packets transmitted by the **ESP32-S3 camera** vision system:

* **Packet Syntax:** `S,err,cy,n,found`
  * `S`: Packet header identifier
  * `err`: Horizontal tracking error value
  * `cy`: Vertical center coordinate of the detected target
  * `n`: Blob size/pixel count indicator
  * `found`: Detection status (`1` if the laser is found, `0` otherwise)

#### 🛡️ Safety & Proximity Limits

To prevent physical collisions, tipping, or runaway behavior during loss of connection, built-in safety boundaries automatically halt the vehicle:

* **Proximity Stop Boundaries (QVGA 320x240 Scale)**
  * `MAX_Y_BUMPER = 232`: Stops the car immediately if the target approaches the bottom edge of the frame
  * `MAX_BLOB_WALL = 320`: Stops the car if the close-up core and halo fill too large an area
* **Signal Failsafe Timeout**
  * `TIMEOUT_MS = 350`: Automatically invokes `stopCar()` if no valid serial packets are received within 350 milliseconds

---

## 2. ESP32-S3 Vision System (`ESP32S3/src/`)

### `main.cpp`

This firmware runs on an **ESP32-S3 CAM** module to act as the vision and tracking processor for the robot. It implements a custom **Core-Halo Co-Occurrence Detector** configured specifically for **green lasers** to precisely isolate the dot from ambient light and reflections, hosts a local Wi-Fi Access Point and web streaming interface, and transmits real-time tracking metrics via UART to the motor controller.

#### 👁️ Core-Halo Co-Occurrence Detection Algorithm

Unlike basic color thresholding, the detector matches the physical signature of a green laser dot on CMOS sensors:
* **Saturated Core Check:** Identifies bright saturated white/light-green core pixels (`G >= 220`, `R >= 150`, `B >= 150`).
* **Pure-Green Halo Check:** Identifies the surrounding diffraction halo where green is dominant (`G >= 130` and `G >= 2 * max(R, B) + haloThresh`)
* **Spatial Co-Occurrence:** Verifies that a saturated core exists within 5 pixels of a pure-green halo pixel to reject green clothing, objects, or glare.
* **Centroid & Error Calculation:** Computes the precise centroid of the confirmed green laser dot and derives a normalized horizontal error (`err`) ranging from -1.0 to 1.0.

#### 🌐 Wi-Fi Access Point & Web Interface

The ESP32-S3 creates a standalone Wi-Fi Access Point to allow live monitoring and tuning via browser:
* **AP SSID:** `ESP32S3-CamTest` (Password: `12345678`)
* **Endpoints:**
  * `http://192.168.4.1/`: Web UI dashboard with live image stream, status telemetry, and tuning sliders (including Halo Green adjustment).
  * `http://192.168.4.1/stream`: MJPEG live video stream (port 81).
  * `http://192.168.4.1/status`: JSON telemetry endpoint providing current tracking coordinates, FPS, error, and sensor parameters.
  * `http://192.168.4.1/set`: Query parameter endpoint to adjust exposure (`exp`), gain (`gain`), halo threshold (`haloThresh`), and mask view (`mask`) on the fly.

#### 🔌 Serial Steering Output & Pinout

The ESP32-S3 communicates tracking data to the Arduino Nano 33 BLE motor controller over UART:
* **UART Configuration:** `Serial1` (`STEER_UART_NUM = 1`, Baud: `115200`)
* **Pins:** RX pin `3`, TX pin `40`
* **Packet Output Format:** `S,err,cy,n,found\n` (where `err` is horizontal error, `cy` is vertical center, `n` is pixel count/size, and `found` is `1` or `0`).

### `recording.py`

A Python OpenCV utility script designed to connect to the ESP32-S3 video stream (`http://192.168.4.1:81/stream`), decode the MJPEG chunks, display a live monitoring window, and save the tracking footage to an MP4 video file (`laser_tracking_record.mp4`).

---

## 3. Project Images
<img width="620" height="560" alt="Screenshot 2026-12-13 at 1 16 47 PM" src="https://github.com/user-attachments/assets/bf3a1804-2307-4046-a748-669bf43c295d" />

---

## 4. AI Usage & Attribution Disclosure

During the development of **Cat-And-Mouse-H335**, generative AI tools were used strictly as a learning aid, debugging assistant, and documentation reference—never to generate the complete solution outright. All system architecture, hardware wiring, Core-Halo co-occurrence logic, PD control calibration, and physical testing were designed, implemented, and verified by the team.

### How AI Was Used to Support Learning
* **API & Hardware Reference:** Clarifying Espressif (`esp_camera.h`, `esp_http_server.h`) and Arduino (`Serial1`, FreeRTOS task pinning) documentation to understand non-blocking streaming and inter-processor UART communication.
* **Algorithm & Signal Processing Concepts:** Exploring color-space math (RGB565 bit-unpacking and channel ratios) and Proportional-Derivative (PD) damping concepts to reduce robot oscillation.
* **Debugging & Optimization:** Troubleshooting multipart MJPEG byte-boundary parsing in Python (`recording.py`) and diagnosing PWM deadband behavior on the L293D driver.

### Prompts Used
* *"How do you unpack 16-bit RGB565 pixel data into separate 8-bit R, G, and B channels in C++ on an ESP32?"*
* *"Explain how a derivative (D) term in a PD controller helps reduce side-to-side oscillation when a differential-drive robot tracks a target."*
* *"How does `esp_http_server` handle serving a live MJPEG video stream on a separate port without blocking a main loop on the ESP32-S3?"*
* *"Why do DC motors stall at low PWM values when driven through an L293D H-bridge, and how is a minimum PWM floor typically implemented?"*
* *"How do JPEG start (`0xFFD8`) and end (`0xFFD9`) byte markers work when reading an HTTP MJPEG stream in Python with OpenCV?"*


