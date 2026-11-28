# 🚦 Adaptive Traffic Signal Control System
## Comprehensive Technical Documentation & Project Manual

---

## 📌 1. Project Overview & Objective

Traditional urban traffic signals operate on **fixed-time schedules**, allocating identical green times to roads regardless of actual vehicle queues. This results in severe traffic congestion, unnecessary engine idling, fuel wastage, and delays on busy lanes while empty lanes remain green.

This **Adaptive Traffic Signal Control System** is an end-to-end Intelligent Transportation System (ITS) that dynamically manages traffic flow at a 4-way intersection (North, South, East, West). 

### How It Works:
1. **Visual Perception**: A camera (smartphone via DroidCam / IP Webcam, or dedicated USB camera) monitors the 4 intersection approaches.
2. **Real-time Vehicle Detection**: The computer vision pipeline analyzes each road's Region of Interest (ROI) with adaptive background subtraction, CLAHE illumination equalization, Gaussian filtering, morphological filtering, and temporal median smoothing.
3. **Density Calculation**: The system continuously computes the real-time vehicle density on each approach.
4. **Adaptive Scheduling Algorithm**: Dynamic green time is calculated based on vehicle queues:
   $$\text{Green Time} = \text{clamp}\big(\text{Base Time} + (\text{Queue Count} \times \text{Time per Vehicle}),\ \text{Min Green},\ \text{Max Green}\big)$$
5. **IoT Wireless Actuation**: The desktop system transmits vehicle counts via an HTTP REST API to an **ESP32 microcontroller**, which executes a non-blocking finite state machine to control a four-pixel WS2812B (NeoPixel) traffic signal.

---

## 🏛️ 2. System Architecture

```mermaid
graph TD
    subgraph SENSING["1. Sensing & Video Ingestion"]
        CAM["Smartphone Camera / Webcam (DroidCam)"] -->|USB DirectShow / Wi-Fi RTSP| CAP["OpenCV Video Capture Engine"]
    end

    subgraph PROCESSING["2. Computer Vision & Decision Engine (app.py)"]
        CAP --> PRE["Image Preprocessing (CLAHE / Grayscale / Blur)"]
        PRE --> DET{"Detection Engine"}
        DET --> BG["Background Subtraction + Morphological Ops"]
        BG --> ROI["ROI Spatial Bounding Box Filter"]
        ROI --> MEDIAN["Temporal Rolling Median Filter (7-frame buffer)"]
        MEDIAN --> DENSITY["Lane Vehicle Counts: North, East, South, West"]
        DENSITY --> DECISION["Phase Prioritization (Phase A vs Phase B)"]
    end

    subgraph DASHBOARD["3. Modern UI Control Center"]
        DENSITY --> GUI["CustomTkinter Dark Dashboard"]
        DECISION --> GUI
        GUI -->|Live Settings & Tuning| PROCESSING
        GUI -->|Drag-and-Drop ROIs| ROI
    end

    subgraph IOT["4. Hardware Telemetry & Actuation"]
        DENSITY -->|HTTP POST /counts JSON| ESP32["ESP32 Microcontroller (Wi-Fi WebServer)"]
        ESP32 -->|GPIO 18, non-blocking millis state machine| LEDS["4 WS2812B RGB LEDs (N, E, S, W)"]
        ESP32 -.->|HTTP Response Status / State| GUI
    end
```

---

## 📁 3. Complete Project File Directory & Contents

Below is the directory structure of the project and an explanation of every file:

```
adpative signal/
├── app.py                         # Unified GUI Desktop Dashboard & Control Center
├── run_app.bat                    # One-click Windows desktop batch launcher
├── app_settings.json              # Saved application settings & detection tuning parameters
├── roi_config.json                # Saved coordinates of the 4 lane detection boxes
├── requirements.txt               # Python package dependencies
│
├── esp32_traffic_light/
│   └── esp32_traffic_light.ino   # Complete Arduino C++ firmware for the ESP32
│
├── step1_camera_test.py           # Diagnostic Step 1: Camera connection & stream tester
├── step2_roi_selector.py          # Diagnostic Step 2: Standalone 4-lane ROI calibration tool
├── step3_vehicle_detection.py     # Diagnostic Step 3: Standalone vehicle detection tester
├── step4_esp32_sender_test.py     # Diagnostic Step 4: Standalone ESP32 HTTP mock sender
├── step5_full_system.py           # Diagnostic Step 5: Lightweight headless full integration
├── check_droidcam_web.py          # Diagnostic utility: Verifies DroidCam browser/MJPEG port
├── diagnose_camera.py             # Diagnostic utility: Probes all available Windows camera indices
│
└── PROJECT_DOCUMENTATION.md       # This comprehensive project documentation manual
```

### Detailed Breakdown of Key Files

| File | Role & Contents |
| :--- | :--- |
| **`app.py`** | **The main project application.** Built with `CustomTkinter` and `OpenCV`. Contains: <br>• Real-time video canvas with interactive ROI lane drawing.<br>• CLAHE background-subtraction detection.<br>• Temporal median smoothing filter (`deque(maxlen=7)`) to prevent vehicle count flickering.<br>• Non-blocking ESP32 sender thread (`requests.post`).<br>• Real-time traffic signal phase HUD (Phase A / Phase B status & timers).<br>• Single-instance socket guard (`port 49199`) to prevent dual-instance camera lockouts. |
| **`run_app.bat`** | **Windows Desktop Launcher.** Runs `python app.py` with one double-click without needing terminal commands. Keeps the window open if an error occurs so logs can be inspected. |
| **`app_settings.json`** | **Persistent configuration file.** Stores: camera source index/URL, ESP32 IP address & port, send frequency, and detection thresholds (blur kernel, min contour area, morph kernel). |
| **`roi_config.json`** | **Lane coordinate storage.** Stores the `[x, y, width, height]` coordinates for the 4 intersection lanes (`North`, `East`, `South`, `West`). Automatically loaded and scaled by `app.py`. |
| **`requirements.txt`** | **Dependencies list.** Lists required Python libraries: `customtkinter`, `numpy`, `opencv-python`, `Pillow`, and `requests`. |
| **`esp32_traffic_light/esp32_traffic_light.ino`** | **ESP32 Firmware.** Arduino C++ firmware for one chain of four WS2812B RGB LEDs on GPIO 18. It provides `/counts`, `/status`, and `/emergency`, runs the four-phase non-blocking `millis()` state machine, and includes count and emergency communication timeouts. |
| **`step1_camera_test.py`** | Standalone tool to test camera streams, verify FPS, and check DroidCam index compatibility. |
| **`step2_roi_selector.py`** | Standalone GUI for visually defining North, East, South, and West lane bounding boxes and exporting them to `roi_config.json`. |
| **`step3_vehicle_detection.py`** | Standalone script demonstrating background subtraction, foreground thresholding, and contour counting in terminal/OpenCV window. |
| **`step4_esp32_sender_test.py`** | Unit testing script that sends simulated traffic counts to the ESP32 IP over Wi-Fi without needing a camera. |
| **`step5_full_system.py`** | Minimal console-driven version of the complete integrated loop (camera + detection + ESP32 HTTP dispatch) without the CustomTkinter GUI. |

---

## 🔌 4. Hardware Architecture & Circuit Diagram

The physical traffic signal uses **four WS2812B addressable RGB LEDs**, not twelve separate LEDs. Each LED can show red, yellow, green, or off, so one LED represents one road approach.

### Required Components

- **ESP32 DevKit v1**
- **4 WS2812B RGB LEDs** wired as one data chain (or a four-pixel WS2812B module)
- **Regulated external 5 V power supply** sized for the LEDs
- Breadboard and jumper wires
- Optional but recommended: 330–470 Ω resistor in the data wire and 1000 µF capacitor across LED 5 V/GND near the first LED
- Smartphone camera (DroidCam/IP Webcam) or USB webcam

### Wiring

| Connection | Connect to |
| :--- | :--- |
| ESP32 **GPIO 18** | `DIN` on the first WS2812B LED |
| External supply **+5 V** | `5V` on the WS2812B LED chain |
| External supply **GND** | `GND` on the WS2812B LED chain |
| ESP32 **GND** | The same external-supply/LED ground |

> [!IMPORTANT]
> The ESP32 ground and external power-supply ground **must be connected together**. Do not connect the external 5 V supply to the ESP32's 3.3 V pin. Confirm that the data wire enters `DIN`, not `DOUT`.

### WS2812B Pixel Mapping

| Pixel position in chain | Junction lane |
| :--- | :--- |
| Pixel 0 (first LED after `DIN`) | North |
| Pixel 1 | East |
| Pixel 2 | South |
| Pixel 3 (last LED) | West |

The mapping is defined at the top of `esp32_traffic_light.ino` and can be changed there if the physical order differs.

---

## 🧠 5. Computer Vision & Detection Pipeline

The system uses fixed-reference background subtraction. Start it with an unobstructed road view so it can calibrate its background before objects enter the lane ROIs. The reference is frozen during counting, so a stationary vehicle remains foreground instead of being absorbed into the background. Use **Rebuild Background** only when the road is empty, for example after a major lighting or camera-position change.

### Adaptive Background Subtraction
- **Illumination Equalization**: Frames pass through **CLAHE** (Contrast Limited Adaptive Histogram Equalization) with `clipLimit=2.0` and `tileGridSize=(8, 8)` to eliminate sudden shadows and sunlight shifts.
- **Gaussian Smoothing**: Filtered using a $(21 \times 21)$ kernel to remove sensor noise.
- **Morphological Closing**: Uses an elliptical morphological kernel to close holes in vehicle roofs and bodies.
- **Contour Merging (`merge_vehicle_boxes`)**: Proximity-based bounding box merging prevents a single large vehicle (like a truck or bus) from being double-counted as multiple cars.

### Anti-Flicker Temporal Median Filter
Raw computer vision feeds can fluctuate from frame to frame due to lighting reflections. `app.py` passes all raw lane counts through a 7-frame FIFO history queue (`collections.deque(maxlen=7)`) and computes the **statistical median**:
$$\text{Filtered Count} = \text{median}\big([c_{t-6}, c_{t-5}, \dots, c_t]\big)$$
This completely eliminates 1-frame false counts or dropouts.

---

## 🚦 6. Adaptive Phase Scheduling Logic

The traffic junction operates under a **Two-Phase Intersection Model**:

- **Phase A**: Controls the **North ↔ South** corridor.
- **Phase B**: Controls the **East ↔ West** corridor.

```mermaid
stateDiagram-v2
    [*] --> PHASE_A_GREEN
    
    PHASE_A_GREEN --> PHASE_A_YELLOW: Green timer expires (T_green_A)
    PHASE_A_YELLOW --> PHASE_B_GREEN: Yellow duration expires (2.0s)
    
    PHASE_B_GREEN --> PHASE_B_YELLOW: Green timer expires (T_green_B)
    PHASE_B_YELLOW --> PHASE_A_GREEN: Yellow duration expires (2.0s)

    note right of PHASE_A_GREEN
        North & South: GREEN
        East & West: RED
    end note

    note right of PHASE_B_GREEN
        East & West: GREEN
        North & South: RED
    end note
```

### Dynamic Green Time Formula
When Phase A or Phase B starts, the ESP32 calculates its allocated green time:

$$\text{Green Time (ms)} = \text{BASE\_GREEN\_TIME} + \Big(\sum \text{Cars in Active Lanes}\Big) \times \text{TIME\_PER\_CAR}$$

Subject to limits:
$$\text{MIN\_GREEN} \le \text{Green Time} \le \text{MAX\_GREEN}$$

| Parameter | Default Value | Explanation |
| :--- | :--- | :--- |
| `BASE_GREEN_TIME` | `5000 ms` (5.0s) | Minimum guaranteed green time even with low traffic |
| `TIME_PER_CAR` | `2000 ms` (2.0s) | Extra clearance time granted per detected vehicle |
| `MIN_GREEN` | `3000 ms` (3.0s) | Absolute minimum threshold |
| `MAX_GREEN` | `20000 ms` (20.0s) | Prevents starving the opposing corridor |
| `YELLOW_DURATION` | `2000 ms` (2.0s) | Fixed safe transition buffer |
| `COUNTS_TIMEOUT` | `10000 ms` (10.0s) | Failsafe watchdog timer (if PC disconnects) |

---

## 🌐 7. Network Telemetry & HTTP API

Communication between the desktop detection engine and the ESP32 takes place over local Wi-Fi or LAN via HTTP REST:

### 1. Send Vehicle Counts
- **Method**: `POST`
- **Endpoint**: `http://<ESP32_IP>:80/counts`
- **Headers**: `Content-Type: application/json`
- **Request Body**:
  ```json
  {
    "north": 4,
    "east": 1,
    "south": 3,
    "west": 0
  }
  ```
- **Response**: `200 OK`
  ```json
  {
    "state": "PHASE_A_GREEN",
    "north": 4,
    "east": 1,
    "south": 3,
    "west": 0,
    "emergency": "",
    "phase_ms_remaining": 9000
  }
  ```

### 2. Query Controller Status
- **Method**: `GET`
- **Endpoint**: `http://<ESP32_IP>:80/status`
- **Response**:
  ```json
  {
    "state": "PHASE_A_GREEN",
    "north": 4,
    "south": 3,
    "east": 1,
    "west": 0,
    "emergency": "",
    "phase_ms_remaining": 9000
  }
  ```

### 3. Emergency Priority

- **Method**: `POST`
- **Endpoint**: `http://<ESP32_IP>:80/emergency`
- **Request body** (example for an ambulance approaching from West):
  ```json
  { "lane": "west" }
  ```

Valid lane values are `north`, `east`, `south`, and `west`. During an active emergency, the chosen WS2812B pixel flashes green and the other three pixels are red. Send a blank lane to cancel it:

```json
{ "lane": "" }
```

For safety, the ESP32 also cancels emergency display automatically if it receives no refreshed emergency request for 5 seconds. The desktop app handles this refresh while the emergency control is active.

---

## 🚀 8. Setup & Step-by-Step Execution Guide

### Step 1: Install Python Dependencies
Open PowerShell or Command Prompt in the project directory:
```powershell
pip install -r requirements.txt
```

### Step 2: Flash the ESP32 Microcontroller
1. Install [Arduino IDE](https://www.arduino.cc/en/software).
2. Go to **File → Preferences** and add the ESP32 Board URL:
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
3. Go to **Tools → Board Manager**, search for `esp32`, and click **Install**.
4. Go to **Sketch → Include Library → Manage Libraries**, then install:
   - `ArduinoJson` version 7.x
   - `Adafruit NeoPixel`
5. Wire the LED chain exactly as in the hardware section: GPIO 18 to first LED `DIN`, external 5 V to LEDs, and a shared ground between the external supply, LEDs, and ESP32.
6. Open `esp32_traffic_light/esp32_traffic_light.ino`.
7. Update your Wi-Fi credentials:
   ```cpp
   const char* WIFI_SSID = "YOUR_WIFI_NAME";
   const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
   ```
8. Connect your ESP32 via USB, select your board (**ESP32 Dev Module**) and COM port, and click **Upload**.
9. Open the **Serial Monitor** (baud rate `115200`). When connected, note the IP address printed:
   ```
   [WIFI] Connected!
   [WIFI] IP Address: 192.168.1.150
   ```

### Step 3: Connect Camera (DroidCam)
- **Via USB Cable (Fastest, zero lag)**:
  1. Enable USB Debugging on your phone.
  2. Open the DroidCam PC Client, select the USB icon, and click **Start**.
  3. DroidCam appears in Windows as camera index `1`.
- **Via Wi-Fi (IP Webcam)**:
  - If using the IP Webcam app, note the URL (e.g. `http://192.168.1.85:8080/video`).

### Step 4: Launch the Desktop Application
Double-click `run_app.bat` or run:
```powershell
python app.py
```
- The desktop dashboard launches instantly with a live video feed.
- In the right-hand panel, enter the **ESP32 IP** you obtained in Step 2.
- The connection indicator turns **Green (Connected)**.

### Step 5: Calibrate the Lane ROIs
- Click **Edit ROIs** in the dashboard.
- Select **North**, **East**, **South**, or **West** and drag a box directly over each road approach on the video stream.
- Click **Save ROIs** — coordinates persist automatically in `roi_config.json`.

---

## 🛠️ 9. Troubleshooting & FAQ

| Problem | Cause | Solution |
| :--- | :--- | :--- |
| **Black screen / Camera not opening** | Another application (or background Python process) is holding the camera lock. | Close other camera apps. The app includes a single-instance socket guard (`port 49199`), but you can also run `python diagnose_camera.py` to see which indices are active. |
| **ESP32 status shows "Offline"** | Laptop and ESP32 are on different subnets or firewall is blocking port 80. | Make sure the computer and ESP32 are connected to the exact same 2.4GHz Wi-Fi network. Ping the ESP32 IP from CMD (`ping <ESP32_IP>`). |
| **All LEDs stay off or flicker randomly** | The WS2812B chain lacks a shared ground, the data wire is on `DOUT`, or the external supply is inadequate. | Connect external-supply GND to ESP32 GND, connect GPIO 18 to the first LED's `DIN`, and use a stable 5 V supply. |
| **Only the first LED changes** | Chain direction or data-out/data-in wiring between pixels is wrong. | Follow each LED's `DOUT` → next LED's `DIN` direction and keep the pixel order North, East, South, West (or adjust the firmware constants). |
| **Objects detected erratically (1, then 3, then 0)** | Motion detection is sensitive to shadows, or single vehicles are fragmenting. | Increase **Min Car Size** to `800 px` and click **Rebuild Background** while the road is empty. |
| **DroidCam crashes OpenCV with DirectShow error** | DirectShow backend incompatibilities on 64-bit Windows. | The code in `app.py` uses standard `cv2.VideoCapture(1)` without forcing `CAP_DSHOW` and runs at native 640x480 resolution for maximum stability. |

---

## 📊 10. Summary Specification Sheet

| Specification | Detail |
| :--- | :--- |
| **Primary Language** | Python 3.10+ & C++ (Arduino) |
| **GUI Framework** | CustomTkinter (Modern High-DPI Dark Theme) |
| **Computer Vision Engine** | OpenCV 4.x background subtraction |
| **Microcontroller** | ESP32-WROOM-32 (240MHz Dual Core, 520KB SRAM) |
| **Networking** | Wi-Fi 802.11 b/g/n, HTTP REST / JSON |
| **Supported Video Inputs** | USB Webcams, DroidCam (USB/Wi-Fi), RTSP/MJPEG Streams |
| **Junction Topology** | 4-way intersection (4 WS2812B RGB pixels, 2-phase synchronized control) |
| **Physical LED Control** | One WS2812B data chain on ESP32 GPIO 18 with external 5 V power and shared ground |
| **Fail-Safe Mechanism** | 10-second watchdog fallback to fixed timing if link is lost |
