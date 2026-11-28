# 🚦 Adaptive Traffic Signal Control System

An Intelligent Transportation System (ITS) utilizing OpenCV computer vision, a CustomTkinter Desktop Dashboard, and an ESP32 microcontroller with a four-pixel WS2812B RGB traffic light array to dynamically regulate traffic flow.

---

### 📖 Full Documentation
The complete, detailed technical documentation and project manual is available in **[PROJECT_DOCUMENTATION.md](file:///c:/Users/NITISH%20SINGH/OneDrive/Desktop/adpative%20signal/PROJECT_DOCUMENTATION.md)**.

It includes:
- **System Architecture** & Flow Diagrams
- **WS2812B Hardware Wiring & Pixel Mapping** (GPIO 18, external 5 V, shared ground)
- **Computer Vision Pipeline** (Motion Detection + Temporal Smoothing)
- **Two-Phase Adaptive Timing Algorithm** ($T_{green}$ calculation formulas)
- **HTTP REST API Specifications** (`/counts`, `/status`, and `/emergency` endpoints)
- **Directory & File Guide** (Detailed role of every `.py`, `.json`, and `.ino` file)
- **Step-by-Step Setup & How-To-Run Guide**
- **Troubleshooting & FAQ**

---

### ⚡ Quick Start

1. **Install requirements:**
   ```bash
   pip install -r requirements.txt
   ```
2. **Launch the desktop dashboard:**
   - Double-click `run_app.bat` or run:
   ```bash
   python app.py
   ```
3. **Flash ESP32:**
   - Install the `Adafruit NeoPixel` and `ArduinoJson` libraries in Arduino IDE.
   - Connect GPIO 18 to the first WS2812B's `DIN`; power the LEDs from external 5 V and connect that supply GND to ESP32 GND.
   - Open `esp32_traffic_light/esp32_traffic_light.ino` in Arduino IDE, set your Wi-Fi credentials, and upload.
4. **Enter ESP32 IP** into the desktop app's right-hand panel to connect.
