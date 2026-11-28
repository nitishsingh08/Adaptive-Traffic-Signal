"""
STEP 4 — ESP32 HTTP Sender Test
=================================
Run AFTER step3 works. This script simulates sending vehicle counts to the ESP32.

Before running:
  1. Flash the ESP32 with the Arduino sketch in 'esp32_traffic_light.ino'
  2. Note the IP address printed on the Serial Monitor (e.g. 192.168.1.200)
  3. Update ESP32_IP below
  4. Make sure your laptop and ESP32 are on the SAME Wi-Fi network

This script sends fake counts so you can test the ESP32 without the camera.
Use step5_full_system.py for the complete integrated system.
"""

import requests
import time
import json

# ─── UPDATE THIS ─────────────────────────────────────────────────────────────
ESP32_IP      = "192.168.1.200"   # IP printed on Serial Monitor after ESP32 boots
ESP32_PORT    = 80
ESP32_TIMEOUT = 2                 # seconds to wait for ESP32 response
SEND_INTERVAL = 1.0               # seconds between sends
# ─────────────────────────────────────────────────────────────────────────────

URL = f"http://{ESP32_IP}:{ESP32_PORT}/counts"

def send_counts(north, east, south, west):
    """Send vehicle counts to ESP32. Returns True on success."""
    payload = {
        "north": int(north),
        "east":  int(east),
        "south": int(south),
        "west":  int(west)
    }
    try:
        resp = requests.post(URL, json=payload, timeout=ESP32_TIMEOUT)
        if resp.status_code == 200:
            print(f"[OK]  Sent {payload}  →  ESP32 replied: {resp.text.strip()}")
            return True
        else:
            print(f"[WARN] ESP32 returned HTTP {resp.status_code}")
            return False
    except requests.exceptions.ConnectionError:
        print(f"[ERROR] Cannot reach ESP32 at {ESP32_IP}. Check Wi-Fi / IP.")
        return False
    except requests.exceptions.Timeout:
        print(f"[ERROR] ESP32 did not respond within {ESP32_TIMEOUT}s.")
        return False


def main():
    print(f"[INFO] Sending test counts to http://{ESP32_IP}:{ESP32_PORT}/counts")
    print("       Press Ctrl+C to stop.\n")

    # Test pattern: ramp up one road at a time
    test_sequences = [
        (3, 0, 0, 0),
        (3, 2, 0, 0),
        (1, 2, 4, 0),
        (1, 1, 4, 2),
        (0, 0, 0, 5),
        (2, 2, 2, 2),
    ]

    idx = 0
    try:
        while True:
            n, e, s, w = test_sequences[idx % len(test_sequences)]
            send_counts(n, e, s, w)
            idx += 1
            time.sleep(SEND_INTERVAL)
    except KeyboardInterrupt:
        print("\n[INFO] Test stopped.")


if __name__ == "__main__":
    main()
