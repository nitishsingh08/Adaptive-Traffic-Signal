/*
  ESP32 adaptive traffic lights -- 4 WS2812B / NeoPixel LEDs

  Pixel order in the LED chain:
    pixel 0 = North, pixel 1 = East, pixel 2 = South, pixel 3 = West

  Connections:
    ESP32 GPIO 18 -> DIN of the FIRST WS2812B
    External +5 V   -> +5 V of the LED chain
    External GND    -> GND of the LED chain AND ESP32 GND

  Never connect the external 5 V supply to the ESP32 3.3 V pin.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Adafruit_NeoPixel.h>

// Change these before uploading.
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASS";

// WS2812B settings
constexpr uint8_t LED_PIN = 18;
constexpr uint8_t LED_COUNT = 4;
constexpr uint8_t NORTH_LED = 0;
constexpr uint8_t EAST_LED  = 1;
constexpr uint8_t SOUTH_LED = 2;
constexpr uint8_t WEST_LED  = 3;
constexpr uint8_t BRIGHTNESS = 70;

Adafruit_NeoPixel pixels(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
WebServer server(80);

const uint32_t RED    = pixels.Color(255, 0, 0);
const uint32_t YELLOW = pixels.Color(255, 130, 0);
const uint32_t GREEN  = pixels.Color(0, 255, 0);
const uint32_t OFF    = pixels.Color(0, 0, 0);

const unsigned long BASE_GREEN_TIME = 5000;
const unsigned long TIME_PER_CAR = 2000;
const unsigned long MIN_GREEN = 3000;
const unsigned long MAX_GREEN = 20000;
const unsigned long YELLOW_DURATION = 2000;
const unsigned long COUNTS_TIMEOUT = 10000;
const unsigned long EMERGENCY_TIMEOUT = 5000;

enum TrafficState { PHASE_A_GREEN, PHASE_A_YELLOW, PHASE_B_GREEN, PHASE_B_YELLOW };
TrafficState currentState = PHASE_A_GREEN;
unsigned long phaseStartTime = 0;
unsigned long currentPhaseDuration = BASE_GREEN_TIME;

int count_north = 0;
int count_east = 0;
int count_south = 0;
int count_west = 0;
unsigned long lastCountsUpdateMs = 0;

// Empty means no emergency. Valid values: north, east, south, west.
String emergencyLane = "";
unsigned long lastEmergencyMessageMs = 0;

const char* stateName(TrafficState state) {
  const char* names[] = {"PHASE_A_GREEN", "PHASE_A_YELLOW", "PHASE_B_GREEN", "PHASE_B_YELLOW"};
  return names[state];
}

uint8_t lanePixel(const String& lane) {
  if (lane == "north") return NORTH_LED;
  if (lane == "east") return EAST_LED;
  if (lane == "south") return SOUTH_LED;
  return WEST_LED;
}

void showRoads(uint32_t north, uint32_t east, uint32_t south, uint32_t west) {
  pixels.setPixelColor(NORTH_LED, north);
  pixels.setPixelColor(EAST_LED, east);
  pixels.setPixelColor(SOUTH_LED, south);
  pixels.setPixelColor(WEST_LED, west);
  pixels.show();
}

void applyLights(TrafficState state) {
  switch (state) {
    case PHASE_A_GREEN:  showRoads(GREEN, RED, GREEN, RED); break;
    case PHASE_A_YELLOW: showRoads(YELLOW, RED, YELLOW, RED); break;
    case PHASE_B_GREEN:  showRoads(RED, GREEN, RED, GREEN); break;
    case PHASE_B_YELLOW: showRoads(RED, YELLOW, RED, YELLOW); break;
  }
}

unsigned long calcGreenTime(int countA, int countB) {
  unsigned long duration = BASE_GREEN_TIME + (unsigned long)(countA + countB) * TIME_PER_CAR;
  if (duration < MIN_GREEN) duration = MIN_GREEN;
  if (duration > MAX_GREEN) duration = MAX_GREEN;
  return duration;
}

void tickStateMachine() {
  unsigned long now = millis();
  if (now - phaseStartTime < currentPhaseDuration) return;

  switch (currentState) {
    case PHASE_A_GREEN:
      currentState = PHASE_A_YELLOW;
      currentPhaseDuration = YELLOW_DURATION;
      break;
    case PHASE_A_YELLOW:
      currentState = PHASE_B_GREEN;
      currentPhaseDuration = calcGreenTime(count_east, count_west);
      break;
    case PHASE_B_GREEN:
      currentState = PHASE_B_YELLOW;
      currentPhaseDuration = YELLOW_DURATION;
      break;
    case PHASE_B_YELLOW:
      currentState = PHASE_A_GREEN;
      currentPhaseDuration = calcGreenTime(count_north, count_south);
      break;
  }
  phaseStartTime = now;
  applyLights(currentState);
  Serial.printf("[STATE] %s (%lums)\n", stateName(currentState), currentPhaseDuration);
}

// Returns true while emergency mode owns the LEDs.
bool applyEmergencyLights() {
  if (emergencyLane.length() == 0) return false;
  if (millis() - lastEmergencyMessageMs > EMERGENCY_TIMEOUT) {
    Serial.println("[EMERGENCY] timed out; returning to normal signals");
    emergencyLane = "";
    applyLights(currentState);
    return false;
  }

  bool on = ((millis() / 450) % 2) == 0;
  uint8_t selected = lanePixel(emergencyLane);
  // Flash green on the requested road and hold every other road red.
  for (uint8_t i = 0; i < LED_COUNT; ++i) {
    pixels.setPixelColor(i, on ? (i == selected ? GREEN : RED) : OFF);
  }
  pixels.show();
  return true;
}

void sendStatusJson() {
  JsonDocument doc;
  doc["state"] = stateName(currentState);
  doc["north"] = count_north;
  doc["east"] = count_east;
  doc["south"] = count_south;
  doc["west"] = count_west;
  doc["emergency"] = emergencyLane;
  doc["phase_ms_remaining"] = max(0L, (long)currentPhaseDuration - (long)(millis() - phaseStartTime));
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleCounts() {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "text/plain", "Bad JSON");
    return;
  }
  if (doc["north"].is<int>()) count_north = doc["north"].as<int>();
  if (doc["east"].is<int>()) count_east = doc["east"].as<int>();
  if (doc["south"].is<int>()) count_south = doc["south"].as<int>();
  if (doc["west"].is<int>()) count_west = doc["west"].as<int>();
  lastCountsUpdateMs = millis();
  sendStatusJson();
}

void handleEmergency() {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "text/plain", "Bad JSON");
    return;
  }
  String lane = doc["lane"] | "";
  lane.toLowerCase();
  if (lane.length() && lane != "north" && lane != "east" && lane != "south" && lane != "west") {
    server.send(400, "text/plain", "lane must be north, east, south, west, or blank");
    return;
  }
  emergencyLane = lane; // blank cancels emergency mode
  lastEmergencyMessageMs = millis();
  Serial.printf("[EMERGENCY] %s\n", emergencyLane.length() ? emergencyLane.c_str() : "cleared");
  sendStatusJson();
}

void handleRoot() {
  server.send(200, "text/html", "<h2>ESP32 WS2812B Traffic Light</h2><p>POST /counts, POST /emergency, GET /status</p>");
}

void setup() {
  Serial.begin(115200);
  pixels.begin();
  pixels.setBrightness(BRIGHTNESS);
  pixels.clear();
  pixels.show();

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WIFI] Connecting to %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.printf("\n[WIFI] Connected: http://%s\n", WiFi.localIP().toString().c_str());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/counts", HTTP_POST, handleCounts);
  server.on("/emergency", HTTP_POST, handleEmergency);
  server.on("/status", HTTP_GET, sendStatusJson);
  server.begin();

  phaseStartTime = millis();
  lastCountsUpdateMs = phaseStartTime;
  applyLights(currentState);
}

void loop() {
  server.handleClient();
  if (millis() - lastCountsUpdateMs > COUNTS_TIMEOUT) {
    count_north = count_east = count_south = count_west = 0;
  }
  if (!applyEmergencyLights()) tickStateMachine();
}
