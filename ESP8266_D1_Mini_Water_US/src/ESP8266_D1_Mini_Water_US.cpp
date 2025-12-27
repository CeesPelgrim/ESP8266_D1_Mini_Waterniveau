/*
    Ultrasonic sensor Pins JSN-SR04T:
        VCC: +5VDC
        Trig : Trigger (INPUT)  - GPIO12
        Echo: Echo (OUTPUT)     - GPIO15
        GND: GND


Application for starting pump when level < low_limit
stops pump when reaching level > high_level
- JB:ESP8266 NodeMCU 1.0(ESP12E)
A0          Analog 0  Potmeter
D0  GPIO16  Relais
D1  GPIO5   SCL
D2  GPIO4   SDA
D3  GPIO0   not used
D4  GPIO2   not used
D5  GPIO14  not used
D6  GPIO12  Echo US sensor
D7  GPIO13
D8  GPIO15  Trigger US sensor
TX  GPIO1   TX
RX  GPIO3   RX

- BC:ESP8266_D1_Mini

- OLED 128x64
- US sensor JSN-SR04T
- potmeter to simulate US distance
- relais to switch pump
- AsyncWebServer(status &restart)
- Watchdog
- ElegantOTA
 */

#include <Arduino.h>

#include <ESP8266WiFi.h>
#include <ESPAsyncWebServer.h>

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <ElegantOTA.h>
#include <ticker.h>
#include <ThingSpeak.h>
#include <WiFiClient.h>
#include <ArduinoJson.h>
#include <LittleFS.h>

// =============== PIN DEFINITIES ===============
const int POT_PIN = A0; // Potentiometer connected to A0
const int SCL_PIN = D1; // I2C SCL
const int SDA_PIN = D2; // I2C SDA
const int trigPin = D8; // distance sensor trigger connected to GPI12
const int echoPin = D6; // distance sensor echo connected to GPIO15
const int relais = D0;  // relais connected to output GPIO1

// =============== DISPLAY SETUP ===============
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// =============== TIMING CONSTANTS ===============
const unsigned long POT_INTERVAL = 500;
const unsigned long DISPLAY_INTERVAL = 1000;
const unsigned long DISTANCE_INTERVAL = 1000;

// =============== GLOBAL VARIABLES ===============
unsigned long currentMillis = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastPotRead = 0;
unsigned long lastUSRead = 0;

int potValue = 0;         // variable for potvalue 0 - 1023; simulate US sensor
int prevpotValue = 0;     // previous potvalue
boolean bpomp_ON = false; // pump status
int currentlevel = 0;     // distance between sensor and waterlevel
int previouslevel = 0;    // distance between sensor and waterlevel
int margin = 5;           // margin to compare is 5 cm
int max_level = 80;       // default maximum distance (cm)
int min_level = 20;       // default minimum distance (cm)
long duration;            // duration of echo
long cm;                  // distance in cm
long inches;              // distance in inches

// =============== WIFI SETUP ===============
// Default credentials (backup)
const char *defaultSSID = "PELLIE";
const char *defaultPassword = "Cp1953@$*(@$*(";
const char *hostname = "Local_WebServer";
// WiFi credentials storage
struct WiFiCredential
{
  String ssid;
  String password;
  int priority;
};
std::vector<WiFiCredential> wifiNetworks;
String currentSSID = "";
String configPortalSSID = "PELLIE";
String configPortalPassword = "config123";

AsyncWebServer server(80);
bool wifiConnected = false;
unsigned long lastWiFiCheck = 0;
const unsigned long WIFI_CHECK_INTERVAL = 30000;
String localIP = "";

// =============== WATCHDOG TIMER SETUP ===============
Ticker watchdogTicker;
volatile bool watchdogFlag = false;
volatile unsigned long lastMainLoopTime = 0;
volatile unsigned long systemUptime = 0;
volatile int watchdogResets = 0;
volatile int softwareResets = 0;

const unsigned long WDT_TIMEOUT = 8000;               // ms
const unsigned long WDT_CHECK_INTERVAL = 1000;        // ms
const unsigned long MAIN_LOOP_TIMEOUT = 5000;         // ms
const unsigned long CRITICAL_FUNCTION_TIMEOUT = 2000; // ms

// =============== PROTOTYPES ===============
void feedWatchdog();
void watchdogMonitor();
void safeDelay(unsigned long delayTime);
void setupWatchdog();
void setupWiFi();
void setupWebServer();
void setupDisplay();

void readPotentiometer();
void updateDisplay();
void printStatus();
void printWatchdogStatus();
void printWiFiStatus();

// SPIFFS & WiFi Management
void setupSPIFFS();
bool loadWiFiCredentials();
void saveWiFiCredentials();
void addWiFiNetwork(String ssid, String password, int priority = 0);
bool connectToStoredNetworks();
void startConfigPortal();

// ThingSpeak setup
WiFiClient client;
unsigned long lastThingSpeakUpdate = 0;
const unsigned long THINGSPEAK_INTERVAL = 60000;  // 1 minuten
const unsigned long THINGSPEAK_CHANNEL = 2471825; // Channel name
const char *THINGSPEAK_WRITE_API_KEY = "2BQXO12UC1Y30OOM";

// =============== WATCHDOG IMPLEMENTATIE ===============
void checkResetReason()
{
  // ESP.getResetReason() returns const char* on ESP8266
  String rr = ESP.getResetReason();
  if (rr)
  {
    String resetReason = String(rr);
    Serial.printf("Reset reason: %s\n", resetReason.c_str());
    if (resetReason.indexOf("Software/System restart") >= 0)
    {
      softwareResets++;
      Serial.println("*** SOFTWARE RESTART DETECTED ***");
    }
    else if (resetReason.indexOf("Hardware Watchdog") >= 0)
    {
      watchdogResets++;
      Serial.println("*** HARDWARE WATCHDOG RESET DETECTED ***");
    }
  }
  Serial.printf("Watchdog resets: %d, Software resets: %d\n", watchdogResets, softwareResets);
}

void IRAM_ATTR feedWatchdog()
{
  ESP.wdtFeed(); // feed software WDT
  lastMainLoopTime = millis();
}

void IRAM_ATTR watchdogMonitor()
{
  unsigned long currentTime = millis();
  systemUptime = currentTime;

  if (currentTime - lastMainLoopTime > MAIN_LOOP_TIMEOUT)
  {
    Serial.printf("\n*** MAIN LOOP HANG DETECTED! Last feed %lums ago ***\n", currentTime - lastMainLoopTime);
    delay(2000);
    ESP.restart();
  }

  watchdogFlag = true;
}

void safeDelay(unsigned long delayTime)
{
  unsigned long startTime = millis();
  while (millis() - startTime < delayTime)
  {
    if (millis() - startTime > CRITICAL_FUNCTION_TIMEOUT)
    {
      Serial.println("*** CRITICAL FUNCTION TIMEOUT in safeDelay() - feeding WDT and breaking out ***");
      ESP.wdtFeed();
      break;
    }
    ESP.wdtFeed();
    yield();
    delay(10);
  }
}

void setupWatchdog()
{
  checkResetReason();
  // Enable WDT (software) - some cores accept parameter, keep call defensive
  ESP.wdtEnable(WDT_TIMEOUT);
  watchdogTicker.attach_ms(WDT_CHECK_INTERVAL, watchdogMonitor);
  feedWatchdog();
  Serial.printf("Watchdog initialized. Timeout: %lums\n", WDT_TIMEOUT);
}

// =============== SPIFFS & WIFI CREDENTIALS ===============
void setupSPIFFS()
{
  if (!LittleFS.begin())
  {
    Serial.println("LittleFS mount failed, formatting...");
    if (LittleFS.format())
    {
      Serial.println("LittleFS formatted successfully");
      if (!LittleFS.begin())
      {
        Serial.println("LittleFS mount failed after format");
        return;
      }
    }
    else
    {
      Serial.println("LittleFS format failed");
      return;
    }
  }
  Serial.println("LittleFS mounted successfully");

  // Load WiFi credentials from SPIFFS
  if (!loadWiFiCredentials())
  {
    Serial.println("No stored WiFi credentials found, using defaults");
    // Add default network as backup
    addWiFiNetwork(defaultSSID, defaultPassword, 100);
    saveWiFiCredentials();
  }
}

bool loadWiFiCredentials()
{
  if (!LittleFS.exists("/wifi.json"))
  {
    Serial.println("WiFi config file not found");
    return false;
  }

  File file = LittleFS.open("/wifi.json", "r");
  if (!file)
  {
    Serial.println("Failed to open WiFi config file");
    return false;
  }

  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, file);
  file.close();

  if (error)
  {
    Serial.printf("Failed to parse WiFi config: %s\n", error.c_str());
    return false;
  }

  wifiNetworks.clear();
  JsonArray networks = doc["networks"];
  for (JsonObject network : networks)
  {
    WiFiCredential cred;
    cred.ssid = network["ssid"].as<String>();
    cred.password = network["password"].as<String>();
    cred.priority = network["priority"] | 0;
    wifiNetworks.push_back(cred);
    Serial.printf("Loaded WiFi: %s (priority: %d)\n", cred.ssid.c_str(), cred.priority);
  }

  Serial.printf("Loaded %d WiFi networks\n", wifiNetworks.size());
  return wifiNetworks.size() > 0;
}

void saveWiFiCredentials()
{
  JsonDocument doc;
  JsonArray networks = doc["networks"].to<JsonArray>();

  for (const auto &cred : wifiNetworks)
  {
    JsonObject network = networks.add<JsonObject>();
    network["ssid"] = cred.ssid;
    network["password"] = cred.password;
    network["priority"] = cred.priority;
  }

  File file = LittleFS.open("/wifi.json", "w");
  if (!file)
  {
    Serial.println("Failed to create WiFi config file");
    return;
  }

  if (serializeJson(doc, file) == 0)
  {
    Serial.println("Failed to write WiFi config");
  }
  else
  {
    Serial.println("WiFi credentials saved");
  }
  file.close();
}

void addWiFiNetwork(String ssid, String password, int priority)
{
  // Check if network already exists
  for (auto &network : wifiNetworks)
  {
    if (network.ssid == ssid)
    {
      network.password = password;
      network.priority = priority;
      Serial.printf("Updated WiFi network: %s\n", ssid.c_str());
      return;
    }
  }

  // Add new network
  WiFiCredential newCred;
  newCred.ssid = ssid;
  newCred.password = password;
  newCred.priority = priority;
  wifiNetworks.push_back(newCred);
  Serial.printf("Added WiFi network: %s (priority: %d)\n", ssid.c_str(), priority);

  // Sort by priority (higher priority first)
  std::sort(wifiNetworks.begin(), wifiNetworks.end(),
            [](const WiFiCredential &a, const WiFiCredential &b)
            {
              return a.priority > b.priority;
            });
}

bool connectToStoredNetworks()
{
  WiFi.mode(WIFI_STA);
  WiFi.hostname(hostname);

  for (const auto &network : wifiNetworks)
  {
    Serial.printf("Trying to connect to: %s\n", network.ssid.c_str());
    WiFi.begin(network.ssid.c_str(), network.password.c_str());

    unsigned long startAttempt = millis();
    const unsigned long WIFI_TIMEOUT = 10000; // 10 seconds per network

    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < WIFI_TIMEOUT)
    {
      Serial.print(".");
      safeDelay(500);
      feedWatchdog();
    }

    if (WiFi.status() == WL_CONNECTED)
    {
      currentSSID = network.ssid;
      localIP = WiFi.localIP().toString();
      Serial.println();
      Serial.printf("Connected to: %s, IP: %s\n", currentSSID.c_str(), localIP.c_str());
      return true;
    }
    else
    {
      Serial.printf("\nFailed to connect to: %s\n", network.ssid.c_str());
    }
  }

  Serial.println("Failed to connect to any stored network");
  return false;
}

void startConfigPortal()
{
  Serial.println("Starting WiFi Config Portal");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(configPortalSSID.c_str(), configPortalPassword.c_str());
  localIP = WiFi.softAPIP().toString();
  Serial.printf("Config Portal started. Connect to: %s, Password: %s\n",
                configPortalSSID.c_str(), configPortalPassword.c_str());
  Serial.printf("Portal IP: %s\n", localIP.c_str());
}

// =============== WIFI & WEBSERVER ===============
void setupWiFi()
{
  // Try to connect to stored networks first
  if (connectToStoredNetworks())
  {
    wifiConnected = true;
    // digitalWrite(WIFI_LED_PIN, LOW); // LED off means connected
    Serial.printf("WiFi connected. Hostname: %s, IP: %s\n", hostname, localIP.c_str());
  }
  else
  {
    wifiConnected = false;
    // digitalWrite(WIFI_LED_PIN, HIGH); // indicate failure
    Serial.println("Failed to connect to any stored WiFi network");

    // Start config portal for WiFi setup
    startConfigPortal();
  }
}

// Simple WiFi reconnect checker
void checkWiFiConnection()
{
  if (millis() - lastWiFiCheck > WIFI_CHECK_INTERVAL)
  {
    if (WiFi.status() != WL_CONNECTED && wifiConnected)
    {
      wifiConnected = false;
      // digitalWrite(WIFI_LED_PIN, HIGH);
      Serial.println("WiFi lost, trying reconnect...");
      WiFi.reconnect();
    }
    else if (WiFi.status() == WL_CONNECTED && !wifiConnected)
    {
      wifiConnected = true;
      localIP = WiFi.localIP().toString();
      // digitalWrite(WIFI_LED_PIN, LOW);
      Serial.printf("WiFi restored, IP: %s\n", localIP.c_str());
    }
    lastWiFiCheck = millis();
  }
}

volatile bool otaFinished = false;
unsigned long otaFinishMillis = 0;

void setupWebServer()
{
  // Setup webserver if WiFi is connected OR in AP mode
  if (WiFi.status() != WL_CONNECTED && WiFi.getMode() != WIFI_AP)
  {
    Serial.println("Skipping web server setup - no WiFi connection");
    return;
  }
  Serial.println("Starting web server setup...");

  // ================== ElegantOTA callbacks ==================
  ElegantOTA.onStart([]()
                     { Serial.println("OTA update started!"); });

  /*   ElegantOTA.onProgress([](unsigned int progress, unsigned int total)
                          { Serial.printf("OTA Progress: %u / %u bytes\n", progress, total); }); */

  ElegantOTA.onEnd([](bool success)
                   {
    if (success) {
        Serial.println("OTA finished successfully!");
        otaFinished = true;
        otaFinishMillis = millis();  // start timer
    } else {
        Serial.println("OTA failed!");
    } });

  // Start ElegantOTA server (moet ná callbacks)
  ElegantOTA.begin(&server);
  Serial.println("ElegantOTA initialized successfully!");
  Serial.printf("Access OTA update page via http://%s/update\n", localIP.c_str());

  // ================== Root pagina ==================
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
            {
        String html = "<!DOCTYPE html><html><head>";
        html += "<title>TTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTT</title>";
        html += "<meta charset='UTF-8'>";
        html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
        html += "<style>body{font-family:Arial,sans-serif;margin:20px;background:#f0f0f0;}";
        html += ".container{max-width:600px;background:white;padding:20px;border-radius:10px;box-shadow:0 2px 10px rgba(0,0,0,0.1);}";
        html += ".status{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin:20px 0;}";
        html += ".card{background:#f9f9f9;padding:15px;border-radius:5px;border-left:4px solid #007bff;}";
        html += "h1{color:#333;text-align:center;}h2{color:#666;margin-top:25px;}";
        html += ".btn{display:inline-block;padding:10px 20px;background:#007bff;color:white;text-decoration:none;border-radius:5px;margin:5px;}";
        html += ".btn:hover{background:#0056b3;}";
        html += ".slider-container{margin:20px 0;padding:15px;background:#f9f9f9;border-radius:5px;}";
        html += ".slider{width:100%;height:25px;border-radius:5px;background:#ddd;outline:none;-webkit-appearance:none;}";
        html += ".slider::-webkit-slider-thumb{appearance:none;width:25px;height:25px;border-radius:50%;background:#007bff;cursor:pointer;}";
        html += ".slider::-moz-range-thumb{width:25px;height:25px;border-radius:50%;background:#007bff;cursor:pointer;}";
        html += ".slider-value{font-weight:bold;color:#007bff;margin-left:10px;}</style>";
        html += "<meta http-equiv='refresh' content='5'></head><body>";

        html += "<div class='container'>";
        html += "<h1>🌳 ABCDEFGHIJKLMN</h1>";

        html += "<div class='status'>";
        // html += "<div class='card'><strong>Mode:</strong> " + String(potSelected ? "Potentiometer" : "CO2 Sensor") + "</div>";
        // html += "<div class='card'><strong>Power:</strong> " + String(powerPercent) + "%</div>";
        // html += "<div class='card'><strong>CO2:</strong> " + String(co2Value) + " ppm</div>";
        // html += "<div class='card'><strong>Temperature:</strong> " + String(temperature, 1) + " °C</div>";
        html += "<div class='card'><strong>Pot Value:</strong> " + String(potValue) + "</div>";
        // html += "<div class='card'><strong>Delay:</strong> " + String(dimDelayUs) + " μs</div>";
        // html += "<div class='card'><strong>Max Power:</strong> " + String(POWER_MAX_LIMIT) + "%</div>";
        html += "</div>";

        html += "<h2>⚙️ Instellingen</h2>";
        //html += "<div class='slider-container'>";
        //html += "<label for='powerMaxSlider'>Maximaal Vermogen: <span id='powerValue' class='slider-value'>" + String(POWER_MAX_LIMIT) + "%</span></label><br>";
        //html += "<input type='range' id='powerMaxSlider' class='slider' min='" + String(POWER_MIN_LIMIT) + "' max='100' value='" + String(POWER_MAX_LIMIT) + "' onchange='updatePowerMax(this.value)'>";
        //html += "</div>";
        html += "<h2>🔧 Management</h2>";
        html += "<p><strong>OTA Update:</strong> <a href='/update'>Klik hier om firmware/filesystem te uploaden</a></p>";
        html += "<a href='/restart' class='btn'>🔄 Restart Device</a>";
        /* html += "<script>";
        html += "function updatePowerMax(value) {";
        html += "  document.getElementById('powerValue').innerHTML = value + '%';";
        html += "  fetch('/setPowerMax?value=' + value);";
        html += "}";
        html += "</script>"; */
        html += "</div></body></html>";

        request->send(200, "text/html", html); });

  // ================== Power Max endpoint ==================
  /*  server.on("/setPowerMax", HTTP_GET, [](AsyncWebServerRequest *request)
             {
       if (request->hasParam("value")) {
           int newValue = request->getParam("value")->value().toInt();
           if (newValue >= POWER_MIN_LIMIT && newValue <= 100) {
               POWER_MAX_LIMIT = newValue;
               Serial.printf("Power Max Limit updated to: %d%%\n", POWER_MAX_LIMIT);
               request->send(200, "text/plain", "OK");
           } else {
               request->send(400, "text/plain", "Invalid value");
           }
       } else {
           request->send(400, "text/plain", "Missing value parameter");
       } }); */

  // ================== WiFi Management endpoints ==================
  server.on("/addWiFi", HTTP_GET, [](AsyncWebServerRequest *request)
            {
        if (request->hasParam("ssid") && request->hasParam("password")) {
            String ssid = request->getParam("ssid")->value();
            String password = request->getParam("password")->value();
            int priority = request->hasParam("priority") ? request->getParam("priority")->value().toInt() : 0;

            addWiFiNetwork(ssid, password, priority);
            saveWiFiCredentials();
            request->send(200, "text/plain", "WiFi network added successfully");
        } else {
            request->send(400, "text/plain", "Missing ssid or password parameter");
        } });

  // ================== Restart endpoint ==================
  server.on("/restart", HTTP_GET, [](AsyncWebServerRequest *request)
            {
        request->send(200, "text/plain", "Restarting ESP8266...");
        safeDelay(1000);
        ESP.restart(); });

  // ================== 404 handler ==================
  server.onNotFound([](AsyncWebServerRequest *request)
                    { request->send(404, "text/plain", "Not found"); });

  // Start de server
  server.begin();
  Serial.println("Web server started successfully!");
  Serial.printf("Access via: http://%s/ or http://%s/\n", localIP.c_str(), hostname);
}

void setup_Serial_with_Sketch()
{ //********************************SETUP Serial with source filename **********************
  Serial.begin(115200);
  Serial.println();
  Serial.println();
  Serial.println("************************************************************************");
  Serial.print("* ");
  Serial.print(__FILE__);
  Serial.print("\t");
  Serial.print(__DATE__);
  Serial.print("\t");
  Serial.print(__TIME__);
  Serial.println();
  Serial.println(ARDUINO_BOARD);
  Serial.print(F("CPU Frequency = "));
  Serial.print(F_CPU / 1000000);
  Serial.println(F(" MHz"));
  Serial.println("************************************************************************");
  Serial.println("");
}

void setupPins()
{
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(POT_PIN, INPUT);
  pinMode(relais, OUTPUT);
}

void setupDisplay()
{
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS))
  {
    Serial.println("OLED init failed");
    return;
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Initializing...");
  display.display();
}

// =============== SENSORS & CONTROL ===============
void readPotentiometer()
{
  if (currentMillis - lastPotRead >= POT_INTERVAL)
  {
    potValue = analogRead(POT_PIN);
    lastPotRead = currentMillis;
  }
}

void readUSDistance()
{
  if (currentMillis - lastUSRead >= DISTANCE_INTERVAL)
    // The sensor is triggered by a HIGH pulse of 10 or more microseconds.
    // Give a short LOW pulse beforehand to ensure a clean HIGH pulse:
    digitalWrite(trigPin, LOW);
  delayMicroseconds(5);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(20);
  digitalWrite(trigPin, LOW);

  // Read the signal from the sensor: a HIGH pulse whose
  // duration is the time (in microseconds) from the sending
  // of the ping to the reception of its echo off of an object.
  duration = pulseIn(echoPin, HIGH);
  // Convert the time into a distance
  cm = (duration / 2) / 29.1; // Divide by 29.1 or multiply by 0.0343
                              /*   Serial.print("Afstand  ");
                                Serial.print(cm);
                                Serial.print(" cm");
                                Serial.println(); */
  lastUSRead = currentMillis;
}

// =============== DISPLAY & STATUS ===============
void updateDisplay()
{
  if (currentMillis - lastDisplayUpdate >= DISPLAY_INTERVAL)
  {
    display.clearDisplay();
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Waternivo");
    display.setCursor(0, 17);
    display.print("Dist:");
    display.print(cm);
    display.println("cm");
    display.setTextSize(1);
    display.setCursor(0, 32);
    display.println("Waternivo");
    display.setCursor(0, 40);
    display.println("Waternivo");

    display.setCursor(0, 56);
    if (wifiConnected)
    {
      display.printf("IP:%s", localIP.c_str());
    }
    else
    {
      display.printf("No WiFi");
    }
    display.display();
    lastDisplayUpdate = currentMillis;
  }
}

void printStatus()
{
  Serial.print("Afstand  ");
  Serial.print(cm);
  Serial.print(" cm");
  Serial.println();
}

void printWatchdogStatus()
{
  Serial.printf("Uptime:%lums | WDT Resets:%d | SW Resets:%d | Last Feed:%lums ago\n",
                systemUptime, watchdogResets, softwareResets,
                currentMillis - lastMainLoopTime);
}

void printWiFiStatus()
{
  if (wifiConnected)
  {
    Serial.printf("WiFi: Connected | IP:%s | RSSI:%ddBm | Heap:%d bytes\n",
                  localIP.c_str(), WiFi.RSSI(), ESP.getFreeHeap());
  }
  else
  {
    Serial.printf("WiFi: Disconnected | Status:%d | Heap:%d bytes\n",
                  WiFi.status(), ESP.getFreeHeap());
  }
}

void updateThingSpeak()
{
  if (!wifiConnected)
    return; // alleen bij actieve WiFi

  if (millis() - lastThingSpeakUpdate >= THINGSPEAK_INTERVAL)
  {
    lastThingSpeakUpdate = millis();

    ThingSpeak.begin(client); // initialiseer ThingSpeak met WiFiClient
    ThingSpeak.setField(1, Datum_Tijd);
    ThingSpeak.setField(2, minDistance);
    ThingSpeak.setField(3, maxDistance);
    ThingSpeak.setField(4, currentDistance);
    ThingSpeak.setField(5, (long)(systemUptime / 60000)); // minuten
    ThingSpeak.setField(6, bpomp_ON);

    int response = ThingSpeak.writeFields(THINGSPEAK_CHANNEL, THINGSPEAK_WRITE_API_KEY);

    if (response == 200)
    {
      Serial.println("ThingSpeak update successful");
    }
    else
    {
      Serial.printf("ThingSpeak update failed. HTTP response: %d\n", response);
    }
  }
}

// =============== SETUP & LOOP ===============
void setup()
{
  setup_Serial_with_Sketch();
  Serial.println("Step2");
  setupWatchdog();
  Serial.println("Step3");
  setupPins();
  Serial.println("Step4");
  setupDisplay();
  Serial.println("Step5");

  // SPIFFS for configuration storage
  setupSPIFFS();
  Serial.println("Step6");

  // WiFi & webserver
  setupWiFi();
  Serial.println("Step7");
  setupWebServer();
  Serial.println("Step8");

  Serial.println("Setup complete. Entering loop.");
  feedWatchdog();
  delay(2000);
}

void loop()
{
  currentMillis = millis();
  // Watchdog management
  if (watchdogFlag)
  {
    feedWatchdog();
    watchdogFlag = false;
  }

  // WiFi monitoring
  checkWiFiConnection();

  // Lees sensoren
  readPotentiometer();

  readUSDistance();

  // Update display
  updateDisplay();

  // ThingSpeak logging
  updateThingSpeak();

  // Debug output elke 2 seconden
  static unsigned long lastPrint = 0;
  if (currentMillis - lastPrint >= 2000)
  {
    printStatus();
    printWatchdogStatus();
    printWiFiStatus();
    lastPrint = currentMillis;
  }

  // Veilige delay met watchdog feeding
  safeDelay(10);
}
