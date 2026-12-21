/*
  AeroSentinel - Integrated ESP8266 Cloud Gateway
  Arduino Uno UART -> ESP8266 -> EMQX Cloud (TLS) -> Render -> MongoDB Atlas

  Features:
  - Wi-Fi credentials stored in EEPROM
  - Physical PAIR button starts/stops captive portal
  - Open captive portal provisions a mobile-hotspot/Wi-Fi network
  - Fixed single-device MQTT client ID and topic
  - TLS certificate validation using DigiCert Global Root G2
  - UART JSON reception, OLED monitoring, reconnect handling

  IMPORTANT:
  1. Replace YOUR_ROTATED_EMQX_PASSWORD with your existing EMQX password (unless you changed it).
  3. Backend must subscribe to: aerosentinal/test
*/

#include <ESP8266WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <SoftwareSerial.h>
#include <ArduinoJson.h>
#include <time.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================
// 1. EMQX CLOUD SETTINGS - SINGLE ESP DEVICE
// =====================================================

#if __has_include("secrets.h")
    #include "secrets.h"
#else
    #include "secrets.example.h"
#endif

// =====================================================
// 2. WI-FI PAIRING SETTINGS
// =====================================================

#define PAIR_BUTTON D5  // Momentary button between D5 and GND

const char* pairingAPName = "AeroSentinel-Setup";
// Change this to a private password of at least 8 characters.

ESP8266WebServer pairingServer(80);
DNSServer dnsServer;

const byte DNS_PORT = 53;
bool pairingMode = false;
bool pairConnectPending = false;
bool pairConnectionReported = false;

unsigned long lastPairRetryMillis = 0;
const unsigned long pairRetryInterval = 10000UL;

// Wi-Fi credentials are stored in EEPROM, not hardcoded in this sketch.
const uint32_t WIFI_CONFIG_MAGIC = 0xA35E71C9;
const size_t EEPROM_SIZE = 128;

struct WiFiCredentials {
  uint32_t magic;
  char ssid[33];
  char password[65];
};

WiFiCredentials savedCredentials = {};
String pendingSSID;
String pendingPassword;

// Button debounce
bool buttonLastReading = HIGH;
bool buttonStableState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50UL;

// =====================================================
// 3. TLS ROOT CERTIFICATE - DIGICERT GLOBAL ROOT G2
// Replaced with the emqx-ca.crt certificate supplied by the user.
// =====================================================

static const char rootCACertificate[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)EOF";

BearSSL::X509List caCert(rootCACertificate);

// =====================================================
// 4. UART CONFIGURATION
// Arduino TX -> suitable level shifting -> ESP8266 D7 (RX)
// ESP8266 D6 (TX) is SoftwareSerial TX.
// =====================================================

SoftwareSerial ardSerial;

char rxBuffer[384];
char lastValidPacket[384];

uint16_t rxIndex = 0;
bool packetOverflow = false;
bool newTelemetryReady = false;

// =====================================================
// 5. OLED CONFIGURATION
// =====================================================

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(
  SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

bool oledAvailable = false;

unsigned long previousScreenMillis = 0;
unsigned long previousDisplayMillis = 0;

const unsigned long screenInterval = 3000UL;
const unsigned long displayInterval = 500UL;

int currentScreen = 0;

// =====================================================
// 6. NETWORK CLIENTS
// =====================================================

BearSSL::WiFiClientSecure secureClient;
PubSubClient mqttClient(secureClient);

unsigned long lastWifiAttempt = 0;
unsigned long lastMqttAttempt = 0;

const unsigned long wifiRetryInterval = 10000UL;
const unsigned long mqttRetryInterval = 5000UL;

bool wifiWasConnected = false;

// =====================================================
// 7. NTP / CLOCK STATUS
// =====================================================

bool ntpStarted = false;
bool clockReady = false;

unsigned long ntpStartMillis = 0;
unsigned long lastClockCheck = 0;

const unsigned long ntpWaitLimit = 20000UL;

// =====================================================
// 8. UART MONITORING
// =====================================================

unsigned long lastSequence = 0;
bool hasSequence = false;

unsigned long lastPacketTime = 0;
bool linkOnline = false;

unsigned long validPackets = 0;
unsigned long invalidPackets = 0;
unsigned long sequenceErrors = 0;

// =====================================================
// 9. LIVE SENSOR VALUES
// =====================================================

bool systemReady = false;

int hazardState = 0;
int healthState = 0;
int actuatorState = 0;

float temperature = 0.0f;
float humidity = 0.0f;
float pressure = 0.0f;
float envComp = 0.0f;

int mq135Raw = 0;
int mq135PPM = 0;

int mq2Raw = 0;
int mq2PPM = 0;

// =====================================================
// 10. EEPROM WI-FI CREDENTIAL STORAGE
// =====================================================

bool loadWiFiCredentials() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, savedCredentials);

  if (savedCredentials.magic != WIFI_CONFIG_MAGIC || savedCredentials.ssid[0] == '\0') {
    memset(&savedCredentials, 0, sizeof(savedCredentials));
    return false;
  }

  savedCredentials.ssid[sizeof(savedCredentials.ssid) - 1] = '\0';
  savedCredentials.password[sizeof(savedCredentials.password) - 1] = '\0';

  return true;
}

bool saveWiFiCredentials(const String& ssid, const String& password) {
  if (ssid.length() == 0 || ssid.length() > 32 || password.length() > 64) {
    return false;
  }

  WiFiCredentials newCredentials = {};
  newCredentials.magic = WIFI_CONFIG_MAGIC;

  ssid.toCharArray(newCredentials.ssid, sizeof(newCredentials.ssid));
  password.toCharArray(
    newCredentials.password,
    sizeof(newCredentials.password));

  EEPROM.put(0, newCredentials);

  if (!EEPROM.commit()) {
    Serial.println("[WIFI] EEPROM save failed.");
    return false;
  }

  savedCredentials = newCredentials;
  return true;
}

void clearWiFiCredentials() {
  WiFiCredentials emptyCredentials = {};
  EEPROM.put(0, emptyCredentials);
  EEPROM.commit();

  memset(&savedCredentials, 0, sizeof(savedCredentials));

  Serial.println("[WIFI] Saved Wi-Fi credentials erased.");
}

// =====================================================
// 11. WI-FI INITIALIZATION
// =====================================================

void setupWiFi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);

  if (loadWiFiCredentials()) {
    Serial.print("[WIFI] Connecting to saved network: ");
    Serial.println(savedCredentials.ssid);

    WiFi.begin(savedCredentials.ssid, savedCredentials.password);
  } else {
    Serial.println("[WIFI] No saved Wi-Fi credentials.");
    Serial.println("[WIFI] Press PAIR to configure Wi-Fi.");
  }

  lastWifiAttempt = millis();
}

// =====================================================
// 12. CAPTIVE PORTAL PAGE
// =====================================================

void handlePairingRoot() {
  String page;
  page.reserve(1800);

  page += F("<!doctype html><html><head>");
  page += F("<meta name='viewport' content='width=device-width,initial-scale=1'>");
  page += F("<title>AeroSentinel Setup</title>");
  page += F("<style>body{font-family:Arial;margin:30px auto;padding:0 18px;max-width:430px;background:#f4f6f8;color:#18212b}main{background:white;padding:24px;border-radius:14px;box-shadow:0 2px 12px #0001}input,button{box-sizing:border-box;width:100%;padding:13px;margin:9px 0;border:1px solid #ccd3da;border-radius:8px;font-size:16px}button{background:#1769aa;color:white;border:0;font-weight:bold}small{color:#536170}</style>");
  page += F("</head><body><main>");
  page += F("<h2>AeroSentinel Wi-Fi Setup</h2>");
  page += F("<p>Enter the Wi-Fi or mobile-hotspot details for this device.</p>");

  if (pairConnectPending && WiFi.status() == WL_CONNECTED) {
    page += F("<p><b>Wi-Fi connected successfully.</b> Press the physical PAIR button again to close setup.</p>");
  } else if (pairConnectPending) {
    page += F("<p><b>Connection in progress.</b> The device will retry in the background.</p>");
  }

  page += F("<form action='/save' method='POST'>");
  page += F("<label>Wi-Fi name (SSID)</label>");
  page += F("<input name='ssid' maxlength='32' required autocomplete='off' placeholder='Mobile hotspot name'>");
  page += F("<label>Wi-Fi password</label>");
  page += F("<input name='password' type='password' maxlength='64' autocomplete='new-password' placeholder='Mobile hotspot password'>");
  page += F("<button type='submit'>Save and connect</button></form>");
  page += F("<small>After Wi-Fi connects, press the physical PAIR button again to exit setup.</small>");
  page += F("</main></body></html>");

  pairingServer.send(200, "text/html", page);
}

// =====================================================
// 13. SAVE WI-FI DETAILS AND START CONNECTION
// =====================================================

void handlePairingSave() {
  if (!pairingServer.hasArg("ssid")) {
    pairingServer.send(400, "text/plain", "Missing Wi-Fi name.");
    return;
  }

  String requestedSSID = pairingServer.arg("ssid");
  String requestedPassword = pairingServer.arg("password");

  if (requestedSSID.length() == 0 || requestedSSID.length() > 32 || requestedPassword.length() > 64) {
    pairingServer.send(400, "text/plain", "Invalid SSID or password length.");
    return;
  }

  if (!saveWiFiCredentials(requestedSSID, requestedPassword)) {
    pairingServer.send(
      500, "text/plain",
      "Could not save Wi-Fi settings. Please try again.");
    return;
  }

  pendingSSID = requestedSSID;
  pendingPassword = requestedPassword;

  pairConnectPending = true;
  pairConnectionReported = false;
  lastPairRetryMillis = millis();

  Serial.print("[PAIR] Connecting to: ");
  Serial.println(pendingSSID);

  WiFi.disconnect(false);
  WiFi.begin(pendingSSID.c_str(), pendingPassword.c_str());

  pairingServer.send(
    200,
    "text/html",
    "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'></head>"
    "<body style='font-family:Arial;padding:24px'><h2>AeroSentinel is connecting</h2>"
    "<p>The device is attempting to join your Wi-Fi/mobile hotspot.</p>"
    "<p>Keep the setup page available. When connected, press the physical PAIR button again.</p>"
    "<a href='/'>Back to setup</a></body></html>");
}

void handlePairingNotFound() {
  pairingServer.sendHeader(
    "Location",
    String("http://") + WiFi.softAPIP().toString() + "/",
    true);
  pairingServer.send(302, "text/plain", "");
}

// =====================================================
// 14. START PAIRING MODE
// =====================================================

void startPairingMode() {
  if (pairingMode) return;

  Serial.println();
  Serial.println("[PAIR] Starting Wi-Fi setup.");

  // Forget the previous network when the user explicitly starts pairing.
  WiFi.disconnect(true);
  clearWiFiCredentials();

  pendingSSID = "";
  pendingPassword = "";

  pairConnectPending = false;
  pairConnectionReported = false;

  pairingMode = true;

  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);

  bool apStarted = WiFi.softAP(pairingAPName);  // Open setup network; no password

  if (!apStarted) {
    Serial.println("[PAIR] ERROR: Could not start setup access point.");

    pairingMode = false;
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    return;
  }

  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  pairingServer.on("/", HTTP_GET, handlePairingRoot);
  pairingServer.on("/save", HTTP_POST, handlePairingSave);
  pairingServer.onNotFound(handlePairingNotFound);

  pairingServer.begin();

  Serial.println("[PAIR] Setup portal active.");
  Serial.print("[PAIR] Connect to Wi-Fi: ");
  Serial.println(pairingAPName);
  Serial.println("[PAIR] Wi-Fi security: OPEN (no password)");
  Serial.print("[PAIR] Open: http://");
  Serial.println(WiFi.softAPIP());
}

// =====================================================
// 15. STOP PAIRING MODE
// =====================================================

void stopPairingPortal() {
  dnsServer.stop();
  pairingServer.stop();
  WiFi.softAPdisconnect(true);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  pairingMode = false;
  pairConnectPending = false;

  pendingSSID = "";
  pendingPassword = "";

  lastWifiAttempt = millis();

  Serial.println("[PAIR] Portal closed. Normal Wi-Fi mode resumed.");
}

// =====================================================
// 16. PAIR BUTTON DEBOUNCE
// =====================================================

void checkPairButton() {
  bool reading = digitalRead(PAIR_BUTTON);

  if (reading != buttonLastReading) {
    lastDebounceTime = millis();
  }

  if (millis() - lastDebounceTime > debounceDelay) {
    if (reading != buttonStableState) {
      buttonStableState = reading;

      if (buttonStableState == LOW) {
        if (!pairingMode) {
          startPairingMode();
        } else {
          Serial.println("[PAIR] Closing setup portal.");
          stopPairingPortal();
        }
      }
    }
  }

  buttonLastReading = reading;
}

// =====================================================
// 17. PAIRING PORTAL MANAGEMENT
// =====================================================

void managePairing() {
  if (!pairingMode) return;

  dnsServer.processNextRequest();
  pairingServer.handleClient();

  if (!pairConnectPending) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (!pairConnectionReported) {
      pairConnectionReported = true;

      Serial.println("[PAIR] Wi-Fi connected successfully.");
      Serial.print("[PAIR] IP: ");
      Serial.println(WiFi.localIP());
      Serial.println("[PAIR] Press PAIR again to close setup.");
    }

    return;
  }

  pairConnectionReported = false;

  if (millis() - lastPairRetryMillis >= pairRetryInterval) {
    lastPairRetryMillis = millis();

    Serial.println("[PAIR] Still offline; retrying Wi-Fi...");
    WiFi.disconnect(false);
    WiFi.begin(pendingSSID.c_str(), pendingPassword.c_str());
  }
}

// =====================================================
// 18. SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(100);

  Serial.println();
  Serial.println("================================");
  Serial.println(" AeroSentinel ESP8266 Gateway");
  Serial.println(" Wi-Fi Pairing + EMQX TLS");
  Serial.println(" Single-device MQTT topic");
  Serial.println("================================");

  pinMode(PAIR_BUTTON, INPUT_PULLUP);

  // Arduino Uno UART data arrives on ESP8266 D7.
  ardSerial.begin(
    9600,
    SWSERIAL_8N1,
    D7,
    D6,
    false,
    512);

  // OLED: SDA = D2, SCL = D1.
  Wire.begin(D2, D1);
  Wire.setClock(400000);

  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledAvailable = true;

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);

    display.setCursor(20, 20);
    display.println("AeroSentinel");

    display.setCursor(20, 35);
    display.println("Initializing...");

    display.display();
  } else {
    Serial.println("[OLED] Not detected.");
  }

  // Validate the broker certificate. Do not use setInsecure().
  secureClient.setTrustAnchors(&caCert);
  secureClient.setBufferSizes(512, 512);

  mqttClient.setServer(mqttServer, mqttPort);
  mqttClient.setBufferSize(512);
  mqttClient.setKeepAlive(30);
  mqttClient.setSocketTimeout(3);

  setupWiFi();

  Serial.println("[SYS] UART initialized at 9600 baud.");
  Serial.println("[SYS] MQTT client ID: AeroSentinel_ESP8266_01");
  Serial.println("[SYS] MQTT topic: aerosentinal/test");
  Serial.println("[SYS] Press PAIR to configure/change Wi-Fi.");
}

// =====================================================
// 19. MAIN LOOP
// =====================================================

void loop() {
  // Continue local monitoring even while Wi-Fi pairing is active.
  receiveUART();
  monitorUART();

  checkPairButton();
  managePairing();

  manageWiFi();
  manageClock();
  manageMQTT();

  manageOLED();

  yield();
}

// =====================================================
// 20. UART RECEIVE
// =====================================================

void receiveUART() {
  while (ardSerial.available() > 0) {
    char incoming = (char)ardSerial.read();

    if (incoming == '\n') {
      if (!packetOverflow && rxIndex > 0) {
        rxBuffer[rxIndex] = '\0';
        processTelemetry(rxBuffer);
      } else if (packetOverflow) {
        invalidPackets++;
        Serial.println("[UART] Packet overflow.");
      }

      rxIndex = 0;
      packetOverflow = false;
    } else if (incoming != '\r') {
      if (!packetOverflow) {
        if (rxIndex < sizeof(rxBuffer) - 1) {
          rxBuffer[rxIndex++] = incoming;
        } else {
          packetOverflow = true;
        }
      }
    }

    yield();
  }
}

// =====================================================
// 21. PROCESS JSON TELEMETRY
// Expected keys:
// seq, sys, haz, hlt, act, tmp, hum, prs, cmp,
// m1r, m1p, m2r, m2p
// =====================================================

void processTelemetry(const char* packet) {
  JsonDocument doc;

  DeserializationError error = deserializeJson(doc, packet);

  if (error) {
    invalidPackets++;
    Serial.print("[UART] Invalid JSON: ");
    Serial.println(error.c_str());
    return;
  }

  if (!doc.containsKey("seq")) {
    invalidPackets++;
    Serial.println("[UART] Missing seq field.");
    return;
  }

  unsigned long sequence = doc["seq"].as<unsigned long>();
  lastPacketTime = millis();

  if (hasSequence && sequence == lastSequence) {
    return;
  }

  if (hasSequence && sequence != lastSequence + 1UL) {
    sequenceErrors++;
    Serial.println("[UART] Sequence gap detected.");
  }

  lastSequence = sequence;
  hasSequence = true;
  validPackets++;

  // Store the latest complete validated JSON packet.
  strlcpy(lastValidPacket, packet, sizeof(lastValidPacket));
  newTelemetryReady = true;

  if (!linkOnline) {
    linkOnline = true;
    Serial.println("[UART] Arduino link ONLINE.");
  }

  systemReady = doc["sys"].as<bool>();
  hazardState = doc["haz"] | 0;
  healthState = doc["hlt"] | 0;
  actuatorState = doc["act"] | 0;


  temperature = doc["tmp"] | 0.0f;
  humidity = doc["hum"] | 0.0f;
  pressure = doc["prs"] | 0.0f;
  envComp = doc["cmp"] | 0.0f;

  mq135Raw = doc["m1r"] | 0;
  mq135PPM = doc["m1p"] | 0;
  mq2Raw = doc["m2r"] | 0;
  mq2PPM = doc["m2p"] | 0;

  Serial.print("[UART #");
  Serial.print(sequence);
  Serial.print("] TMP=");
  Serial.print(temperature, 1);
  Serial.print(" HUM=");
  Serial.print(humidity, 1);
  Serial.print(" MQ2=");
  Serial.print(mq2PPM);
  Serial.print(" MQ135=");
  Serial.println(mq135PPM);
}

// =====================================================
// 22. UART LINK WATCHDOG
// =====================================================

void monitorUART() {
  if (linkOnline && millis() - lastPacketTime > 3500UL) {
    linkOnline = false;
    Serial.println("[UART] Arduino link OFFLINE.");
  }
}

// =====================================================
// 23. WI-FI MANAGEMENT
// =====================================================

void manageWiFi() {
  if (pairingMode) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiWasConnected) {
      wifiWasConnected = true;

      Serial.println("[WIFI] Connected.");
      Serial.print("[WIFI] IP: ");
      Serial.println(WiFi.localIP());
      Serial.print("[WIFI] RSSI: ");
      Serial.println(WiFi.RSSI());

      ntpStarted = false;
      clockReady = false;
    }

    return;
  }

  if (wifiWasConnected) {
    wifiWasConnected = false;
    ntpStarted = false;
    clockReady = false;

    mqttClient.disconnect();

    Serial.println("[WIFI] Connection lost.");
  }

  if (millis() - lastWifiAttempt >= wifiRetryInterval) {
    lastWifiAttempt = millis();

    if (savedCredentials.magic == WIFI_CONFIG_MAGIC && savedCredentials.ssid[0] != '\0') {
      Serial.println("[WIFI] Retrying saved network...");

      WiFi.begin(
        savedCredentials.ssid,
        savedCredentials.password);
    }
  }
}

// =====================================================
// 24. NTP TIME SYNCHRONIZATION
// =====================================================

void manageClock() {
  if (WiFi.status() != WL_CONNECTED || clockReady || pairingMode) {
    return;
  }

  if (!ntpStarted) {
    configTime(
      0,
      0,
      "pool.ntp.org",
      "time.google.com",
      "time.cloudflare.com");

    ntpStarted = true;
    ntpStartMillis = millis();
    lastClockCheck = 0;

    Serial.println("[TIME] NTP synchronization started.");
  }

  if (millis() - lastClockCheck < 1000UL) {
    return;
  }

  lastClockCheck = millis();

  time_t now = time(nullptr);

  if (now > 1700000000) {
    clockReady = true;

    Serial.print("[TIME] Synchronized: ");
    Serial.print(ctime(&now));

    Serial.println("[TIME] TLS certificate validation ready.");
    return;
  }

  if (millis() - ntpStartMillis > ntpWaitLimit) {
    Serial.println("[TIME] Waiting for NTP; MQTT TLS remains paused.");
    ntpStartMillis = millis();
  }
}

// =====================================================
// 25. MQTT CONNECTION
// =====================================================

void reconnectMQTT() {
  if (!clockReady) {
    Serial.println("[MQTT] Waiting for valid NTP time.");
    return;
  }

  Serial.println("[MQTT] Connecting to EMQX Cloud...");

  time_t now = time(nullptr);

  Serial.print("[TIME] ");
  Serial.print(ctime(&now));

  Serial.print("[MQTT] Host: ");
  Serial.println(mqttServer);

  Serial.print("[MQTT] Port: ");
  Serial.println(mqttPort);

  Serial.print("[MQTT] Client ID: ");
  Serial.println(mqttClientId);

  bool connected = mqttClient.connect(
    mqttClientId,
    mqttUsername,
    mqttPassword);

  if (connected) {
    Serial.println("[MQTT] Connected to EMQX Cloud.");
    Serial.print("[MQTT] Publishing topic: ");
    Serial.println(mqttTopic);
  } else {
    Serial.print("[MQTT] Connection failed, rc=");
    Serial.println(mqttClient.state());

    char sslError[128] = { 0 };
    int sslCode = secureClient.getLastSSLError(
      sslError,
      sizeof(sslError));

    Serial.print("[TLS] BearSSL error code: ");
    Serial.println(sslCode);

    if (sslError[0] != '\0') {
      Serial.print("[TLS] Details: ");
      Serial.println(sslError);
    }
  }
}

// =====================================================
// 26. MQTT MANAGEMENT
// =====================================================

void manageMQTT() {
  if (pairingMode || WiFi.status() != WL_CONNECTED || !clockReady) {
    return;
  }

  if (!mqttClient.connected()) {
    if (millis() - lastMqttAttempt >= mqttRetryInterval) {
      lastMqttAttempt = millis();
      reconnectMQTT();
    }

    return;
  }

  mqttClient.loop();

  // Keep the newest packet pending until a publish succeeds.
  if (linkOnline && newTelemetryReady) {
    if (mqttClient.publish(mqttTopic, lastValidPacket)) {
      Serial.println("[MQTT] Telemetry published.");
      newTelemetryReady = false;
    } else {
      Serial.println("[MQTT] Publish failed; will retry.");
    }
  }
}

// =====================================================
// 27. OLED MANAGEMENT
// =====================================================

void manageOLED() {
  if (!oledAvailable) return;

  unsigned long now = millis();

  if (now - previousScreenMillis >= screenInterval) {
    previousScreenMillis = now;

    currentScreen++;

    if (currentScreen > 2) {
      currentScreen = 0;
    }
  }

  if (now - previousDisplayMillis >= displayInterval) {
    previousDisplayMillis = now;
    showScreen();
  }
}

// =====================================================
// 28. OLED SCREENS
// =====================================================

void showScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  if (currentScreen == 0) {
    display.setCursor(25, 0);
    display.println("AeroSentinel");
    display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

    display.setCursor(0, 17);
    display.print("SYSTEM : ");
    display.println(systemReady ? "READY" : "NOT READY");

    display.setCursor(0, 28);
    display.print("ARDUINO: ");
    display.println(linkOnline ? "ONLINE" : "OFFLINE");

    display.setCursor(0, 39);
    display.print("WIFI   : ");

    if (pairingMode) {
      display.println("PAIRING");
    } else {
      display.println(
        WiFi.status() == WL_CONNECTED ? "ONLINE" : "OFFLINE");
    }

    display.setCursor(0, 50);
    display.print("MQTT   : ");
    display.println(mqttClient.connected() ? "ONLINE" : "OFFLINE");

  } else if (currentScreen == 1) {
    display.setCursor(30, 0);
    display.println("SENSOR DATA");
    display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

    display.setCursor(0, 16);
    display.print("TEMP : ");
    display.print(temperature, 1);
    display.println(" C");

    display.setCursor(0, 27);
    display.print("HUM  : ");
    display.print(humidity, 1);
    display.println(" %");

    display.setCursor(0, 38);
    display.print("MQ2  : ");
    display.print(mq2Raw);
    display.print(" / ");
    display.println(mq2PPM);

    display.setCursor(0, 49);
    display.print("MQ135: ");
    display.print(mq135Raw);
    display.print(" / ");
    display.println(mq135PPM);

  } else {
    display.setCursor(25, 0);
    display.println("SYSTEM HEALTH");
    display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

    display.setCursor(0, 16);
    display.print("UART PACKETS: ");
    display.println(validPackets);

    display.setCursor(0, 27);
    display.print("HEALTH: ");

    if (healthState == 0) {
      display.println("ALL OK");
    } else if (healthState == 1) {
      display.println("DEGRADED");
    } else if (healthState == 2) {
      display.println("CRITICAL");
    } else {
      display.println("UNKNOWN");
    }

    display.setCursor(0, 38);
    display.print("HAZARD CODE: ");
    display.println(hazardState);

    display.setCursor(0, 49);
    display.print("ACTUATOR: ");
    display.println(actuatorState);
  }

  display.display();
}
