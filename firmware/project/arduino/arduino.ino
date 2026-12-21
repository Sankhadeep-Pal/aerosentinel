#include <Wire.h>
#include <math.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>

// ==========================================
// CONFIGURATION & PINS
// ==========================================
#define DEMO_MODE true
#define REQUIRE_ENV_FOR_HEALTH false
#define BUFFER_SIZE 61

#if DEMO_MODE
#warning "DEMO MODE ENABLED: Thresholds lowered for live prototype testing."
#endif

const uint8_t PIN_RELAY_FAN = 8;
const uint8_t PIN_RELAY_VALVE = 9;
const uint8_t PIN_MANUAL_RESET = 7;
const uint8_t PIN_OPTO_FEEDBACK = 2;  // DPDT Manual Override Feedback
const uint8_t PIN_DHT = 4;
const uint8_t PIN_BUZZER = 10;        // 5V Active Buzzer (via NPN Transistor)

const uint8_t RELAY_ON = LOW;
const uint8_t RELAY_OFF = HIGH;

#define DHTTYPE DHT11

#if DEMO_MODE
const uint16_t MQ135_WARNING_LIMIT = 350;
const uint16_t MQ135_WARNING_CLEAR = 300;
const uint16_t MQ135_ABS_LIMIT = 600;
const float MQ135_RATE_CRIT = 5.0f;
const float MQ135_SAFE_TOLERANCE = 0.05f;

const uint16_t MQ2_WARNING_LIMIT = 80;
const uint16_t MQ2_WARNING_CLEAR = 60;
const uint16_t MQ2_ABS_LIMIT = 200;
const float MQ2_RATE_CRIT = 4.0f;
const float MQ2_SAFE_TOLERANCE = 0.05f;
#else
const uint16_t MQ135_WARNING_LIMIT = 800;
const uint16_t MQ135_WARNING_CLEAR = 700;
const uint16_t MQ135_ABS_LIMIT = 2000;
const float MQ135_RATE_CRIT = 10.0f;
const float MQ135_SAFE_TOLERANCE = 0.05f;

const uint16_t MQ2_WARNING_LIMIT = 400;
const uint16_t MQ2_WARNING_CLEAR = 350;
const uint16_t MQ2_ABS_LIMIT = 1000;
const float MQ2_RATE_CRIT = 8.0f;
const float MQ2_SAFE_TOLERANCE = 0.05f;
#endif

// ==========================================
// CALIBRATION & TELEMETRY
// ==========================================
const float MQ135_DEFAULT_RO = 4.1f;
const float MQ2_DEFAULT_RO = 9.83f;
const float MQ135_CLEAN_AIR_RATIO = 3.6f;
const float MQ2_CLEAN_AIR_RATIO = 9.83f;

float calibratedRo135 = MQ135_DEFAULT_RO;
float calibratedRo2 = MQ2_DEFAULT_RO;
bool roCalibrated = false;

float calibSum135 = 0.0f;
float calibSum2 = 0.0f;
uint8_t calibCount135 = 0;
uint8_t calibCount2 = 0;

const float PREDICTION_HORIZON_SEC = 300.0f;
const unsigned long SOFTWARE_WARMUP_TIMEOUT = 60000UL;
const unsigned long CALIBRATION_WINDOW_START = 45000UL;
const unsigned long STUCK_TIMEOUT = 120000UL;
const uint16_t ADC_CHANGE_THRESHOLD = 3;
const unsigned long CRITICAL_RECOVERY_DELAY = 60000UL;
const uint8_t STARTUP_VALID_SAMPLES_REQ = 5;

unsigned long criticalEntryMillis = 0;
unsigned long telemetrySequence = 0;

// Buzzer timing globals
unsigned long lastBuzzerToggle = 0;
bool currentBuzzerState = false;

enum HazardState { HAZARD_NORMAL,
                   HAZARD_WARNING,
                   HAZARD_CRITICAL_LATCHED };

enum HealthState { HEALTH_ALL_OK,
                   HEALTH_DEGRADED,
                   HEALTH_CRITICAL_FAULT };

enum ActuatorState { ACTUATOR_SAFE,
                     ACTUATOR_WARNING,
                     ACTUATOR_LOCKDOWN,
                     ACTUATOR_BLIND_HALT };

HazardState hazardState = HAZARD_NORMAL;
HealthState healthState = HEALTH_ALL_OK;
ActuatorState actuatorState = ACTUATOR_BLIND_HALT;

bool systemReady = false;
bool resetAccepted = false;
bool bmpAvailable = false;
bool dhtAvailable = false;
bool tempValid = false;
bool mq135CalculationValid = false;
bool mq2CalculationValid = false;

uint16_t lastRawMQ135 = 0;
unsigned long lastChangeMQ135 = 0;
uint16_t lastRawMQ2 = 0;
unsigned long lastChangeMQ2 = 0;

bool mq135MonitorInitialized = false;
bool mq2MonitorInitialized = false;
bool mq135StabilityWarning = false;
bool mq2StabilityWarning = false;

uint16_t mq135Buffer[BUFFER_SIZE];
uint16_t mq2Buffer[BUFFER_SIZE];
unsigned long timeBuffer[BUFFER_SIZE];
bool timeBufferValid[BUFFER_SIZE];
bool mq135ValidBuffer[BUFFER_SIZE];
bool mq2ValidBuffer[BUFFER_SIZE];

uint8_t bufferIndex = 0;
uint8_t mq135ValidSamples = 0;
uint8_t mq2ValidSamples = 0;

unsigned long systemStartMillis = 0;
unsigned long previousMillis = 0;
const unsigned long interval = 1000UL;

unsigned long lastDHTMillis = 0;
const unsigned long DHT_INTERVAL = 2000UL;

bool lastRawButtonState = HIGH;
bool stableButtonState = HIGH;
bool resetButtonPressed = false;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50UL;

Adafruit_BMP280 bmp;
DHT dht(PIN_DHT, DHTTYPE);

float currentTemp = 25.0f;
float currentPress = 1013.25f;
float currentHum = 50.0f;
unsigned long lastBMPRetry = 0;
const unsigned long BMP_RETRY_INTERVAL = 5000UL;

void setup() {
    // AeroSentinel UART - TX: D1, Baud: 9600, Format: NDJSON
    Serial.begin(9600);

    // WRITE HIGH (RELAY_OFF) FIRST TO PREVENT ACTIVE-LOW BOOT GLITCH
    digitalWrite(PIN_RELAY_FAN, RELAY_OFF);
    digitalWrite(PIN_RELAY_VALVE, RELAY_OFF);

    Wire.begin();
    Wire.setWireTimeout(3000, true);

    pinMode(PIN_RELAY_FAN, OUTPUT);
    pinMode(PIN_RELAY_VALVE, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);  // Initialize buzzer to OFF
    pinMode(PIN_MANUAL_RESET, INPUT_PULLUP);
    pinMode(PIN_OPTO_FEEDBACK, INPUT_PULLUP);  // DPDT Feedback Pin

    systemStartMillis = millis();

    if (bmp.begin(0x76) || bmp.begin(0x77)) {
        bmpAvailable = true;
    }

    dht.begin();
    lastDHTMillis = systemStartMillis;

    // Bare-metal ADC setup (AVcc reference, 128 prescaler -> 125kHz ADC clock)
    ADMUX = (1 << REFS0);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

    for (int i = 0; i < BUFFER_SIZE; i++) {
        mq135Buffer[i] = 0;
        mq2Buffer[i] = 0;
        timeBuffer[i] = 0;
        timeBufferValid[i] = false;
        mq135ValidBuffer[i] = false;
        mq2ValidBuffer[i] = false;
    }
}

uint16_t readRawADC(uint8_t channel) {
    channel &= 0x07;
    ADMUX = (ADMUX & 0xF8) | channel;
    delayMicroseconds(200);  // Settle S/H capacitor across high-impedance MQ sensors
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)) {
        ;
    }
    return ADC;
}

float calculateResistance(uint16_t rawADC) {
    if (rawADC == 0 || rawADC >= 1022) {
        return -1.0f;
    }
    float voltage = rawADC * (5.0f / 1023.0f);
    return ((5.0f - voltage) / voltage) * 10.0f;
}

float getEnvironmentalCorrection(float tempC, float humPct) {
    float factor = 1.385f - (0.012f * tempC) - (0.0025f * humPct);
    if (!isfinite(factor) || factor < 0.5f) {
        return 0.5f;
    }
    if (factor > 1.8f) {
        return 1.8f;
    }
    return factor;
}

bool calculatePPM(float Rs, float Ro, float a, float b, uint16_t &result) {
    if (!isfinite(Rs) || !isfinite(Ro) || !isfinite(a) || !isfinite(b) || Rs <= 0.0f || Ro <= 0.0f) {
        return false;
    }
    float ratio = Rs / Ro;
    if (!isfinite(ratio) || ratio <= 0.0f) {
        return false;
    }
    float ppm = a * pow(ratio, b);
    if (!isfinite(ppm) || ppm < 0.0f) {
        return false;
    }
    result = (ppm >= UINT16_MAX) ? UINT16_MAX : (uint16_t)ppm;
    return true;
}

bool updateStabilityMonitor(uint16_t raw, unsigned long now, uint16_t &lastRaw, unsigned long &lastChange, bool &initialized) {
    if (!initialized) {
        lastRaw = raw;
        lastChange = now;
        initialized = true;
        return false;
    }
    if (abs((int)raw - (int)lastRaw) >= ADC_CHANGE_THRESHOLD) {
        lastRaw = raw;
        lastChange = now;
    }
    return ((now - lastChange) >= STUCK_TIMEOUT);
}

int getHistoricalIndex(unsigned long targetAgeMillis, unsigned long maxAgeMillis, unsigned long currentMillis, uint8_t validSamples, const bool validBuffer[]) {
    if (validSamples <= 1) {
        return -1;
    }
    for (int i = 1; i < validSamples; i++) {
        int idx = (bufferIndex + BUFFER_SIZE - i) % BUFFER_SIZE;
        if (!validBuffer[idx]) {
            return -1;
        }
        if (!timeBufferValid[idx]) {
            continue;
        }
        unsigned long age = currentMillis - timeBuffer[idx];
        if (age >= targetAgeMillis && age <= maxAgeMillis) {
            return idx;
        }
    }
    return -1;
}

float calculateRate(uint16_t current, uint16_t historical, unsigned long currentTime, unsigned long historicalTime) {
    float elapsedSeconds = (float)(currentTime - historicalTime) / 1000.0f;
    if (elapsedSeconds <= 0.0f) {
        return 0.0f;
    }
    return ((float)current - (float)historical) / elapsedSeconds;
}

bool hasSustainedSafeHistory() {
    if (mq135ValidSamples < BUFFER_SIZE || mq2ValidSamples < BUFFER_SIZE) {
        return false;
    }
    for (int i = 0; i < BUFFER_SIZE; i++) {
        int idx = (bufferIndex + BUFFER_SIZE - i) % BUFFER_SIZE;
        if (!mq135ValidBuffer[idx] || !mq2ValidBuffer[idx] || !timeBufferValid[idx]) {
            return false;
        }
        if (mq135Buffer[idx] >= MQ135_WARNING_CLEAR || mq2Buffer[idx] >= MQ2_WARNING_CLEAR) {
            return false;
        }
        if (i < (BUFFER_SIZE - 1)) {
            int olderIdx = (bufferIndex + BUFFER_SIZE - (i + 1)) % BUFFER_SIZE;
            if (!timeBufferValid[olderIdx]) {
                return false;
            }
            unsigned long gap = timeBuffer[idx] - timeBuffer[olderIdx];
            if (gap == 0 || gap > 2000UL) {
                return false;
            }
        }
    }
    unsigned long newestTime = timeBuffer[bufferIndex];
    unsigned long oldestTime = timeBuffer[(bufferIndex + BUFFER_SIZE - (BUFFER_SIZE - 1)) % BUFFER_SIZE];
    if (newestTime - oldestTime < 59000UL) {
        return false;
    }
    return true;
}

void executeActuatorPolicy(HazardState hazard, HealthState health) {
    // 1. Check if human operator flipped the physical DPDT switch
    bool manualOverrideActive = (digitalRead(PIN_OPTO_FEEDBACK) == LOW);

    if (manualOverrideActive) {
        actuatorState = ACTUATOR_LOCKDOWN;
        digitalWrite(PIN_RELAY_FAN, RELAY_OFF);
        digitalWrite(PIN_RELAY_VALVE, RELAY_OFF);
        return;
    }

    // 2. Normal automated execution resumes if override is untouched
    if (!systemReady || health != HEALTH_ALL_OK) {
        actuatorState = ACTUATOR_BLIND_HALT;
        digitalWrite(PIN_RELAY_FAN, RELAY_OFF);
        digitalWrite(PIN_RELAY_VALVE, RELAY_OFF);
        return;
    }

    // 3. Hazard logic controls the system state (buzzer reads from this state)
    if (hazard == HAZARD_CRITICAL_LATCHED) {
        actuatorState = ACTUATOR_LOCKDOWN;
        digitalWrite(PIN_RELAY_FAN, RELAY_ON);
        digitalWrite(PIN_RELAY_VALVE, RELAY_OFF);
    } else if (hazard == HAZARD_WARNING) {
        actuatorState = ACTUATOR_WARNING;
        digitalWrite(PIN_RELAY_FAN, RELAY_ON);
        digitalWrite(PIN_RELAY_VALVE, RELAY_ON);
    } else {
        actuatorState = ACTUATOR_SAFE;
        digitalWrite(PIN_RELAY_FAN, RELAY_OFF);
        digitalWrite(PIN_RELAY_VALVE, RELAY_ON);
    }
}

void loop() {
    unsigned long currentMillis = millis();

    // ==========================================
    // NON-BLOCKING BUZZER PULSING LOGIC
    // ==========================================
    if (actuatorState == ACTUATOR_LOCKDOWN) {
        // Fast, urgent beep for critical hazard (200ms on/off)
        if (currentMillis - lastBuzzerToggle >= 200UL) {
            lastBuzzerToggle = currentMillis;
            currentBuzzerState = !currentBuzzerState;
            digitalWrite(PIN_BUZZER, currentBuzzerState ? HIGH : LOW);
        }
    } else if (actuatorState == ACTUATOR_WARNING) {
        // Slower beep for warning (800ms on/off)
        if (currentMillis - lastBuzzerToggle >= 800UL) {
            lastBuzzerToggle = currentMillis;
            currentBuzzerState = !currentBuzzerState;
            digitalWrite(PIN_BUZZER, currentBuzzerState ? HIGH : LOW);
        }
    } else {
        // Ensure buzzer is silenced during SAFE or BLIND_HALT states
        if (currentBuzzerState) {
            currentBuzzerState = false;
            digitalWrite(PIN_BUZZER, LOW);
        }
    }

    // ==========================================
    // BUTTON DEBOUNCE LOGIC
    // ==========================================
    bool reading = digitalRead(PIN_MANUAL_RESET);
    if (reading != lastRawButtonState) {
        lastDebounceTime = currentMillis;
        lastRawButtonState = reading;
    }

    if (currentMillis - lastDebounceTime >= debounceDelay) {
        if (reading != stableButtonState) {
            stableButtonState = reading;
            if (stableButtonState == LOW) {
                resetButtonPressed = true;
            }
        }
    }

    // ==========================================
    // MAIN 1-SECOND SENSOR & TELEMETRY LOOP
    // ==========================================
    if (currentMillis - previousMillis >= interval) {
        previousMillis = currentMillis;
        unsigned long uptime = currentMillis - systemStartMillis;
        bool isWarmingUp = (uptime < SOFTWARE_WARMUP_TIMEOUT);

        if (!bmpAvailable && (currentMillis - lastBMPRetry >= BMP_RETRY_INTERVAL)) {
            lastBMPRetry = currentMillis;
            if (bmp.begin(0x76) || bmp.begin(0x77)) {
                bmpAvailable = true;
            }
        }

        if (bmpAvailable) {
            float t = bmp.readTemperature();
            float p = bmp.readPressure() / 100.0F;
            if (isfinite(t) && isfinite(p) && t >= -40.0f && t <= 85.0f && p >= 300.0f && p <= 1100.0f) {
                currentTemp = t;
                currentPress = p;
                tempValid = true;
            } else {
                bmpAvailable = false;
                tempValid = false;
            }
        }

        if (currentMillis - lastDHTMillis >= DHT_INTERVAL) {
            lastDHTMillis = currentMillis;
            float h = dht.readHumidity();
            float t = dht.readTemperature();
            bool humidityValid = isfinite(h) && h >= 0.0f && h <= 100.0f;
            bool temperatureValid = isfinite(t) && t >= 0.0f && t <= 50.0f;
            dhtAvailable = humidityValid;
            
            if (humidityValid) {
                currentHum = h;
            }
            if (!bmpAvailable) {
                tempValid = temperatureValid;
                if (temperatureValid) {
                    currentTemp = t;
                }
            }
        }

        uint16_t rawMQ135 = readRawADC(0);
        uint16_t rawMQ2 = readRawADC(1);

        mq135StabilityWarning = updateStabilityMonitor(rawMQ135, currentMillis, lastRawMQ135, lastChangeMQ135, mq135MonitorInitialized);
        mq2StabilityWarning = updateStabilityMonitor(rawMQ2, currentMillis, lastRawMQ2, lastChangeMQ2, mq2MonitorInitialized);

        float rs135Raw = calculateResistance(rawMQ135);
        float rs2Raw = calculateResistance(rawMQ2);
        bool mq135ResistanceValid = isfinite(rs135Raw) && rs135Raw > 0.0f;
        bool mq2ResistanceValid = isfinite(rs2Raw) && rs2Raw > 0.0f;

        float envFactor = getEnvironmentalCorrection(tempValid ? currentTemp : 25.0f, dhtAvailable ? currentHum : 50.0f);
        float rs135Comp = mq135ResistanceValid ? (rs135Raw / envFactor) : -1.0f;
        float rs2Comp = mq2ResistanceValid ? (rs2Raw / envFactor) : -1.0f;

        if (isWarmingUp) {
            if (uptime >= CALIBRATION_WINDOW_START) {
                if (mq135ResistanceValid) {
                    calibSum135 += rs135Comp;
                    calibCount135++;
                }
                if (mq2ResistanceValid) {
                    calibSum2 += rs2Comp;
                    calibCount2++;
                }
            }
        } else if (!roCalibrated) {
            roCalibrated = true;
            if (calibCount135 >= 5) {
                float candidateRo135 = (calibSum135 / (float)calibCount135) / MQ135_CLEAN_AIR_RATIO;
                if (isfinite(candidateRo135) && candidateRo135 >= 0.5f && candidateRo135 <= 100.0f) {
                    calibratedRo135 = candidateRo135;
                }
            }
            if (calibCount2 >= 5) {
                float candidateRo2 = (calibSum2 / (float)calibCount2) / MQ2_CLEAN_AIR_RATIO;
                if (isfinite(candidateRo2) && candidateRo2 >= 0.5f && candidateRo2 <= 100.0f) {
                    calibratedRo2 = candidateRo2;
                }
            }
        }

        uint16_t ppmMQ135 = 0;
        uint16_t ppmMQ2 = 0;
        bool mq135PPMCalculationOK = calculatePPM(rs135Comp, calibratedRo135, 116.6f, -2.76f, ppmMQ135);
        bool mq2PPMCalculationOK = calculatePPM(rs2Comp, calibratedRo2, 600.0f, -2.1f, ppmMQ2);

        mq135CalculationValid = (!isWarmingUp && mq135ResistanceValid && mq135PPMCalculationOK);
        mq2CalculationValid = (!isWarmingUp && mq2ResistanceValid && mq2PPMCalculationOK);
        bool bothSensorsValid = (mq135CalculationValid && mq2CalculationValid);

        if (!bothSensorsValid) {
            systemReady = false;
        }

        if (!mq135CalculationValid) {
            mq135ValidSamples = 0;
        } else if (mq135ValidSamples < BUFFER_SIZE) {
            mq135ValidSamples++;
        }

        if (!mq2CalculationValid) {
            mq2ValidSamples = 0;
        } else if (mq2ValidSamples < BUFFER_SIZE) {
            mq2ValidSamples++;
        }

        bool envHealthy = true;
#if REQUIRE_ENV_FOR_HEALTH
        envHealthy = (bmpAvailable || tempValid) && dhtAvailable;
#endif

        if (!mq135CalculationValid && !mq2CalculationValid && !isWarmingUp) {
            healthState = HEALTH_CRITICAL_FAULT;
        } else if (!mq135CalculationValid || !mq2CalculationValid || !envHealthy) {
            healthState = (isWarmingUp) ? HEALTH_ALL_OK : HEALTH_DEGRADED;
        } else {
            healthState = HEALTH_ALL_OK;
        }

        mq135Buffer[bufferIndex] = ppmMQ135;
        mq2Buffer[bufferIndex] = ppmMQ2;
        timeBuffer[bufferIndex] = currentMillis;
        timeBufferValid[bufferIndex] = true;
        mq135ValidBuffer[bufferIndex] = mq135CalculationValid;
        mq2ValidBuffer[bufferIndex] = mq2CalculationValid;

        float rate5s_135 = 0.0f, rate15s_135 = 0.0f, rate60s_135 = 0.0f;
        float rate5s_2 = 0.0f, rate15s_2 = 0.0f, rate60s_2 = 0.0f;
        float proj5m_135 = 0.0f, proj5m_2 = 0.0f;
        bool prediction135Valid = false;
        bool prediction2Valid = false;

        int idx5s_135 = getHistoricalIndex(5000, 7000, currentMillis, mq135ValidSamples, mq135ValidBuffer);
        int idx5s_2 = getHistoricalIndex(5000, 7000, currentMillis, mq2ValidSamples, mq2ValidBuffer);
        if (idx5s_135 != -1) {
            rate5s_135 = calculateRate(ppmMQ135, mq135Buffer[idx5s_135], currentMillis, timeBuffer[idx5s_135]);
        }
        if (idx5s_2 != -1) {
            rate5s_2 = calculateRate(ppmMQ2, mq2Buffer[idx5s_2], currentMillis, timeBuffer[idx5s_2]);
        }

        int idx15s_135 = getHistoricalIndex(15000, 18000, currentMillis, mq135ValidSamples, mq135ValidBuffer);
        int idx15s_2 = getHistoricalIndex(15000, 18000, currentMillis, mq2ValidSamples, mq2ValidBuffer);
        if (idx15s_135 != -1) {
            rate15s_135 = calculateRate(ppmMQ135, mq135Buffer[idx15s_135], currentMillis, timeBuffer[idx15s_135]);
        }
        if (idx15s_2 != -1) {
            rate15s_2 = calculateRate(ppmMQ2, mq2Buffer[idx15s_2], currentMillis, timeBuffer[idx15s_2]);
        }

        int idx60s_135 = getHistoricalIndex(60000, 65000, currentMillis, mq135ValidSamples, mq135ValidBuffer);
        int idx60s_2 = getHistoricalIndex(60000, 65000, currentMillis, mq2ValidSamples, mq2ValidBuffer);

        if (idx60s_135 != -1) {
            prediction135Valid = true;
            rate60s_135 = calculateRate(ppmMQ135, mq135Buffer[idx60s_135], currentMillis, timeBuffer[idx60s_135]);
            proj5m_135 = (rate60s_135 > 0.0f) ? (ppmMQ135 + (rate60s_135 * PREDICTION_HORIZON_SEC)) : (float)ppmMQ135;
        }
        if (idx60s_2 != -1) {
            prediction2Valid = true;
            rate60s_2 = calculateRate(ppmMQ2, mq2Buffer[idx60s_2], currentMillis, timeBuffer[idx60s_2]);
            proj5m_2 = (rate60s_2 > 0.0f) ? (ppmMQ2 + (rate60s_2 * PREDICTION_HORIZON_SEC)) : (float)ppmMQ2;
        }

        if (hazardState != HAZARD_CRITICAL_LATCHED && !isWarmingUp) {
            bool criticalTrigger = false;
            bool warningTrigger = false;
            bool warningClear = true;

            if ((mq135CalculationValid && ppmMQ135 >= MQ135_ABS_LIMIT) || (mq2CalculationValid && ppmMQ2 >= MQ2_ABS_LIMIT)) {
                criticalTrigger = true;
            } else if ((mq135CalculationValid && prediction135Valid && proj5m_135 >= MQ135_ABS_LIMIT) || (mq2CalculationValid && prediction2Valid && proj5m_2 >= MQ2_ABS_LIMIT)) {
                criticalTrigger = true;
            } else if ((mq135CalculationValid && idx5s_135 != -1 && rate5s_135 >= MQ135_RATE_CRIT) || (mq2CalculationValid && idx5s_2 != -1 && rate5s_2 >= MQ2_RATE_CRIT)) {
                criticalTrigger = true;
            }

            if ((mq135CalculationValid && (ppmMQ135 >= MQ135_WARNING_LIMIT || (idx15s_135 != -1 && rate15s_135 >= (MQ135_RATE_CRIT / 2.0f)))) ||
                (mq2CalculationValid && (ppmMQ2 >= MQ2_WARNING_LIMIT || (idx15s_2 != -1 && rate15s_2 >= (MQ2_RATE_CRIT / 2.0f))))) {
                warningTrigger = true;
                warningClear = false;
            } else if ((mq135CalculationValid && ppmMQ135 > MQ135_WARNING_CLEAR) || (mq2CalculationValid && ppmMQ2 > MQ2_WARNING_CLEAR)) {
                warningClear = false;
            }

            if (!bothSensorsValid) {
                warningClear = false;
            }

            if (criticalTrigger) {
                hazardState = HAZARD_CRITICAL_LATCHED;
                criticalEntryMillis = currentMillis;
            } else if (warningTrigger) {
                hazardState = HAZARD_WARNING;
            } else if (warningClear) {
                hazardState = HAZARD_NORMAL;
            }
        }

        if (resetButtonPressed) {
            resetButtonPressed = false;
            if (hazardState == HAZARD_CRITICAL_LATCHED) {
                bool sensorsHealthy = (healthState == HEALTH_ALL_OK);
                bool sustainedSafe = hasSustainedSafeHistory();
                bool recoveryDelayComplete = (currentMillis - criticalEntryMillis >= CRITICAL_RECOVERY_DELAY);
                bool historyAvailable = (idx5s_135 != -1 && idx15s_135 != -1 && prediction135Valid && idx5s_2 != -1 && idx15s_2 != -1 && prediction2Valid);
                bool trendsSafe = historyAvailable &&
                                  (rate5s_135 <= MQ135_SAFE_TOLERANCE && rate15s_135 <= MQ135_SAFE_TOLERANCE && proj5m_135 < MQ135_WARNING_LIMIT) &&
                                  (rate5s_2 <= MQ2_SAFE_TOLERANCE && rate15s_2 <= MQ2_SAFE_TOLERANCE && proj5m_2 < MQ2_WARNING_LIMIT);

                if (sensorsHealthy && sustainedSafe && recoveryDelayComplete && trendsSafe) {
                    hazardState = HAZARD_NORMAL;
                    systemReady = false;
                    resetAccepted = true;
                }
            }
        }

        if (!resetAccepted && !systemReady && !isWarmingUp && healthState == HEALTH_ALL_OK) {
            if (mq135ValidSamples >= STARTUP_VALID_SAMPLES_REQ && mq2ValidSamples >= STARTUP_VALID_SAMPLES_REQ) {
                systemReady = true;
            }
        }

        if (resetAccepted) {
            resetAccepted = false;
        }

        executeActuatorPolicy(hazardState, healthState);
        bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;

        // --- NDJSON TELEMETRY PAYLOAD GENERATION ---
        Serial.print(F("{\"seq\":"));
        Serial.print(telemetrySequence++);
        Serial.print(F(",\"sys\":"));
        Serial.print(systemReady);
        Serial.print(F(",\"haz\":"));
        Serial.print(hazardState);
        Serial.print(F(",\"hlt\":"));
        Serial.print(healthState);
        Serial.print(F(",\"act\":"));
        Serial.print(actuatorState);
        Serial.print(F(",\"tmp\":"));
        Serial.print(currentTemp, 1);
        Serial.print(F(",\"hum\":"));
        Serial.print(currentHum, 1);
        Serial.print(F(",\"prs\":"));
        Serial.print(currentPress, 1);
        Serial.print(F(",\"cmp\":"));
        Serial.print(envFactor, 3);
        Serial.print(F(",\"m1r\":"));
        Serial.print(rawMQ135);
        Serial.print(F(",\"m1p\":"));
        Serial.print(ppmMQ135);
        Serial.print(F(",\"m2r\":"));
        Serial.print(rawMQ2);
        Serial.print(F(",\"m2p\":"));
        Serial.print(ppmMQ2);
        Serial.println(F("}"));
    }
}