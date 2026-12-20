/*
  ElderGuard — Comprehensive Directional & Multi-Axis Fall Matrix Tracker
  =============================================================================
  Board   : ESP32-S3-N16R8
  Sensors : MPU6050 (Wire: SDA=GPIO6, SCL=GPIO7)
            BMP388  (Wire1: SDA=GPIO8, SCL=GPIO9)
  Feature : Strict 50Hz Sampling & 6-Axis AI Model Telemetry Logging
  Network : WiFi + MQTT(TLS) to HiveMQ Cloud + HTTP AI Inference (Dual-Core)
*/

#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <MQTT.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

#define SDA_BMP 8
#define SCL_BMP 9
#define SDA_MPU 6
#define SCL_MPU 7

// ============================================================================
// NETWORK CONFIG
// ============================================================================
const char* WIFI_SSID  = "psb_open";
const char* WIFI_PASS  = "YOUR_WIFI_PASSWORD";
const char* MQTT_HOST  = "14547f3c61254b3bb7e093b35d880397.s1.eu.hivemq.cloud";
const char* MQTT_USER  = "YOUR_HIVEMQ_DEVICE_USERNAME";
const char* MQTT_PASS  = "YOUR_HIVEMQ_DEVICE_PASSWORD";
const char* DEVICE_ID  = "EG01";

const char* serverName = "http://10.121.224.149:8000/predict";

// ============================================================================
// DUAL-CORE AI BUFFERING VARIABLES (THREAD-SAFE)
// ============================================================================
#define WINDOW_SIZE 100
float window_data[WINDOW_SIZE][7];
int sampleCount = 0;

// Variables shared between Core 1 (Sensors) and Core 0 (HTTP)
float ai_send_buffer[WINDOW_SIZE][7];
volatile bool ai_data_ready = false;

// Fixed char array prevents heap fragmentation across cores
char latest_prediction_buf[32] = "";
volatile bool new_prediction_ready = false;
TaskHandle_t aiTaskHandle;

float currentLat = 21.1458;
float currentLon = 79.0882;

// Patient profile variables
float userAgeYears   = 53.0f;
float userHeightCm   = 173.74f;
float userWeightKg   = 65.0f;

WiFiClientSecure net;
MQTTClient mqtt(2048); // Expanded buffer to 2048 bytes for large fall JSON payloads

String topicEvent()  { return "eg/" + String(DEVICE_ID) + "/event";  }
String topicStatus() { return "eg/" + String(DEVICE_ID) + "/status"; }
String topicLwt()    { return "eg/" + String(DEVICE_ID) + "/lwt";    }
String topicLongLie(){ return "eg/" + String(DEVICE_ID) + "/longlie";}
String topicProfile(){ return "eg/" + String(DEVICE_ID) + "/profile";}
String topicConfig() { return "eg/" + String(DEVICE_ID) + "/config"; }
String topicActivity(){ return "eg/" + String(DEVICE_ID) + "/activity";}

bool profileReceivedFromCloud = false;

float extractJsonFloat(const String& json, const char* key, float fallback) {
    String pattern = "\"" + String(key) + "\":";
    int idx = json.indexOf(pattern);
    if (idx < 0) return fallback;
    idx += pattern.length();
    int end = idx;
    while (end < (int)json.length() && (isDigit(json[end]) || json[end] == '-' || json[end] == '.')) end++;
    if (end == idx) return fallback;
    return json.substring(idx, end).toFloat();
}

void publishProfileSnapshot();

void onMqttMessage(String &topic, String &payload) {
    if (topic == topicConfig()) {
        float age = extractJsonFloat(payload, "age", -1);
        float height = extractJsonFloat(payload, "heightCm", -1);
        float weight = extractJsonFloat(payload, "weightKg", -1);
        if (age > 0 && height > 0 && weight > 0) {
            userAgeYears = age;
            userHeightCm = height;
            userWeightKg = weight;
            profileReceivedFromCloud = true;
            Serial.print("[CONFIG] Profile received from dashboard: ");
            Serial.println(payload);

            if (mqtt.connected()) {
                publishProfileSnapshot();
            }
        }
    }
}

void connectAll() {
    Serial.print("WiFi connecting");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED) {
        delay(300);
        Serial.print(".");
        if (millis() - wifiStart > 20000) {
            Serial.println(F("\n[NET] WiFi taking long — continuing to retry in background."));
            wifiStart = millis();
        }
    }
    Serial.println(" connected");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());

    net.setInsecure();
    mqtt.begin(MQTT_HOST, 8883, net);
    mqtt.setWill(topicLwt().c_str(), "offline", true, 1);

    Serial.print("MQTT connecting");
    while (!mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS)) {
        delay(500);
        Serial.print(".");
    }
    Serial.println(" connected");
    mqtt.publish(topicLwt().c_str(), "online", true, 1);
    mqtt.subscribe(topicConfig().c_str(), 1);
}

const float MPU_IMPACT_THRESHOLD_G = 1.9f;
const float TILT_THRESHOLD_DEG      = 18.0f;

#define BMP388_ADDRESS 0x76
Adafruit_BMP3XX bmp;

const float WAIST_HEIGHT_RATIO = 0.56f;
const float THRESH_PERCENT     = 0.22f;
const float MAX_VALID_FALL_CM  = 200.0f;

#define MEDIAN_WINDOW 5
#define MA_WINDOW     6
#define HIST_LEN      100

const unsigned long CALIBRATION_DURATION_MS = 3000;

float Hw = 0.0f; float dH_min_cm = 0.0f; float hPa_per_cm = 0.00113f; float dP_min_hPa = 0.0f;
float medianBuffer[MEDIAN_WINDOW]; int medianIndex = 0; bool medianFilled = false;
float maBuffer[MA_WINDOW]; int maIndex = 0; bool maFilled = false;

struct PressureSample { float pressure; unsigned long timestamp; };
PressureSample history[HIST_LEN];
int historyIdx = 0; int historyCount = 0;
float standingReferenceP = 0.0f;

const unsigned long SAMPLE_INTERVAL_MPU_MS = 20;
const unsigned long SAMPLE_INTERVAL_BMP_MS = 20;
const unsigned long PRINT_INTERVAL_MS      = 200;
const unsigned long HEARTBEAT_INTERVAL_MS  = 2000;

unsigned long lastSampleMpuTime = 0;
unsigned long lastSampleBmpTime = 0;
unsigned long lastPrintTime     = 0;
unsigned long lastHeartbeatTime = 0;

bool freefallWitnessed = false;
unsigned long lastFreefallTime = 0;

bool longLieActive = false;
bool longLieEscalated = false;
unsigned long longLieStartTime = 0;
unsigned long recoveryStableSince = 0;
float fallPreImpactBaselineP = 0.0f;
float fallFloorPressureP     = 0.0f;

const unsigned long LONG_LIE_THRESHOLD_MS         = 30000;
const unsigned long LONG_LIE_RECOVERY_SUSTAIN_MS  = 800;

Adafruit_MPU6050 mpu;

float currentPitch = 0.0f;
float currentRoll  = 0.0f;

int getImpactScoreAndLevel(float peakG, const char*& outLevelName) {
    if (peakG < 2.5f) { outLevelName = "ADL / No Impact"; return 1; }
    else if (peakG <= 4.0f) { outLevelName = "Low"; return 2; }
    else if (peakG <= 7.0f) { outLevelName = "Moderate"; return 3; }
    else if (peakG <= 12.0f) { outLevelName = "High"; return 4; }
    else { outLevelName = "Critical"; return 5; }
}

void getDirectionDetails(String direction, int& outDirScore, const char*& outHotspot, const char*& outSecondary) {
    if (direction == "FORWARD") { outDirScore = 3; outHotspot = "Wrist / Forearm"; outSecondary= "Elbow / Shoulder"; }
    else if (direction == "BACKWARD") { outDirScore = 2; outHotspot = "Occipital Head / Skull"; outSecondary= "Spine / Sacrum-Coccyx"; }
    else if (direction == "LEFT" || direction == "RIGHT") { outDirScore = 1; outHotspot = "Hip / Greater Trochanter"; outSecondary= "Head / Shoulder"; }
    else { outDirScore = 2; outHotspot = "General Torso / Head"; outSecondary= "Multiple Regions"; }
}

int getAgeScore(float age) {
    if (age < 60.0f) return 1; if (age <= 65.0f) return 1;
    if (age <= 70.0f) return 2; if (age <= 75.0f) return 3;
    if (age <= 80.0f) return 4; if (age <= 85.0f) return 5; return 6;
}

float calculateBMI(float weightKg, float heightCm) {
    float heightM = heightCm / 100.0f;
    if (heightM <= 0) return 22.0f;
    return weightKg / (heightM * heightM);
}

float getBmiModifier(float bmi, const char*& outBmiCategory) {
    if (bmi < 16.0f)      { outBmiCategory = "Severe Underweight"; return 1.9f; }
    else if (bmi < 17.0f) { outBmiCategory = "Moderate Underweight"; return 1.5f; }
    else if (bmi < 18.5f) { outBmiCategory = "Mild Underweight"; return 1.3f; }
    else if (bmi <= 24.9f){ outBmiCategory = "Normal"; return 1.0f; }
    else if (bmi <= 29.9f){ outBmiCategory = "Overweight"; return 1.1f; }
    else if (bmi <= 34.9f){ outBmiCategory = "Obesity I"; return 1.3f; }
    else if (bmi <= 39.9f){ outBmiCategory = "Obesity II"; return 1.5f; }
    else                  { outBmiCategory = "Obesity III"; return 1.8f; }
}

void recoverMPU6050() {
    Serial.println(F("\n[WATCHDOG] MPU6050 link lost! Resetting..."));
    Wire.end(); delay(50);
    Wire.begin(SDA_MPU, SCL_MPU); Wire.setClock(400000);
    if (mpu.begin(0x68, &Wire)) {
        mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    }
}

float computeMedian(float newVal) {
    medianBuffer[medianIndex] = newVal; medianIndex = (medianIndex + 1) % MEDIAN_WINDOW;
    if (medianIndex == 0) medianFilled = true;
    int count = medianFilled ? MEDIAN_WINDOW : medianIndex;
    if (count == 0) return newVal;
    float sorted[MEDIAN_WINDOW];
    for (int i = 0; i < count; i++) sorted[i] = medianBuffer[i];
    for (int i = 1; i < count; i++) {
        float key = sorted[i]; int j = i - 1;
        while (j >= 0 && sorted[j] > key) { sorted[j+1] = sorted[j]; j--; }
        sorted[j+1] = key;
    }
    return sorted[count / 2];
}

float computeMovingAverage(float newVal) {
    float despiked = computeMedian(newVal);
    maBuffer[maIndex] = despiked; maIndex = (maIndex + 1) % MA_WINDOW;
    if (maIndex == 0) maFilled = true;
    int count = maFilled ? MA_WINDOW : maIndex;
    if (count == 0) return despiked;
    float sum = 0;
    for (int i = 0; i < count; i++) sum += maBuffer[i];
    return sum / count;
}

void pushHistory(float p, unsigned long t) {
    history[historyIdx].pressure  = p;
    history[historyIdx].timestamp = t;
    historyIdx = (historyIdx + 1) % HIST_LEN;
    if (historyCount < HIST_LEN) historyCount++;
}

bool getStablePreImpactBaseline(unsigned long impactTime, float &outBaseP) {
    float sumP = 0.0f; int count = 0;
    for (int i = 0; i < historyCount; i++) {
        unsigned long age = impactTime - history[i].timestamp;
        if (age >= 800 && age <= 1800) { sumP += history[i].pressure; count++; }
    }
    if (count > 0) { outBaseP = sumP / count; return true; }
    return false;
}

float readPressureHPA() {
    if (!bmp.performReading()) return NAN;
    return bmp.pressure / 100.0f;
}

void computeThresholds(float baseP) {
    Hw = WAIST_HEIGHT_RATIO * userHeightCm;
    dH_min_cm = THRESH_PERCENT * Hw;
    hPa_per_cm = (0.12f * baseP) / 100000.0f;
    if (hPa_per_cm <= 0) hPa_per_cm = 0.00113f;
    dP_min_hPa = dH_min_cm * hPa_per_cm;
}

void publishProfileSnapshot() {
    const char* bmiCategory = ""; float userBmi = calculateBMI(userWeightKg, userHeightCm);
    getBmiModifier(userBmi, bmiCategory);
    char payload[256];
    snprintf(payload, sizeof(payload), "{\"id\":\"%s\",\"ts\":%lu,\"type\":\"PROFILE\",\"age\":%.0f,\"heightCm\":%.1f,\"weightKg\":%.1f,\"bmi\":%.1f,\"bmiCategory\":\"%s\"}",
        DEVICE_ID, millis()/1000, userAgeYears, userHeightCm, userWeightKg, userBmi, bmiCategory);

    // Non-blocking QoS 0 publishing
    mqtt.publish(topicProfile().c_str(), payload, true, 0);
}

void runWarmupAndSetup() {
    Serial.println(F("*** BMP388 WARM-UP ENGINE STABILIZATION (3s) ***"));
    medianIndex = 0; medianFilled = false; maIndex = 0; maFilled = false; historyIdx = 0; historyCount = 0;
    double sum = 0; int count = 0;
    unsigned long startT = millis();
    while (millis() - startT < CALIBRATION_DURATION_MS) {
        float rawP = readPressureHPA();
        if (!isnan(rawP)) {
            float ma = computeMovingAverage(rawP);
            sum += ma; count++; pushHistory(ma, millis());
        }
        mqtt.loop(); delay(20);
    }
    standingReferenceP = (count > 0) ? (float)(sum / count) : 946.0f;
    computeThresholds(standingReferenceP);
    Serial.println(F("*** ALL LOGIC ENGINES ONLINE (50Hz Active) ***"));
}

String calculateImpactDirection(float ax, float ay, float az) {
    float pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f / M_PI;
    float roll  = atan2(ay, az) * 180.0f / M_PI;
    if (pitch >  10.0f)              return "FORWARD";
    if (pitch < -TILT_THRESHOLD_DEG) return "BACKWARD";
    if (roll  >  10.0f)              return "RIGHT";
    if (roll  < -10.0f)              return "LEFT";
    return "FLAT";
}

void publishFallEvent(float peakG, String direction, float dropCm, float forceN, int dirScore, const char* hotspot, const char* secondary,
                       int ageScore, float userBmi, const char* bmiCategory, float bmiMod, float compositeScore, const char* riskTier) {
    char payload[600];
    snprintf(payload, sizeof(payload),
        "{\"id\":\"%s\",\"ts\":%lu,\"type\":\"FALL\",\"dir\":\"%s\",\"hotspot\":\"%s\",\"secondary\":\"%s\","
        "\"g\":%.2f,\"forceN\":%.1f,\"dropCm\":%.1f,\"dirScore\":%d,\"ageScore\":%d,"
        "\"bmi\":%.1f,\"bmiCategory\":\"%s\",\"bmiMod\":%.1f,\"risk\":%.1f,\"riskMax\":35.0,\"riskTier\":\"%s\",\"lat\":%.4f,\"lon\":%.4f}",
        DEVICE_ID, millis()/1000, direction.c_str(), hotspot, secondary, peakG, forceN, dropCm, dirScore, ageScore,
        userBmi, bmiCategory, bmiMod, compositeScore, riskTier, currentLat, currentLon);

    // Non-blocking QoS 0 publishing
    mqtt.publish(topicEvent().c_str(), payload, false, 0);
}

void publishLongLieState(const char* stateType, float elapsedSec) {
    char payload[200];
    snprintf(payload, sizeof(payload), "{\"id\":\"%s\",\"ts\":%lu,\"type\":\"%s\",\"elapsedSec\":%.1f}", DEVICE_ID, millis()/1000, stateType, elapsedSec);

    // Non-blocking QoS 0 publishing
    mqtt.publish(topicLongLie().c_str(), payload, false, 0);
}

void publishHeartbeat() {
    char payload[220];
    snprintf(payload, sizeof(payload), "{\"id\":\"%s\",\"ts\":%lu,\"type\":\"STATUS\",\"pitch\":%.1f,\"roll\":%.1f,\"pressure\":%.3f,\"armed\":%s,\"lat\":%.4f,\"lon\":%.4f}",
        DEVICE_ID, millis()/1000, currentPitch, currentRoll, history[(historyIdx - 1 + HIST_LEN) % HIST_LEN].pressure,
        longLieActive ? "true" : "false", currentLat, currentLon);

    // Non-retained status publish prevents stale state re-injection on reconnect
    mqtt.publish(topicStatus().c_str(), payload, false, 0);
}

void runRiskAssessment(float peakG, String direction, float dropCm) {
    float forceN = userWeightKg * peakG * 9.81f;
    const char* impactLevelName = "";
    int impactScore = getImpactScoreAndLevel(peakG, impactLevelName);
    int dirScore = 0; const char* injuryHotspot = ""; const char* secondaryHotspot = "";
    getDirectionDetails(direction, dirScore, injuryHotspot, secondaryHotspot);
    int ageScore = getAgeScore(userAgeYears);
    const char* bmiCategory = ""; float userBmi = calculateBMI(userWeightKg, userHeightCm);
    float bmiMod = getBmiModifier(userBmi, bmiCategory);

    float compositeScore = ((dirScore * 1.5f) + (impactScore * 2.5f) + (ageScore * 1.0f)) * bmiMod;
    if (compositeScore > 35.0f) compositeScore = 35.0f;
    const char* riskTier = "LOW";
    if (compositeScore >= 25.0f) riskTier = "CRITICAL";
    else if (compositeScore >= 18.0f) riskTier = "HIGH";
    else if (compositeScore >= 10.0f) riskTier = "MODERATE";

    Serial.println(F("\n╔════════════════════════════════════════════════════════════╗"));
    Serial.println(F("║      ELDERGUARD RESEARCH-INFORMED FALL REPORT MATRIX       ║"));
    Serial.println(F("╚════════════════════════════════════════════════════════════╝"));
    Serial.printf("  [Telemetry Data & Fall Dynamics]\n");
    Serial.printf("  - Vector Direction   : %s [Hotspot: %s]\n", direction.c_str(), injuryHotspot);
    Serial.printf("  - Peak Shock Metric  : %.2f g\n",    peakG);
    Serial.printf("  - Kinetic Energy Est : %.1f Newtons\n", forceN);
    Serial.printf("  - True Dynamic Drop  : %.1f cm\n",   dropCm);
    Serial.println(F("--------------------------------------------------------------"));
    Serial.printf("  >>> FINAL RISK SCORE : %.1f / 35.0 [%s RISK] <<<\n", compositeScore, riskTier);
    Serial.println(F("╚════════════════════════════════════════════════════════════╝"));

    if (mqtt.connected()) publishFallEvent(peakG, direction, dropCm, forceN, dirScore, injuryHotspot, secondaryHotspot, ageScore, userBmi, bmiCategory, bmiMod, compositeScore, riskTier);
}

// ============================================================================
// CORE 0 TASK: AI ASYNC HTTP INFERENCE (NON-BLOCKING & STATIC MEMORY)
// ============================================================================
void aiTaskCode(void * pvParameters) {
    for(;;) {
        if(ai_data_ready && WiFi.status() == WL_CONNECTED) {
            HTTPClient http;

            // Hard 1500ms socket timeout prevents stalled HTTP requests from locking Core 0
            http.setTimeout(1500);
            http.begin(serverName);
            http.addHeader("Content-Type", "application/json");

            // Re-use static JSON buffer to completely prevent heap fragmentation over time
            static DynamicJsonDocument reqDoc(8192);
            reqDoc.clear();
            reqDoc["device_id"] = DEVICE_ID;
            reqDoc["timestamp"] = millis();
            JsonArray samples = reqDoc.createNestedArray("samples");

            for(int i = 0; i < WINDOW_SIZE; i++){
                JsonObject s = samples.createNestedObject();
                s["ax"] = ai_send_buffer[i][0];
                s["ay"] = ai_send_buffer[i][1];
                s["az"] = ai_send_buffer[i][2];
                s["gx"] = ai_send_buffer[i][3];
                s["gy"] = ai_send_buffer[i][4];
                s["gz"] = ai_send_buffer[i][5];
                s["timestamp"] = ai_send_buffer[i][6];
            }

            String requestBody;
            serializeJson(reqDoc, requestBody);
            int httpResponseCode = http.POST(requestBody);

            if (httpResponseCode > 0) {
                String response = http.getString();
                DynamicJsonDocument resDoc(1024);
                DeserializationError error = deserializeJson(resDoc, response);

                if (!error && resDoc.containsKey("prediction")) {
                    const char* pred = resDoc["prediction"];

                    // Thread-safe copy into fixed memory buffer
                    snprintf(latest_prediction_buf, sizeof(latest_prediction_buf), "%s", pred);
                    new_prediction_ready = true;
                }
            }
            http.end();
            ai_data_ready = false; // Release buffer for next window
        }

        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    connectAll();
    mqtt.onMessage(onMqttMessage);

    Wire1.begin(SDA_BMP, SCL_BMP);
    bmp.begin_I2C(BMP388_ADDRESS, &Wire1);
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_7);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
    runWarmupAndSetup();

    Wire.begin(SDA_MPU, SCL_MPU);
    mpu.begin(0x68, &Wire);
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

    if (mqtt.connected()) publishProfileSnapshot();

    xTaskCreatePinnedToCore(
        aiTaskCode,
        "AI_Network_Task",
        10000,
        NULL,
        1,
        &aiTaskHandle,
        0
    );

    lastSampleMpuTime = millis();
    lastSampleBmpTime = millis();
    lastPrintTime     = millis();
    lastHeartbeatTime = millis();
}

void loop() {
    unsigned long now = millis();

    mqtt.loop();
    if (!mqtt.connected()) {
        Serial.println(F("[MQTT] Disconnected — reconnecting..."));
        connectAll();
    }

    // ========================================================================
    // 100% INDEPENDENT AI PREDICTION PUBLISHER
    // ========================================================================
    if (new_prediction_ready) {
        Serial.printf("[AI] Activity predicted: %s\n", latest_prediction_buf);
        if (mqtt.connected()) {
            char payload[150];
            snprintf(payload, sizeof(payload), "{\"id\":\"%s\",\"type\":\"ACTIVITY\",\"prediction\":\"%s\"}", DEVICE_ID, latest_prediction_buf);
            mqtt.publish(topicActivity().c_str(), payload, false, 0);
        }
        new_prediction_ready = false;
    }

    // 1. STRICT 50Hz MPU6050 SAMPLING
    if (now - lastSampleMpuTime >= SAMPLE_INTERVAL_MPU_MS) {
        lastSampleMpuTime = now;

        sensors_event_t a, g, temp;
        if (mpu.getEvent(&a, &g, &temp)) {
            float ax = a.acceleration.x / 9.81f;
            float ay = a.acceleration.y / 9.81f;
            float az = a.acceleration.z / 9.81f;
            float gx = g.gyro.x;
            float gy = g.gyro.y;
            float gz = g.gyro.z;

            Serial.printf("AI_SAMPLE -> ax: %.2f, ay: %.2f, az: %.2f, gx: %.2f, gy: %.2f, gz: %.2f, ts: %lu\n",
                          ax, ay, az, gx, gy, gz, now);

            window_data[sampleCount][0] = az;
            window_data[sampleCount][1] = ay;
            window_data[sampleCount][2] = ax;
            window_data[sampleCount][3] = gz;
            window_data[sampleCount][4] = gy;
            window_data[sampleCount][5] = gx;
            window_data[sampleCount][6] = now;
            sampleCount++;

            if(sampleCount == WINDOW_SIZE) {
                if (!ai_data_ready) {
                    memcpy(ai_send_buffer, window_data, sizeof(window_data));
                    ai_data_ready = true;
                } else {
                    Serial.println(F("[WARN] Network slow. Overwriting AI window."));
                }
                sampleCount = 0;
            }

            float total_g = sqrt(ax*ax + ay*ay + az*az);

            currentPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f / M_PI;
            currentRoll  = atan2(ay, az) * 180.0f / M_PI;

            if (total_g < 0.68f && total_g > 0.05f) { freefallWitnessed = true; lastFreefallTime = now; }
            if (ax == 0.00f && ay == 0.00f && az == 0.00f) { recoverMPU6050(); return; }

            if (total_g >= MPU_IMPACT_THRESHOLD_G) {
                bool validImpactSignature = (total_g >= 2.4f) || (total_g >= MPU_IMPACT_THRESHOLD_G && freefallWitnessed && (now - lastFreefallTime < 1200));

                if (validImpactSignature) {
                    String lockedDirection = calculateImpactDirection(ax, ay, az);
                    delay(250);

                    float latestP = readPressureHPA();
                    if (isnan(latestP)) latestP = history[(historyIdx - 1 + HIST_LEN) % HIST_LEN].pressure;
                    float baseHistoryP = standingReferenceP;
                    bool lookupSuccess = getStablePreImpactBaseline(now, baseHistoryP);
                    float dP_surge = lookupSuccess ? (latestP - baseHistoryP) : (latestP - standingReferenceP);
                    float validationDropCm = (dP_surge > 0) ? (dP_surge / hPa_per_cm) : 0.0f;

                    bool isRealisticFallHeight = (validationDropCm >= dH_min_cm) && (validationDropCm <= MAX_VALID_FALL_CM);
                    bool returnedToStanding = (fabs(currentPitch) < 15.0f && fabs(currentRoll) < 15.0f);

                    if (isRealisticFallHeight && !returnedToStanding) {
                        runRiskAssessment(total_g, lockedDirection, validationDropCm);
                        fallPreImpactBaselineP = lookupSuccess ? baseHistoryP : standingReferenceP;
                        fallFloorPressureP     = latestP;
                        longLieActive = true; longLieEscalated = false; longLieStartTime = millis(); recoveryStableSince = 0;

                        if (mqtt.connected()) publishLongLieState("LONGLIE_ARMED", 0.0f);

                        unsigned long clearTimer = millis();
                        while(millis() - clearTimer < 1000) {
                            if (mpu.getEvent(&a, &g, &temp)) {
                                currentPitch = atan2(-a.acceleration.x / 9.81f, sqrt((a.acceleration.y/9.81f)*(a.acceleration.y/9.81f) + (a.acceleration.z/9.81f)*(a.acceleration.z/9.81f))) * 180.0f / M_PI;
                            }
                            mqtt.loop(); delay(40);
                        }

                        if (mqtt.connected()) publishHeartbeat();
                    } else {
                        Serial.printf("[REJECTED] ADL/Jump Filtered. Delta: %.1fcm, StandingUp: %s\n",
                                      validationDropCm, returnedToStanding ? "YES" : "NO");
                    }
                    historyIdx = 0; historyCount = 0; medianIndex = 0; medianFilled = false; maIndex = 0; maFilled = false;
                    freefallWitnessed = false; lastSampleBmpTime = millis(); lastSampleMpuTime = millis();
                    return;
                }
            }
        }
    }

    // 2. BMP388 BAROMETER & LONG-LIE RECOVERY (WITH DESK-TEST FALLBACK)
    if (now - lastSampleBmpTime >= SAMPLE_INTERVAL_BMP_MS) {
        lastSampleBmpTime = now;
        float rawP = readPressureHPA();
        if (!isnan(rawP)) {
            float filteredP = computeMovingAverage(rawP);
            pushHistory(filteredP, now);

            if (longLieActive) {
                unsigned long elapsed = now - longLieStartTime;
                if (!longLieEscalated && elapsed >= LONG_LIE_THRESHOLD_MS) {
                    longLieEscalated = true;
                    Serial.println(F("\n=============================================================="));
                    Serial.println(F(" [LONG-LIE DETECTED] Wearer down for 30s. Alerting caregivers..."));
                    Serial.println(F("==============================================================\n"));
                    if (mqtt.connected()) publishLongLieState("LONGLIE_DETECTED", elapsed / 1000.0f);
                }
                float totalFallSpan = fallFloorPressureP - fallPreImpactBaselineP;
                float currentClimb  = fallFloorPressureP - filteredP;
                if (totalFallSpan > 0.01f) {
                    if (currentClimb < 0.0f) currentClimb = 0.0f;
                    if (currentClimb > totalFallSpan) currentClimb = totalFallSpan;
                }
                bool proportionalRecovery = (totalFallSpan > 0.01f) && ((currentClimb / totalFallSpan) >= 0.55f);
                bool absoluteWindow       = (fabs(filteredP - fallPreImpactBaselineP) <= (dP_min_hPa * 2.5f));

                // Sustained upright posture check (pitch/roll < 25 deg)
                bool isBodyUpright        = (abs(currentPitch) < 25.0f && abs(currentRoll) < 25.0f);

                // Desk-test fail-safe: If body is sustained upright for >3.0s, allow recovery even if altitude delta is small
                bool deskTestUprightFallback = isBodyUpright && (recoveryStableSince != 0) && (now - recoveryStableSince >= 3000);

                if ((proportionalRecovery || absoluteWindow || deskTestUprightFallback) && isBodyUpright) {
                    if (recoveryStableSince == 0) recoveryStableSince = now;
                    if (now - recoveryStableSince >= LONG_LIE_RECOVERY_SUSTAIN_MS) {
                        if (elapsed < LONG_LIE_THRESHOLD_MS) {
                            Serial.printf("\n[NO LONG LIE DETECTED] Wearer recovered within %.1f seconds. Fall cleared.\n\n", elapsed / 1000.0f);
                            if (mqtt.connected()) publishLongLieState("RECOVERED_NO_LONGLIE", elapsed / 1000.0f);
                        } else {
                            Serial.printf("[LONG-LIE RESOLVED] Wearer recovered after alert. Total time down: %.1f seconds.\n", elapsed / 1000.0f);
                            if (mqtt.connected()) publishLongLieState("LONGLIE_RESOLVED", elapsed / 1000.0f);
                        }
                        longLieActive = false; recoveryStableSince = 0;
                    }
                } else {
                    recoveryStableSince = 0;
                }
            }
        }
    }

    // 3. TELEMETRY PRINT ENGINE
    if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
        lastPrintTime = now;
        float lastKnownP = history[(historyIdx - 1 + HIST_LEN) % HIST_LEN].pressure;
        float baselineP = standingReferenceP;
        getStablePreImpactBaseline(now, baselineP);

        if (longLieActive) {
            float totalSpan = fallFloorPressureP - fallPreImpactBaselineP;
            float climb = fallFloorPressureP - lastKnownP;
            if (totalSpan > 0.01f) {
                if (climb < 0.0f) climb = 0.0f;
                if (climb > totalSpan) climb = totalSpan;
            }
            float pct = (totalSpan > 0.01f) ? (climb / totalSpan) * 100.0f : 0.0f;
            Serial.printf("[LONG-LIE ACTIVE] Elapsed: %.1fs | ClimbProgress: %.1f%% | Pitch: %.1f° | AirPressure: %.3f hPa\n",
                          (millis() - longLieStartTime) / 1000.0f, pct, currentPitch, lastKnownP);
        }
    }

    // 4. CLOUD HEARTBEAT
    if (now - lastHeartbeatTime >= HEARTBEAT_INTERVAL_MS) {
        lastHeartbeatTime = now;
        if (mqtt.connected()) publishHeartbeat();
    }
}
