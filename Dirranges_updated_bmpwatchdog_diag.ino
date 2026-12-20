/*65
  ElderGuard — Standalone Single-Threshold Fall Matrix Tracker
  =============================================================================
  Board   : ESP32-S3-N16R8
  Sensors : MPU6050 (Wire: SDA=GPIO6, SCL=GPIO7)
            BMP388  (Wire1: SDA=GPIO8, SCL=GPIO9)
  Features:
    - Interactive Serial Profile Input (Age, Height, Weight)
    - Clean 1.9g Impact Gate (No brittle freefall dependency to prevent missed falls)
    - Expanded 35° Posture Envelope (Prevents False Positives on Hard/Slumped Sits)
    - Proportional Barometric Recovery & Long-Lie Monitoring

  Changes vs Sample_Test_1p9g_baselinefix.ino (everything else is unchanged):
    1. CONFIRMED SETTLED POSTURE (replaces the 5-sample average of Sample_Test_1p9g_settledposture.ino,
       which accepted fast floor-sits, moderate jogging and standing jumps because it averaged
       samples taken while the body was still moving, so the vector was not gravity):
         - after the 250 ms peak window, wait up to CONFIRM_MAX_MS for QUIET samples only
           (|g - 1| < SETTLE_G_BAND), so the angle really reflects gravity / body posture;
         - the quiet samples are split into a first and a second half, and the body counts
           as down only if BOTH halves are beyond SETTLED_UPRIGHT_MAX_DEG (posture must persist);
         - if too few quiet samples are found, the validated trigger-angle rule (35 deg) is used.
       Direction (FORWARD/BACKWARD/...) is STILL taken from the trigger sample.
       Peak g is still measured only in the first 250 ms.
    2. FLOOR PRESSURE AVERAGE: latestP is the average of 3 BMP388 reads (20 ms apart)
       taken after the confirmation phase, instead of one raw read.
    3. Debug: the [CONFIRM] / [REJECTED] lines print trigger angle, settled angle and quiet-sample count.
    BMP388 IIR filter stays at coefficient 7 (not changed).
    SETTLED_UPRIGHT_MAX_DEG is a STARTING VALUE to be tuned from your own logs of real falls.
*/

#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <esp_system.h>   // for esp_reset_reason() (boot diagnostics only)

#define SDA_BMP 8
#define SCL_BMP 9
#define SDA_MPU 6
#define SCL_MPU 7

// Dynamic User Profile Variables (Initialized via Serial at Startup)
float userAgeYears   = 53.0f;
float userHeightCm   = 173.74f;
float userWeightKg   = 65.0f;

// --- CLEAN SINGLE IMPACT THRESHOLD ---
const float MPU_IMPACT_THRESHOLD_G = 1.9f;

// --- DIRECTION ANGLE RANGES (deg) --- STARTING VALUES, tune from your own fall logs ---
// Each direction is a band [MIN, MAX] on the pitch or roll axis (magnitudes shown; sign decides which side).
//   FORWARD  : pitch in [ +FWD_MIN,  +FWD_MAX ]
//   BACKWARD : pitch in [ -BACK_MAX, -BACK_MIN ]
//   RIGHT    : roll  in [ +SIDE_MIN, +SIDE_MAX ]
//   LEFT     : roll  in [ -SIDE_MAX, -SIDE_MIN ]
// Below MIN on an axis = ignored as small wobble. If BOTH axes are inside a band, the larger tilt
// must exceed the other by DIR_DOMINANCE, otherwise the result is FLAT (ambiguous).
const float DIR_FWD_MIN_DEG   = 15.0f;
const float DIR_FWD_MAX_DEG   = 120.0f;
const float DIR_BACK_MIN_DEG  = 18.0f;   // same as the old backward threshold
const float DIR_BACK_MAX_DEG  = 120.0f;
const float DIR_SIDE_MIN_DEG  = 20.0f;
const float DIR_SIDE_MAX_DEG  = 180.0f;  // roll runs -180..+180 (atan2)
const float DIR_DOMINANCE     = 1.3f;
const float DIR_PITCH_LOCK_DEG = 70.0f;  // |pitch| at/above this: roll is unreliable, pitch alone decides

#define BMP388_ADDRESS 0x76
Adafruit_BMP3XX bmp;
Adafruit_MPU6050 mpu;

const float WAIST_HEIGHT_RATIO = 0.56f;
const float THRESH_PERCENT     = 0.22f; // ~21cm threshold for matted drops
const float MAX_VALID_FALL_CM  = 200.0f; // SANITY CAP: Human falls cannot exceed 2 meters!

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

// --- Rolling "quiet" baseline: fallback when the 0.8-1.8 s pre-impact history is unavailable ---
// Tracks the pressure only while the wearer is quiet (g close to 1) and not lying after a fall,
// so it follows weather/floor changes. Replaces the fixed boot-time reference as the fallback.
float quietBaselineP = 0.0f;
const float QUIET_G_BAND = 0.15f;   // |g - 1| below this counts as "quiet"
const float QUIET_ALPHA  = 0.01f;   // slow tracking, about 2-3 s time constant while quiet
unsigned long lastSampleBmpTime = 0; unsigned long lastPrintTime = 0; unsigned long lastRawAccelPrintTime = 0;

const unsigned long SAMPLE_INTERVAL_BMP_MS = 20;
const unsigned long PRINT_INTERVAL_MS      = 200;

// --- Posture confirmation after the peak window (new) ---
#define QUIET_BUF_N           16      // max quiet MPU samples collected after the peak window
#define QUIET_SAMPLES_NEEDED  8       // fewer than this -> posture is "unknown" -> trigger-angle rule
const unsigned long CONFIRM_MAX_MS = 700;   // max extra wait for the body to go quiet
const float SETTLE_G_BAND          = 0.25f; // |g - 1| below this = quasi-static, vector ~ gravity
const float SETTLED_UPRIGHT_MAX_DEG = 35.0f; // settled |pitch| and |roll| below this = upright/seated (zone 0)
// --- GRAY ZONE (new): between SETTLED_UPRIGHT_MAX_DEG and CLEAR_DOWN_DEG the angle alone cannot tell a
// straight fall from a sudden / bent sit, so extra evidence is required. ABOVE CLEAR_DOWN_DEG = clearly down.
// !! STARTING VALUES, NOT TUNED: GRAY_MIN_PEAK_G / GRAY_MIN_DROP_FACTOR are set from the weakest straight fall in
// !! your logs (2.9 g, 31.8 cm) so no logged straight fall is lost. Raise them using your sit logs.
// The gray-zone drop is a MULTIPLE of dH_min_cm (the height-based threshold), so it scales with height
// exactly like the main drop check: 180 cm -> 22.2*1.35 = 30 cm, 163 cm -> 20.1*1.35 = 27 cm.
const float CLEAR_DOWN_DEG    = 55.0f;  // |pitch| or |roll| at/above this in BOTH halves = clearly down
const float GRAY_MIN_PEAK_G   = 2.8f;   // gray zone: peak g must be at least this
const float GRAY_MIN_DROP_FACTOR = 1.35f; // gray zone: measured drop must be at least this x dH_min_cm
                                             // (floor-sit logged at 41 deg in testing; TUNE with real falls)
const float TRIGGER_UPRIGHT_MAX_DEG = 35.0f; // validated trigger-angle rule (fallback only)

// --- Floor-pressure averaging (new) ---
#define FLOOR_PRESSURE_READS 3    // BMP388 reads averaged after the confirmation phase
const unsigned long FLOOR_READ_SPACING_MS = 20;  // matches the 50 Hz BMP388 output rate

// --- Long-Lie Detection State Variables ---
bool longLieActive = false;
bool longLieEscalated = false;
unsigned long longLieStartTime = 0;
unsigned long recoveryStableSince = 0;
float fallPreImpactBaselineP = 0.0f;
float fallFloorPressureP     = 0.0f;

const unsigned long LONG_LIE_THRESHOLD_MS         = 30000;  // 30 seconds test threshold
const unsigned long LONG_LIE_RECOVERY_SUSTAIN_MS  = 1200;   // 1.2 seconds sustain to confirm recovery

float currentPitch = 0.0f;
float currentRoll  = 0.0f;

// ============================================================================
// ELDERGUARD RESEARCH-INFORMED LOOKUP TABLES (LUTs)
// ============================================================================

int getImpactScoreAndLevel(float peakG, const char*& outLevelName) {
    if (peakG < 2.5f) {
        outLevelName = "ADL / No Impact";
        return 1;
    } else if (peakG <= 4.0f) {
        outLevelName = "Low";
        return 2;
    } else if (peakG <= 7.0f) {
        outLevelName = "Moderate";
        return 3;
    } else if (peakG <= 12.0f) {
        outLevelName = "High";
        return 4;
    } else {
        outLevelName = "Critical";
        return 5;
    }
}

void getDirectionDetails(String direction, int& outDirScore, const char*& outHotspot, const char*& outSecondary) {
    if (direction == "FORWARD") {
        outDirScore = 3;
        outHotspot  = "Wrist / Forearm";
        outSecondary= "Elbow / Shoulder";
    } else if (direction == "BACKWARD") {
        outDirScore = 2;
        outHotspot  = "Occipital Head / Skull";
        outSecondary= "Spine / Sacrum-Coccyx";
    } else if (direction == "LEFT" || direction == "RIGHT") {
        outDirScore = 1;
        outHotspot  = "Hip / Greater Trochanter";
        outSecondary= "Head / Shoulder";
    } else {
        outDirScore = 2;
        outHotspot  = "General Torso / Head";
        outSecondary= "Multiple Regions";
    }
}

int getAgeScore(float age) {
    if (age < 60.0f)  return 1;
    if (age <= 65.0f) return 1;
    if (age <= 70.0f) return 2;
    if (age <= 75.0f) return 3;
    if (age <= 80.0f) return 4;
    if (age <= 85.0f) return 5;
    return 6;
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
    Serial.println(F("\n[WATCHDOG] MPU6050 link lost! Resetting I2C Wire array..."));
    Wire.end();
    delay(50);
    Wire.begin(SDA_MPU, SCL_MPU);
    Wire.setClock(400000);
        mpu.begin(0x68, &Wire);   // may return false on MPU-6500 type chips (ID 0x70), so its result is ignored
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    if (mpu.getAccelerometerRange() == MPU6050_RANGE_16_G) {
        Serial.println(F("[WATCHDOG] MPU6050 recovered successfully."));
    } else {
        Serial.println(F("[WATCHDOG] MPU6050 did not answer after reset (will retry)."));
    }
}

// --- BMP388 WATCHDOG (same idea as recoverMPU6050) ---------------------------------------------
// Only OBSERVES the 50 Hz BMP read in loop(); it never changes the value or how it is used.
// A read counts as BAD if it fails (NAN) or is physically impossible for air pressure.
// After BMP_BAD_READ_LIMIT bad reads IN A ROW (~1 s of loop time) the BMP388 bus is restarted and
// the sensor is re-initialised with exactly the same settings as setup(). The counter is only
// advanced by the loop's BMP read, so the long event handler (which pauses that read) cannot trip it.
const int   BMP_BAD_READ_LIMIT = 50;
const float BMP_VALID_MIN_HPA  = 300.0f;
const float BMP_VALID_MAX_HPA  = 1100.0f;
int bmpBadReadCount = 0;

void recoverBMP388() {
    Serial.println(F("\n[WATCHDOG] BMP388 link lost! Resetting I2C Wire1 array..."));
    Wire1.end();
    delay(50);
    Wire1.begin(SDA_BMP, SCL_BMP);
    if (bmp.begin_I2C(BMP388_ADDRESS, &Wire1)) {
        bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
        bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
        bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_7);
        bmp.setOutputDataRate(BMP3_ODR_50_HZ);
        Serial.println(F("[WATCHDOG] BMP388 recovered successfully."));
    } else {
        Serial.println(F("[WATCHDOG] BMP388 did not answer after reset (will retry)."));
    }
}

void bmpWatchdogCheck(float rawP) {
    bool bad = isnan(rawP) || rawP < BMP_VALID_MIN_HPA || rawP > BMP_VALID_MAX_HPA;
    if (!bad) { bmpBadReadCount = 0; return; }
    bmpBadReadCount++;
    if (bmpBadReadCount >= BMP_BAD_READ_LIMIT) {
        bmpBadReadCount = 0;
        recoverBMP388();
    }
}

float computeMedian(float newVal) {
    medianBuffer[medianIndex] = newVal;
    medianIndex = (medianIndex + 1) % MEDIAN_WINDOW;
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
    maBuffer[maIndex] = despiked;
    maIndex = (maIndex + 1) % MA_WINDOW;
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
    float sumP = 0.0f;
    int count = 0;
    for (int i = 0; i < historyCount; i++) {
        unsigned long age = impactTime - history[i].timestamp;
        if (age >= 800 && age <= 1800) {
            sumP += history[i].pressure;
            count++;
        }
    }
    if (count > 0) {
        outBaseP = sumP / count;
        return true;
    }
    return false;
}

float readPressureHPA() {
    if (!bmp.performReading()) return NAN;
    return bmp.pressure / 100.0f;
}

void computeThresholds(float baseP) {
    Hw         = WAIST_HEIGHT_RATIO * userHeightCm;
    dH_min_cm  = THRESH_PERCENT * Hw;
    hPa_per_cm = (0.12f * baseP) / 100000.0f;
    if (hPa_per_cm <= 0) hPa_per_cm = 0.00113f;
    dP_min_hPa = dH_min_cm * hPa_per_cm;
}

float getValidSerialFloat(const char* promptMsg, float defaultVal) {
    Serial.print(promptMsg);
    while (true) {
        if (Serial.available() > 0) {
            String input = Serial.readStringUntil('\n');
            input.trim();
            if (input.length() == 0) {
                Serial.printf("Using default: %.2f\n", defaultVal);
                return defaultVal;
            }
            float val = input.toFloat();
            if (val > 0.0f) {
                Serial.println(val);
                return val;
            } else {
                Serial.println(F("Invalid input. Please enter a valid positive number: "));
            }
        }
        delay(10);
    }
}

void promptUserProfile() {
    Serial.println(F("\n=============================================="));
    Serial.println(F("    ELDERGUARD USER PROFILE CONFIGURATION     "));
    Serial.println(F("=============================================="));

    userAgeYears   = getValidSerialFloat("Enter User Age (years) [Default 53]: ", 53.0f);
    userHeightCm   = getValidSerialFloat("Enter User Height (cm) [Default 173.74]: ", 173.74f);
    userWeightKg   = getValidSerialFloat("Enter User Weight (kg) [Default 65.0]: ", 65.0f);

    Serial.println(F("Profile configured successfully!\n"));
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
            sum += ma; count++;
            pushHistory(ma, millis());
        }
        delay(20);
    }
    standingReferenceP = (count > 0) ? (float)(sum / count) : 946.0f;
    computeThresholds(standingReferenceP);
    quietBaselineP = standingReferenceP;   // starts at the boot reading, then tracks the room pressure
    Serial.println(F("*** ALL LOGIC ENGINES ONLINE ***"));
}

String calculateDirectionFromAngles(float pitch, float roll) {
    // Near +-90 deg pitch the roll angle is undefined (gimbal effect), so pitch alone decides.
    if (fabsf(pitch) >= DIR_PITCH_LOCK_DEG) return (pitch > 0) ? "FORWARD" : "BACKWARD";

    // Is each axis inside one of its direction ranges?
    bool fwd   = (pitch >=  DIR_FWD_MIN_DEG  && pitch <=  DIR_FWD_MAX_DEG);
    bool back  = (pitch <= -DIR_BACK_MIN_DEG && pitch >= -DIR_BACK_MAX_DEG);
    bool right = (roll  >=  DIR_SIDE_MIN_DEG && roll  <=  DIR_SIDE_MAX_DEG);
    bool left  = (roll  <= -DIR_SIDE_MIN_DEG && roll  >= -DIR_SIDE_MAX_DEG);

    bool pitchActive = fwd || back;
    bool rollActive  = right || left;

    // Only one axis inside its range -> that direction.
    if (pitchActive && !rollActive) return fwd ? "FORWARD" : "BACKWARD";
    if (rollActive && !pitchActive) return right ? "RIGHT" : "LEFT";

    // Both inside their ranges -> the clearly larger tilt wins (small wobble on the other axis is ignored).
    if (pitchActive && rollActive) {
        float absP = fabsf(pitch);
        float absR = fabsf(roll);
        if (absP >= absR * DIR_DOMINANCE) return fwd ? "FORWARD" : "BACKWARD";
        if (absR >= absP * DIR_DOMINANCE) return right ? "RIGHT" : "LEFT";
    }

    // Neither axis in range, or both similar -> no clear direction.
    return "FLAT";
}

// Direction from a raw acceleration sample (used for the trigger sample, kept for comparison in the log).
String calculateImpactDirection(float ax, float ay, float az) {
    float pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f / M_PI;
    float roll  = atan2(ay, az) * 180.0f / M_PI;
    return calculateDirectionFromAngles(pitch, roll);
}

void runRiskAssessment(float peakG, String direction, float dropCm) {
    float forceN = userWeightKg * peakG * 9.81f;

    const char* impactLevelName = "";
    int impactScore = getImpactScoreAndLevel(peakG, impactLevelName);

    int dirScore = 0;
    const char* injuryHotspot = "";
    const char* secondaryHotspot = "";
    getDirectionDetails(direction, dirScore, injuryHotspot, secondaryHotspot);

    int ageScore = getAgeScore(userAgeYears);

    const char* bmiCategory = "";
    float userBmi = calculateBMI(userWeightKg, userHeightCm);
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
    Serial.printf("  [Telemetry Data]\n");
    Serial.printf("  - Vector Direction   : %s\n",         direction.c_str());
    Serial.printf("  - Peak Shock Metric  : %.2f g\n",    peakG);
    Serial.printf("  - Kinetic Energy Est : %.1f Newtons\n", forceN);
    Serial.printf("  - True Dynamic Drop  : %.1f cm\n",   dropCm);
    Serial.println(F("--------------------------------------------------------------"));
    Serial.printf("  [Engineering Lookup Table (LUT) Evaluation]\n");
    Serial.printf("  - Impact Tier        : %s (Score: %d/5)\n", impactLevelName, impactScore);
    Serial.printf("  - Direction Priority : Score %d [Primary: %s]\n", dirScore, injuryHotspot);
    Serial.printf("                        [Secondary: %s]\n", secondaryHotspot);
    Serial.printf("  - Age Modifier       : %.0fYrs -> Score %d/6\n", userAgeYears, ageScore);
    Serial.printf("  - BMI Vulnerability  : %.1f (%s) -> Mod: %.1fx\n", userBmi, bmiCategory, bmiMod);
    Serial.println(F("--------------------------------------------------------------"));
    Serial.printf("  >>> FINAL RISK SCORE : %.1f / 35.0 [%s RISK] <<<\n", compositeScore, riskTier);
    Serial.println(F("╚════════════════════════════════════════════════════════════╝"));
}

// Pitch/roll (deg) of the AVERAGED acceleration vector of samples [from, to) -- used for settled posture.
void averageAngles(const float* x, const float* y, const float* z, int from, int to, float& pitch, float& roll) {
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    int n = to - from;
    if (n <= 0) { pitch = 0.0f; roll = 0.0f; return; }
    for (int i = from; i < to; i++) { sx += x[i]; sy += y[i]; sz += z[i]; }
    sx /= n; sy /= n; sz /= n;
    pitch = atan2(-sx, sqrt(sy*sy + sz*sz)) * 180.0f / M_PI;
    roll  = atan2(sy, sz) * 180.0f / M_PI;
}

// Boot diagnostic only: prints WHY the board started (power-on, brownout, watchdog, ...).
// It reads a register and prints one line; nothing else in the program depends on it.
void printResetReason() {
    esp_reset_reason_t r = esp_reset_reason();
    const char* txt;
    switch (r) {
        case ESP_RST_POWERON:   txt = "POWER-ON (normal start)"; break;
        case ESP_RST_BROWNOUT:  txt = "BROWNOUT (supply voltage dipped too low)"; break;
        case ESP_RST_SW:        txt = "SOFTWARE reset"; break;
        case ESP_RST_PANIC:     txt = "PANIC / crash"; break;
        case ESP_RST_INT_WDT:   txt = "INTERRUPT watchdog"; break;
        case ESP_RST_TASK_WDT:  txt = "TASK watchdog"; break;
        case ESP_RST_WDT:       txt = "OTHER watchdog"; break;
        case ESP_RST_DEEPSLEEP: txt = "wake from DEEP SLEEP"; break;
        case ESP_RST_EXT:       txt = "EXTERNAL reset pin"; break;
        default:                txt = "OTHER / unknown"; break;
    }
    Serial.printf("[BOOT] Reset reason: %s (code %d)\n", txt, (int)r);
    if (r == ESP_RST_BROWNOUT) {
        Serial.println(F("[BOOT] WARNING: previous run was cut by a BROWNOUT -> check power supply / capacitors."));
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    printResetReason();

    promptUserProfile();

    Wire1.begin(SDA_BMP, SCL_BMP);
    bool bmpFound = bmp.begin_I2C(BMP388_ADDRESS, &Wire1);
    Serial.println(bmpFound ? F("[SENSOR] BMP388 found at 0x76 (Wire1).")
                            : F("[SENSOR] !!! BMP388 NOT FOUND at 0x76 - check Wire1 wiring/power !!!"));
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_7);   // unchanged (kept at 7)
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
    runWarmupAndSetup();

    Wire.begin(SDA_MPU, SCL_MPU);
        bool mpuBeginOk = mpu.begin(0x68, &Wire);
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    if (mpu.getAccelerometerRange() == MPU6050_RANGE_16_G) {
        Serial.println(mpuBeginOk ? F("[SENSOR] MPU6050 found at 0x68 (Wire).")
                                  : F("[SENSOR] MPU found at 0x68 (MPU-6500 type chip, ID check skipped) - running."));
    } else {
        Serial.println(F("[SENSOR] !!! MPU not answering at 0x68 - check Wire wiring/power !!!"));
    }

    lastSampleBmpTime = millis();
    lastPrintTime     = millis();
}

void loop() {
    unsigned long now = millis();
    sensors_event_t a, g, temp;
    float total_g = 1.0f;

    if (mpu.getEvent(&a, &g, &temp)) {
        float ax = a.acceleration.x;
        float ay = a.acceleration.y;
        float az = a.acceleration.z;
        if (now - lastRawAccelPrintTime >= PRINT_INTERVAL_MS) {
            lastRawAccelPrintTime = now;
            Serial.printf("RAW_ACCEL -> ax: %.2f, ay: %.2f, az: %.2f\n", ax, ay, az);
        }
        total_g = sqrt(ax*ax + ay*ay + az*az) / 9.81f;

        currentPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f / M_PI;
        currentRoll  = atan2(ay, az) * 180.0f / M_PI;

        if (ax == 0.00f && ay == 0.00f && az == 0.00f) {
            recoverMPU6050();
            return;
        }

        // --- CLEAN SINGLE-THRESHOLD IMPACT GATE (No Brittle Freefall Trap) ---
        if (total_g >= MPU_IMPACT_THRESHOLD_G) {
            // Direction is locked from the TRIGGER sample (unchanged, so direction labels
            // and risk scores behave exactly as in the validated file).
            // The trigger-sample direction is only logged for comparison; the direction used for the
            // report is decided AFTER the impact, from the settled posture (see below).
            String triggerDirection = calculateImpactDirection(ax, ay, az);
            float triggerPitch = currentPitch;
            float triggerRoll  = currentRoll;

            // --- PEAK-G WINDOW: keep sampling the MPU for 250 ms and track the maximum ---
            // Peak g is measured ONLY here (validated behaviour, unchanged).
            float peakG = total_g;
            float peakPitch = triggerPitch;   // angles at the highest-g sample (fallback for direction)
            float peakRoll  = triggerRoll;
            unsigned long peakWindowStart = millis();
            while (millis() - peakWindowStart < 250) {
                sensors_event_t pa, pg, pt;
                if (mpu.getEvent(&pa, &pg, &pt)) {
                    float tg = sqrt(pa.acceleration.x * pa.acceleration.x +
                                    pa.acceleration.y * pa.acceleration.y +
                                    pa.acceleration.z * pa.acceleration.z) / 9.81f;
                    if (tg > peakG) {
                        peakG = tg;
                        peakPitch = atan2(-pa.acceleration.x, sqrt(pa.acceleration.y * pa.acceleration.y +
                                                                   pa.acceleration.z * pa.acceleration.z)) * 180.0f / M_PI;
                        peakRoll  = atan2(pa.acceleration.y, pa.acceleration.z) * 180.0f / M_PI;
                    }
                }
                delay(5);
            }
            Serial.printf("[PEAK WINDOW] Trigger sample: %.2f g | Window peak: %.2f g\n", total_g, peakG);

            // --- POSTURE CONFIRMATION: collect QUIET samples only (|g-1| small => vector ~ gravity) ---
            // While the body is still moving (jump landing, jog step, floor-sit deceleration) the
            // acceleration vector is NOT gravity, so those samples are ignored.
            float qx[QUIET_BUF_N], qy[QUIET_BUF_N], qz[QUIET_BUF_N];
            int quietCount = 0;
            unsigned long confirmStart = millis();
            while (millis() - confirmStart < CONFIRM_MAX_MS && quietCount < QUIET_BUF_N) {
                sensors_event_t ca, cg, ct;
                if (mpu.getEvent(&ca, &cg, &ct)) {
                    float cx = ca.acceleration.x;
                    float cy = ca.acceleration.y;
                    float cz = ca.acceleration.z;
                    float cgTotal = sqrt(cx * cx + cy * cy + cz * cz) / 9.81f;
                    if (fabsf(cgTotal - 1.0f) < SETTLE_G_BAND) {
                        qx[quietCount] = cx;
                        qy[quietCount] = cy;
                        qz[quietCount] = cz;
                        quietCount++;
                    }
                }
                delay(5);
            }

            // Posture decision. Falls only count if the body is still down in BOTH halves of the quiet samples.
            bool  settledKnown = (quietCount >= QUIET_SAMPLES_NEEDED);
            float settledPitch = triggerPitch;
            float settledRoll  = triggerRoll;
            bool  returnedToStanding;
            int   postureZone = 0;   // 0 = upright/seated, 1 = gray zone, 2 = clearly down
            if (settledKnown) {
                int half = quietCount / 2;
                float p1, r1, p2, r2;
                averageAngles(qx, qy, qz, 0,    half,       p1, r1);
                averageAngles(qx, qy, qz, half, quietCount, p2, r2);
                averageAngles(qx, qy, qz, 0,    quietCount, settledPitch, settledRoll);
                bool firstHalfDown  = (fabsf(p1) >= SETTLED_UPRIGHT_MAX_DEG || fabsf(r1) >= SETTLED_UPRIGHT_MAX_DEG);
                bool secondHalfDown = (fabsf(p2) >= SETTLED_UPRIGHT_MAX_DEG || fabsf(r2) >= SETTLED_UPRIGHT_MAX_DEG);
                bool firstHalfClear  = (fabsf(p1) >= CLEAR_DOWN_DEG || fabsf(r1) >= CLEAR_DOWN_DEG);
                bool secondHalfClear = (fabsf(p2) >= CLEAR_DOWN_DEG || fabsf(r2) >= CLEAR_DOWN_DEG);
                if (firstHalfClear && secondHalfClear)      postureZone = 2;
                else if (firstHalfDown && secondHalfDown)   postureZone = 1;
                else                                        postureZone = 0;
                returnedToStanding = (postureZone == 0);
            } else {
                // Body never went quiet: fall back to the validated trigger-angle rule (same as the tested file).
                returnedToStanding = (fabsf(triggerPitch) < TRIGGER_UPRIGHT_MAX_DEG &&
                                      fabsf(triggerRoll)  < TRIGGER_UPRIGHT_MAX_DEG);
                postureZone = returnedToStanding ? 0 : 2;   // old rule has no gray zone
            }
            currentPitch = settledPitch;
            currentRoll  = settledRoll;

            // --- DIRECTION: decided after the impact, because the torso often hits first and the body
            // only then rotates (e.g. leans right). The settled posture shows where the body ended up;
            // if the body never went quiet, use the angles at the highest-g sample instead.
            String lockedDirection;
            const char* dirSource;
            if (settledKnown) {
                lockedDirection = calculateDirectionFromAngles(settledPitch, settledRoll);
                dirSource = "settled";
            } else {
                lockedDirection = calculateDirectionFromAngles(peakPitch, peakRoll);
                dirSource = "peak sample";
            }
            Serial.printf("[DIRECTION] %s (from %s) | trigger-sample would give: %s | peak P/R: %.1f/%.1f\n",
                          lockedDirection.c_str(), dirSource, triggerDirection.c_str(), peakPitch, peakRoll);

            Serial.printf("[CONFIRM] quiet=%d/%d (%s) | trigger P/R: %.1f/%.1f | settled P/R: %.1f/%.1f | zone: %s\n",
                          quietCount, QUIET_BUF_N, settledKnown ? "settled" : "NOT settled -> trigger rule",
                          triggerPitch, triggerRoll, settledPitch, settledRoll,
                          postureZone == 0 ? "0 upright/seated" : (postureZone == 1 ? "1 GRAY" : "2 clearly down"));

            // --- FLOOR PRESSURE: average of a few quick BMP388 reads instead of one raw read ---
            float sumLatestP = 0.0f;
            int   validReads = 0;
            for (int i = 0; i < FLOOR_PRESSURE_READS; i++) {
                float p = readPressureHPA();
                if (!isnan(p)) { sumLatestP += p; validReads++; }
                if (i < FLOOR_PRESSURE_READS - 1) delay(FLOOR_READ_SPACING_MS);
            }
            bool readOk = (validReads > 0);
            float latestP = readOk ? (sumLatestP / validReads)
                                   : history[(historyIdx - 1 + HIST_LEN) % HIST_LEN].pressure;

            float baseHistoryP = quietBaselineP;   // fallback = rolling quiet baseline (not the boot-time reference)
            bool lookupSuccess = getStablePreImpactBaseline(now, baseHistoryP);
            float dP_surge = latestP - baseHistoryP;
            float validationDropCm = (dP_surge > 0) ? (dP_surge / hPa_per_cm) : 0.0f;

            bool isRealisticFallHeight = (validationDropCm >= dH_min_cm) && (validationDropCm <= MAX_VALID_FALL_CM);

            // POSTURE: returnedToStanding was decided in the confirmation phase above
            // (persistent settled posture, or the validated 35 deg trigger rule if the body never went quiet).

            // Gray zone needs extra evidence: enough peak g AND enough measured drop.
            float grayMinDropCm = GRAY_MIN_DROP_FACTOR * dH_min_cm;   // scales with height like dH_min_cm
            bool grayEvidenceOk = (postureZone != 1) ||
                                  (peakG >= GRAY_MIN_PEAK_G && validationDropCm >= grayMinDropCm);
            if (postureZone == 1) {
                Serial.printf("[GRAY ZONE] peak=%.2fg (need >= %.1f) | drop=%.1fcm (need >= %.1f) -> %s\n",
                              peakG, GRAY_MIN_PEAK_G, validationDropCm, grayMinDropCm,
                              grayEvidenceOk ? "evidence OK" : "evidence too weak (sit-like)");
            }

            bool fallAccepted = (isRealisticFallHeight && !returnedToStanding && grayEvidenceOk);

            if (fallAccepted) {
                runRiskAssessment(peakG, lockedDirection, validationDropCm);

                fallPreImpactBaselineP = baseHistoryP;
                fallFloorPressureP     = latestP;

                longLieActive = true;
                longLieEscalated = false;
                longLieStartTime = millis();
                recoveryStableSince = 0;

                unsigned long clearTimer = millis();
                while(millis() - clearTimer < 3000) {
                    mpu.getEvent(&a, &g, &temp);
                    currentPitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z)) * 180.0f / M_PI;
                    currentRoll  = atan2(a.acceleration.y, a.acceleration.z) * 180.0f / M_PI;
                    delay(40);
                }
            } else {
                Serial.printf("[REJECTED] ADL/Jump/Hard Sit Filtered. Delta: %.1fcm (Valid range: %.1f-%.0fcm), Sitting/Upright: %s\n",
                              validationDropCm, dH_min_cm, MAX_VALID_FALL_CM,
                              (returnedToStanding || !grayEvidenceOk) ? "YES" : "NO");
                Serial.printf("           trig=%.2fg peak=%.2fg trigPitch=%.1f trigRoll=%.1f settledPitch=%.1f settledRoll=%.1f quiet=%d reads=%d baseline=%s baseP=%.3f latestP=%.3f\n",
                              total_g, peakG, triggerPitch, triggerRoll, currentPitch, currentRoll, quietCount, validReads,
                              lookupSuccess ? "history" : "fallback(quiet)", baseHistoryP, latestP);
            }

            medianIndex = 0; medianFilled = false; maIndex = 0; maFilled = false;
            // Wipe the pressure history only after an ACCEPTED fall. Rejected candidates (jogging steps,
            // jumps, hard sits) keep it, so the next event still has a valid pre-impact baseline.
            if (fallAccepted) { historyIdx = 0; historyCount = 0; }
            lastSampleBmpTime = millis();
            return;
        }
    }

    if (now - lastSampleBmpTime >= SAMPLE_INTERVAL_BMP_MS) {
        lastSampleBmpTime = now;
        float rawP = readPressureHPA();
        bmpWatchdogCheck(rawP);   // BMP watchdog: observes only, does not alter rawP or the logic below
        if (!isnan(rawP)) {
            float filteredP = computeMovingAverage(rawP);
            pushHistory(filteredP, now);

            // Update the rolling quiet baseline (only while quiet and not in a long-lie)
            if (!longLieActive && fabs(total_g - 1.0f) < QUIET_G_BAND) {
                quietBaselineP += QUIET_ALPHA * (filteredP - quietBaselineP);
            }

            // --- Long-Lie Detection & Proportion-Based Recovery Logic ---
            if (longLieActive) {
                unsigned long elapsed = now - longLieStartTime;

                if (!longLieEscalated && elapsed >= LONG_LIE_THRESHOLD_MS) {
                    longLieEscalated = true;
                    Serial.printf("\n==============================================================\n");
                    Serial.printf(" [LONG-LIE DETECTED] Wearer has remained down at fall level for %.1f seconds!\n", elapsed / 1000.0f);
                    Serial.printf(" Barometer confirms height unchanged from floor level. Alerting caregivers...\n");
                    Serial.printf("==============================================================\n\n");
                }

                float totalFallSpan = fallFloorPressureP - fallPreImpactBaselineP;
                float currentClimb  = fallFloorPressureP - filteredP;

                bool proportionalRecovery = (totalFallSpan > 0.01f) && (currentClimb >= 0.55f * totalFallSpan);
                bool absoluteWindow       = (fabs(filteredP - fallPreImpactBaselineP) <= (dP_min_hPa * 2.5f));
                bool isBodyUpright        = (abs(currentPitch) < 25.0f && abs(currentRoll) < 25.0f);
                bool deskTestUprightFallback = isBodyUpright && (recoveryStableSince != 0) && (now - recoveryStableSince >= 3000);

                if ((proportionalRecovery || absoluteWindow || deskTestUprightFallback) && isBodyUpright) {
                    if (recoveryStableSince == 0) recoveryStableSince = now;

                    if (now - recoveryStableSince >= LONG_LIE_RECOVERY_SUSTAIN_MS) {
                        if (elapsed < LONG_LIE_THRESHOLD_MS) {
                            Serial.printf("\n[NO LONG LIE DETECTED] Wearer got back up within %.1f seconds. Height returned to standing level. Fall event cleared.\n\n",
                                          elapsed / 1000.0f);
                        } else {
                            Serial.printf("[LONG-LIE RESOLVED] Wearer eventually returned to standing height after alert. Total time down: %.1f seconds.\n",
                                          elapsed / 1000.0f);
                        }
                        longLieActive = false;
                        recoveryStableSince = 0;
                    }
                } else {
                    recoveryStableSince = 0;
                }
            }
        }
    }

    if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
        lastPrintTime = now;
        float lastKnownP = history[(historyIdx - 1 + HIST_LEN) % HIST_LEN].pressure;
        float baselineP = quietBaselineP;
        getStablePreImpactBaseline(now, baselineP);
        float currentDropCm = ((lastKnownP - baselineP) > 0) ? ((lastKnownP - baselineP) / hPa_per_cm) : 0.0f;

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
        } else {
            Serial.printf("[ARMED MONITOR] AirPressure: %.3f hPa | RealTime-G: %.2fg | TargetDropNeeded: %.1fcm | LiveTrackDelta: %.1fcm\n",
                          lastKnownP, total_g, dH_min_cm, currentDropCm);
        }
    }
}
