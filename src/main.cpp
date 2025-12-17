#include <Arduino.h>
#include <I2S.h>
#include <ArduinoFFT.h>

// =====================================
// FFT configuration
// =====================================

constexpr uint16_t SAMPLES = 256;        // FFT size (power of 2)
constexpr double   FS      = 16000.0;    // Sample rate (Hz)

// FFT buffers
double vReal[SAMPLES];
double vImag[SAMPLES];

ArduinoFFT<double> FFT(vReal, vImag, SAMPLES, FS);

// Frequency band where the crash + overtones live
// Adjust once you’ve confirmed the spectrum on the device
constexpr double F_MIN = 1800.0;         // Hz
constexpr double F_MAX = 4000.0;         // Hz

// Output pin that signals "stepper blocked"
constexpr int BLOCKED_OUT_PIN = D1;      // change if needed

// =====================================
// Detector parameters
// =====================================

// Baseline tracking for drifting background level
constexpr double BASE_ALPHA         = 0.01;   // 0…1; smaller = slower baseline update

// Derivative smoothing
constexpr double DERIV_ALPHA        = 0.3;

// How far above baseline we care (in normalized units)
constexpr double MARGIN_NORM        = 0.5;    // feature must be > 1.5×baseline to start integrating

// Leaky integrator (“how long has it been loud?”)
constexpr double SCORE_DECAY        = 0.9;    // memory of past loudness
constexpr double INTEGRATION_GAIN   = 0.5;

// Crash thresholds on the integrator
constexpr double SCORE_ON_WEAK      = 1.0;    // normal “on” threshold (with derivative check)
constexpr double SCORE_ON_STRONG    = 3.0;    // strong “on” threshold (ignores derivative)
constexpr double SCORE_OFF          = 0.5;    // off threshold with hysteresis

// Derivative thresholds
constexpr double DERIV_LOW_THRESH   = 0.6;    // must be below this (relatively flat) for weak crash
constexpr double DERIV_HIGH_THRESH  = 2.0;    // above this we consider it “nervous” again → reset

// Very loud, short events (claps, knocks) should not trigger a crash
constexpr double ARTIFACT_NORM      = 20.0;   // normalized feature above this is treated as artifact

// =====================================
// CrashDetector
// =====================================

struct CrashDetector {
    double baseline    = 0.0;
    double prevFeat    = 0.0;
    double emaDeriv    = 0.0;
    double score       = 0.0;
    double lastNorm    = 1.0;
    double lastDNorm   = 0.0;
    bool   hasBaseline = false;
    bool   stateCrash  = false;

    bool update(double feat) {
        // Initialize baseline first time
        if (!hasBaseline) {
            baseline    = (feat > 1e-6) ? feat : 1e-6;
            prevFeat    = feat;
            emaDeriv    = 0.0;
            score       = 0.0;
            lastNorm    = 1.0;
            lastDNorm   = 0.0;
            hasBaseline = true;
            return false;
        }

        double denom    = (baseline > 1e-6) ? baseline : 1e-6;
        double featNorm = feat / denom;
        double dFeatNorm = fabs(feat - prevFeat) / denom;
        prevFeat = feat;

        // smoothed derivative (variance proxy)
        emaDeriv = (1.0 - DERIV_ALPHA) * emaDeriv + DERIV_ALPHA * dFeatNorm;

        // Adapt baseline only when not obviously in crash region
        if (!stateCrash && featNorm < (1.0 + 3.0 * MARGIN_NORM)) {
            baseline = (1.0 - BASE_ALPHA) * baseline + BASE_ALPHA * feat;
            denom    = (baseline > 1e-6) ? baseline : 1e-6;
            featNorm = feat / denom;
        }

        // Treat extremely loud, short events as artifacts
        if (featNorm > ARTIFACT_NORM) {
            if (!stateCrash) {
                // only damp score if we are NOT already in a crash
                score *= 0.2;
            }
            lastNorm  = featNorm;
            lastDNorm = dFeatNorm;
            return stateCrash;
        }

        // Surplus above baseline+margin drives the integrator
        double surplus = featNorm - (1.0 + MARGIN_NORM);
        if (surplus < 0.0) surplus = 0.0;

        score = score * SCORE_DECAY + surplus * INTEGRATION_GAIN;

        // Determine crash state
        if (!stateCrash) {
            bool enterCrash = false;

            // Normal entry: sustained loud + relatively flat (low derivative)
            if (score > SCORE_ON_WEAK && emaDeriv < DERIV_LOW_THRESH) {
                enterCrash = true;
            }

            // Strong entry: very high score ⇒ derivative ignored
            if (score > SCORE_ON_STRONG) {
                enterCrash = true;
            }

            if (enterCrash) {
                stateCrash = true;
            }
        } else {
            // Leaving crash: energy dropped OR derivative became large again
            if (score < SCORE_OFF || emaDeriv > DERIV_HIGH_THRESH) {
                stateCrash = false;
            }
        }

        lastNorm  = featNorm;
        lastDNorm = dFeatNorm;
        return stateCrash;
    }
};

CrashDetector detector;

// =====================================
// Compute band RMS feature from FFT
// =====================================

double computeBandFeature() {
    double sumE = 0.0;
    int count   = 0;

    // vReal[i] contains magnitude after FFT.complexToMagnitude()
    for (uint16_t i = 1; i < SAMPLES / 2; ++i) {
        double freq = (FS * i) / SAMPLES;
        if (freq >= F_MIN && freq <= F_MAX) {
            double m = vReal[i];
            sumE += m * m;
            ++count;
        }
    }

    if (count == 0) return 0.0;
    return sqrt(sumE / static_cast<double>(count));  // RMS magnitude
}

// =====================================
// Arduino setup / loop
// =====================================

void setup() {
    Serial.begin(115200);
    while (!Serial) {
        delay(10);
    }

    pinMode(BLOCKED_OUT_PIN, OUTPUT);
    digitalWrite(BLOCKED_OUT_PIN, LOW);

    // XIAO ESP32S3 Sense PDM mic pins (from Seeed wiki)
    // BCLK: 42, DATA: 41 (the others unused)
    I2S.setAllPins(-1, 42, 41, -1, -1);

    if (!I2S.begin(PDM_MONO_MODE, static_cast<uint32_t>(FS), 16)) {
        Serial.println("I2S init failed");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("Stepper crash detector (FFT band + integrator) started");
}

void loop() {
    // 1. Collect one FFT frame
    uint16_t n = 0;
    while (n < SAMPLES) {
        int32_t sample = I2S.read();  // blocking
        if (sample && sample != -1 && sample != 1) {
            vReal[n] = static_cast<double>(sample);
            vImag[n] = 0.0;
            ++n;
        }
    }

    // 2. FFT
    FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.compute(FFT_FORWARD);
    FFT.complexToMagnitude();

    // 3. Feature + detection
    double feat  = computeBandFeature();
    bool   crash = detector.update(feat);

    digitalWrite(BLOCKED_OUT_PIN, crash ? HIGH : LOW);

    // 4. Debug output (same format as your logs)
    Serial.print("feat=");
    Serial.print(feat, 1);
    Serial.print("  base=");
    Serial.print(detector.baseline, 1);
    Serial.print("  norm=");
    Serial.print(detector.lastNorm, 2);
    Serial.print("  dNorm=");
    Serial.print(detector.lastDNorm, 2);
    Serial.print("  dEma=");
    Serial.print(detector.emaDeriv, 2);
    Serial.print("  score=");
    Serial.print(detector.score, 2);
    Serial.print("  crash=");
    Serial.println(crash ? 1 : 0);
}
