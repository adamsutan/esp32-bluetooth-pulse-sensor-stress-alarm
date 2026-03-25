#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif

BluetoothSerial SerialBT;

int PulseSensorPurplePin = 36;
int LED13 = 2;

int Signal;

// --- Reworked detection variables ---
int rate[10];
unsigned long sampleCounter = 0;
unsigned long lastBeatTime = 0;
boolean Pulse = false;
boolean firstBeat = true;
boolean secondBeat = false;

int BPM = 0;
int IBI = 600;

// Dynamic thresholds — auto-calibrate to your finger pressure
int signalMax = 0;              // Peak of the wave (will be found automatically)
int signalMin = 4095;           // Trough of the wave (will be found automatically)
int dynamicThresh = 2048;       // Midpoint — recalculated each beat cycle
bool lookingForBeat = false;    // State: are we watching for a pulse dip?

// Saturation guard — if signal is consistently above this, finger is pressed too hard
const int SATURATION_LIMIT = 3800;
const int SIGNAL_FLOOR = 500;   // Below this = no finger at all

// Timing
unsigned long lastBPMUpdate = 0;
const int BPM_UPDATE_INTERVAL = 2000;
unsigned long lastAlertTime = 0;
const unsigned long ALERT_COOLDOWN = 10000;
int MIN_BPM_ALERT = 50;
int MAX_BPM_ALERT = 120;
bool alertSent = false;

// Calibration window — sample the signal for 2 seconds on startup
unsigned long calibrationStart = 0;
bool calibrated = false;
int calibSamples[100];
int calibIndex = 0;

void setup() {
  pinMode(LED13, OUTPUT);
  Serial.begin(9600);

  SerialBT.begin("ESP32_BPM_Monitor");
  Serial.println("ESP32 BPM Monitor - Calibrating...");
  SerialBT.println("ESP32 BPM Monitor Connected! Place finger gently on sensor.");

  calibrationStart = millis();
  lastBeatTime = millis();
  sampleCounter = millis();
}

void loop() {
  Signal = analogRead(PulseSensorPurplePin);
  sampleCounter += 2;
  unsigned long currentTime = millis();

  // === CALIBRATION PHASE (first 2 seconds) ===
  // Reads baseline signal so thresholds auto-adjust to your sensor
  if (!calibrated) {
    if (calibIndex < 100) {
      calibSamples[calibIndex++] = Signal;
    }
    if (currentTime - calibrationStart > 2000) {
      // Find min/max from calibration samples
      int cMin = 4095, cMax = 0;
      for (int i = 0; i < calibIndex; i++) {
        if (calibSamples[i] < cMin) cMin = calibSamples[i];
        if (calibSamples[i] > cMax) cMax = calibSamples[i];
      }
      // Set dynamic threshold at midpoint of observed range
      dynamicThresh = (cMin + cMax) / 2;
      signalMin = cMin;
      signalMax = cMax;
      calibrated = true;
      Serial.print("Calibrated! Min="); Serial.print(cMin);
      Serial.print(" Max="); Serial.print(cMax);
      Serial.print(" Thresh="); Serial.println(dynamicThresh);
      SerialBT.println("Calibrated! Place finger firmly and hold still.");
    }
    delay(2);
    return; // Skip detection during calibration
  }

  // === SATURATION CHECK ===
  // Finger pressed too hard — signal maxes out, can't detect beats
  if (Signal > SATURATION_LIMIT) {
    digitalWrite(LED13, LOW);
    Serial.println("PRESS LIGHTER - Signal saturated: " + String(Signal));
    delay(2);
    return;
  }

  // === NO FINGER CHECK ===
  if (Signal < SIGNAL_FLOOR) {
    digitalWrite(LED13, LOW);
    BPM = 0;
    Serial.println("No finger detected: " + String(Signal));
    delay(2);
    return;
  }

  // === DYNAMIC THRESHOLD UPDATE ===
  // Track the wave's peak and trough, recalibrate threshold each cycle
  int N = sampleCounter - lastBeatTime;

  if (Signal > signalMax) signalMax = Signal;
  if (Signal < signalMin) signalMin = Signal;

  // Every 1.5 seconds, recalculate threshold from observed range
  if (N > 1500) {
    int amplitude = signalMax - signalMin;
    if (amplitude > 100) { // Only update if signal has meaningful swing
      dynamicThresh = signalMin + (amplitude / 2);
    }
    signalMax = dynamicThresh; // Reset trackers
    signalMin = dynamicThresh;
  }

  // === BEAT DETECTION — watches for signal rising through threshold ===
  if (N > 300) {
    if ((Signal > dynamicThresh) && (Pulse == false) && (N > (IBI / 5) * 3)) {
      
      // Amplitude check — weak signal = no real pulse
      int amp = signalMax - signalMin;
      if (amp < 150) {
        delay(2);
        return;
      }

      Pulse = true;
      digitalWrite(LED13, HIGH);
      IBI = sampleCounter - lastBeatTime;
      lastBeatTime = sampleCounter;

      if (secondBeat) {
        secondBeat = false;
        for (int i = 0; i <= 9; i++) rate[i] = IBI;
      }

      if (firstBeat) {
        firstBeat = false;
        secondBeat = true;
        delay(2);
        return;
      }

      long runningTotal = 0;
      for (int i = 0; i <= 8; i++) {
        rate[i] = rate[i + 1];
        runningTotal += rate[i];
      }
      rate[9] = IBI;
      runningTotal += rate[9];
      runningTotal /= 10;
      BPM = 60000 / runningTotal;

      Serial.print("BPM: "); Serial.print(BPM);
      Serial.print(" | Signal: "); Serial.print(Signal);
      Serial.print(" | Thresh: "); Serial.print(dynamicThresh);
      Serial.print(" | Amp: "); Serial.println(signalMax - signalMin);
    }
  }

  if (Signal < dynamicThresh && Pulse == true) {
    digitalWrite(LED13, LOW);
    Pulse = false;
  }

  // Reset if no beat for 2.5 seconds
  if (N > 2500) {
    dynamicThresh = (signalMax + signalMin) / 2;
    lastBeatTime = sampleCounter;
    firstBeat = true;
    secondBeat = false;
    BPM = 0;
    Serial.println("No pulse - restarting detection. Raw signal: " + String(Signal));
    SerialBT.println("No pulse detected. Adjust finger position.");
  }

  // === ALERTS ===
  if (BPM > 0 && (currentTime - lastAlertTime > ALERT_COOLDOWN)) {
    String alertMessage = "";
    bool sendAlert = false;

    if (BPM < MIN_BPM_ALERT) {
      alertMessage = "LOW HEART RATE ALERT!\nBPM: " + String(BPM) + " (Normal: 60-100)\nConsider consulting a healthcare provider";
      sendAlert = true;
    } else if (BPM > MAX_BPM_ALERT) {
      alertMessage = "HIGH HEART RATE ALERT!\nBPM: " + String(BPM) + " (Normal: 60-100)\nTake deep breaths and rest";
      sendAlert = true;
    }

    if (sendAlert) {
      SerialBT.println(alertMessage);
      Serial.println("ALERT SENT: " + alertMessage);
      lastAlertTime = currentTime;
      alertSent = true;
    }
  }

  if (alertSent && BPM >= MIN_BPM_ALERT + 5 && BPM <= MAX_BPM_ALERT - 5) {
    SerialBT.println("Heart rate back to normal: " + String(BPM) + " BPM");
    alertSent = false;
  }

  if (currentTime - lastBPMUpdate > BPM_UPDATE_INTERVAL && BPM > 0) {
    SerialBT.println("Current BPM: " + String(BPM));
    lastBPMUpdate = currentTime;
  }

  delay(2);
}
