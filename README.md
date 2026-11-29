# GatorGrasp
**CEN4907C CPE Senior Design Project — University of Florida**

**Team Members:**
- Murali Lingamsetty
- Chase Prasad
- Cher Huang
- Benjamin Smith
- Trevor Turnquist

---

## 1. Completed Work & Effort (M2: Design Prototype)
This design prototype demonstrates the end-to-end feasibility of the GatorGrasp prosthetic system, representing approximately **48 hours of effort per team member (~240 total person-hours)** tracked via time-stamped GitHub commits and design documentation:

- **Mechanical Assembly & Tendon Routing:** 3D-printed the adapted InMoov right-hand chassis (PLA/PETG), assembled all phalanges, and routed braided fishing-wire tendons to 5 forearm servos.
- **Synchronized Grasp Validation:** Calibrated tendon pre-tension and servo horn angles so a single shared PWM bus curls all five fingers simultaneously to grasp objects without line snapping or mechanical binding.
- **Embedded Sensing & BLE Telemetry (ESP32-S3):** Configured the Hosyond ESP32-S3 N16R8 (C++ / ESP-IDF) to sample analog envelope voltages from the MyoWare 2.0 sensor via ADC1 (`GPIO 7`), drive the shared PWM servo bus above a calibrated contraction threshold, and stream live telemetry over BLE 5.0.
- **Flutter Mobile App & Firebase Persistence:** Ported the companion app from React Native (`src_software/app(archived)/`) to Flutter (`src_software/app/`). Verified BLE pairing and live `EMG1 - GPIO 7` telemetry on a physical Android device, diagnostic servo actuation (`0°`, `90°`, `180°`), and Firebase profile/reading synchronization.

---

## 2. System Architecture

<img width="4379" height="3620" alt="MyoWare ESP32-S3 Control Architecture-2026-11-05-062710" src="https://github.com/user-attachments/assets/e6f08d61-b69d-4ddb-82ca-96b287f702af" />

- **Human Interface:** MyoWare 2.0 sEMG sensor + Link Shield sampling forearm muscle contractions.
- **Internal Systems:** Hosyond ESP32-S3 (ADC1 `GPIO 7` sampling, threshold evaluation, shared PWM output to 5 servos; migrating to PCA9685 I2C 6-channel driver and quantized Edge Impulse `int8` classifier in Phase 2).
- **External Interface:** Flutter mobile application (`src_software/app/`) communicating via BLE 5.0 (~10 kbps telemetry).
- **Persistent State:** Firebase database storing user authentication and EMG calibration readings via HTTPS REST.

---

## 3. Current Known Bugs & Limitations

### MyoWare / sEMG Sensor Issues
- **Low Resting-to-Flexed Voltage Delta:** Returned MyoWare analog readings exhibit a smaller voltage difference between resting and flexed forearm states than expected (~200 mV observed vs. ~1 V expected).
- **Cross-User Calibration Variance:** Further testing is required to determine whether baseline/flexed sEMG ranges are consistent enough across users or require per-user arm calibration profiles.
- **Grounding Sensitivity:** The MyoWare sensor is sensitive to grounding conditions and can produce noisy or offset signals if the user is not properly grounded (e.g., touching metal).
- **Debouncing vs. Reactivity Tradeoff:** High sensor sensitivity requires software filtering/debouncing, creating a tradeoff between smooth servo actuation and fast response latency.
- **Electrode Supply Constraint for Multi-Channel Testing:** Disposable surface electrodes (~$1/electrode, ~$12/day for a 4-sensor test session) currently limit frequent simultaneous 4-channel MyoWare testing.

### Mobile App & BLE Issues
- **Approximate Voltage Scaling:** Voltage values displayed in the Flutter app are an approximate conversion (raw ADC count scaled to ~3.1 V) rather than a calibrated multimeter-accurate voltage reading.
- **Unused BLE Calibration Characteristic:** The BLE calibration characteristic is defined but not yet integrated into an active end-to-end calibration workflow.
- **iOS Build Not Yet Available:** The Flutter app has been tested on Android, but has not yet been built for iOS (requires macOS with Xcode and an Apple Developer account).
- **Temporary Debug UI & Onboarding:** The app still displays development servo-angle test buttons (`0°`, `90°`, `180°`) and requires polished new/returning user authentication flows.

### Architecture & Hardware Limitations (Phase 2 Scope)
- **Single Shared PWM Bus:** All 5 servos currently share one PWM output, preventing independent finger articulation and wrist rotation until PCA9685 I2C integration.
- **Tethered Benchtop Power:** Currently powered via benchtop supply while sizing a high-drain 2S LiPo/Li-Ion battery pack, 10 A buck regulator (for up to 9 A peak servo stall loads), and USB-C BMS balance charging.
- **No Tactile Force Feedback:** No physical fingertip force sensors are installed; feedback is currently visual.
