#pragma once

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

constexpr uint8_t CHANNEL_COUNT = 8;
constexpr uint8_t LEG_COUNT = 4;
constexpr int MIN_PULSE_US = 1000;
constexpr int MAX_PULSE_US = 2000;
constexpr int CENTER_PULSE_US = 1500;
constexpr const char* LEG_NAMES[] = {"FL", "FR", "RL", "RR"};
constexpr const char* JOINT_NAMES[] = {
  "FLY", "FLP", "FRY", "FRP", "RLY", "RLP", "RRY", "RRP"
};
// Top of the wiring drawing is the front. Each row is yaw (body), pitch (foot).
constexpr uint8_t JOINT_SERVOS[LEG_COUNT][2] = {{4, 3}, {6, 5}, {1, 2}, {8, 7}};

constexpr uint8_t yawServo(uint8_t leg) { return JOINT_SERVOS[leg][0]; }
constexpr uint8_t pitchServo(uint8_t leg) { return JOINT_SERVOS[leg][1]; }
constexpr uint8_t channelForServo(uint8_t servo) { return servo - 1; }
constexpr uint8_t DANCE_SUPPORT_SERVO = yawServo(3);  // Right rear yaw, Servo 8.
struct StandJoint {
  uint8_t servo;
  uint8_t liftPercent;
};
constexpr uint16_t STAND_PHASE_INTERVAL_MS = 140;
constexpr uint16_t STAND_REAR_SETTLE_MS = 340;
struct StandPhase {
  StandJoint joints[2];
  const char* label;
  uint16_t settleMs = STAND_PHASE_INTERVAL_MS;
};
constexpr uint8_t STAND_CROUCH = 22;
constexpr StandPhase STAND_PHASES[] = {
  {{{yawServo(0), 0}, {yawServo(1), 0}}, "Set front stand yaw"},
  {{{yawServo(2), 0}, {yawServo(3), 0}}, "Set rear stand yaw"},
  {{{pitchServo(0), STAND_CROUCH}, {pitchServo(1), 0}}, "Crouch front left"},
  {{{pitchServo(3), 0}, {}}, "Raise rear right", STAND_REAR_SETTLE_MS},
  {{{pitchServo(0), 0}, {pitchServo(1), STAND_CROUCH}}, "Crouch front right"},
  {{{pitchServo(2), 0}, {}}, "Raise rear left", STAND_REAR_SETTLE_MS},
  {{{pitchServo(1), 0}, {}}, "Level the stance"}
};
constexpr uint8_t STAND_PHASE_COUNT = sizeof(STAND_PHASES) / sizeof(STAND_PHASES[0]);

inline uint8_t roleForServo(uint8_t servo) {
  for (uint8_t leg = 0; leg < LEG_COUNT; ++leg) {
    if (yawServo(leg) == servo) return 2 * leg;
    if (pitchServo(leg) == servo) return 2 * leg + 1;
  }
  return CHANNEL_COUNT;
}

struct JointCalibration {
  uint16_t minimum;
  uint16_t standing;
  uint16_t maximum;
  uint16_t target;
  uint8_t role;  // Leg index * 2. Even = yaw; odd = pitch.
  uint8_t reserved;
};

inline bool parseNumber(const char* text, int low, int high, int& value) {
  if (!text || !*text) return false;
  char* end = nullptr;
  const long parsed = strtol(text, &end, 10);
  if (*end || parsed < low || parsed > high) return false;
  value = static_cast<int>(parsed);
  return true;
}

inline bool calibrationValid(const JointCalibration& joint) {
  if (joint.role >= CHANNEL_COUNT || joint.minimum < MIN_PULSE_US ||
      joint.maximum > MAX_PULSE_US || joint.standing <= joint.minimum ||
      joint.standing >= joint.maximum || joint.target < joint.minimum ||
      joint.target > joint.maximum || joint.target == joint.standing) return false;

  return true;
}

class ServoOutputs {
 public:
  bool begin() {
    if (ready_) return true;
    if (!Wire.begin(21, 22, 100000)) return false;
    Wire.setTimeOut(20);

    // Clear previous servo signals before changing the PCA9685 clock after an ESP32 reset.
    if (!offIndividually() || !driver_.begin()) return false;
    driver_.setPWMFreq(FREQUENCY);
    Wire.beginTransmission(ADDRESS);
    Wire.write(PCA9685_MODE2);
    Wire.write(MODE2_OUTDRV);
    ready_ = Wire.endTransmission() == 0 && off();
    return ready_;
  }

  bool single(uint8_t channel, int pulse) {
    if (!ready_) return false;
    ready_ = driver_.setPWM(channel, 0, pulse ? ticks(pulse) : FULL_OFF) == 0;
    return ready_;
  }

  bool pose(const uint16_t (&pulses)[CHANNEL_COUNT]) {
    if (!ready_) return false;
    uint16_t widths[CHANNEL_COUNT];
    for (uint8_t channel = 0; channel < CHANNEL_COUNT; ++channel) {
      widths[channel] = pulses[channel] ? ticks(pulses[channel]) : FULL_OFF;
    }
    ready_ = writeAll(widths);
    return ready_;
  }

  bool stop() {
    if (!ready_) return offIndividually();
    const bool stopped = off();
    if (!stopped) ready_ = false;
    return stopped;
  }

 private:
  static constexpr uint8_t ADDRESS = 0x40;
  static constexpr uint32_t FREQUENCY = 50;
  static constexpr uint16_t FULL_OFF = 4096;

  Adafruit_PWMServoDriver driver_{ADDRESS, Wire};
  bool ready_ = false;

  static uint16_t ticks(int pulse) {
    return (uint32_t(pulse) * FREQUENCY * 4096 + 500000) / 1000000;
  }

  bool writeAll(const uint16_t (&widths)[CHANNEL_COUNT]) {
    // MODE2 latches the eight channel writes together on the I2C STOP condition.
    uint8_t packet[1 + 4 * CHANNEL_COUNT] = {PCA9685_LED0_ON_L};
    for (uint8_t channel = 0; channel < CHANNEL_COUNT; ++channel) {
      packet[3 + 4 * channel] = static_cast<uint8_t>(widths[channel]);
      packet[4 + 4 * channel] = static_cast<uint8_t>(widths[channel] >> 8);
    }
    Wire.beginTransmission(ADDRESS);
    const size_t written = Wire.write(packet, sizeof(packet));
    const uint8_t result = Wire.endTransmission();
    return written == sizeof(packet) && result == 0;
  }

  bool off() {
    uint16_t widths[CHANNEL_COUNT];
    for (auto& width : widths) width = FULL_OFF;
    return writeAll(widths) || offIndividually();
  }

  bool offIndividually() {
    bool ok = true;
    for (uint8_t channel = 0; channel < CHANNEL_COUNT; ++channel) {
      Wire.beginTransmission(ADDRESS);
      Wire.write(static_cast<uint8_t>(PCA9685_LED0_ON_L + 4 * channel + 3));
      Wire.write(static_cast<uint8_t>(FULL_OFF >> 8));
      if (Wire.endTransmission() != 0) ok = false;
    }
    return ok;
  }
};

class Calibration {
 public:
  enum class SaveResult { Saved, Invalid, StorageError };
  explicit Calibration(ServoOutputs& outputs) : outputs_(outputs) {}

  void begin(bool readOnly = false) {
    storageReady_ = prefs_.begin("pawbo-v2", readOnly);
    if (!storageReady_) return;
    const uint16_t storedInvert = prefs_.getUShort("invert", 0x100);
    if (storedInvert <= 0xFF) invertMask_ = storedInvert;
    danceSupportPulse_ = prefs_.getUShort("dance-rr-yaw", 0);
    const uint16_t idleConfig = prefs_.getUShort("idle-config", 0);
    const int storedDelay = idleConfig >> 8;
    idleReleaseEnabled_ = prefs_.getUShort("idle-release", 1) != 0;
    if (validLyingReleaseSeconds(storedDelay)) {
      idleReleaseEnabled_ = (idleConfig & 1) != 0;
      lyingReleaseSeconds_ = storedDelay;
    }
    for (uint8_t channel = 0; channel < CHANNEL_COUNT; ++channel) {
      char key[] = "ch0";
      key[2] += channel;
      JointCalibration joint{};
      if (prefs_.getBytesLength(key) == sizeof(joint) &&
          prefs_.getBytes(key, &joint, sizeof(joint)) == sizeof(joint) &&
          calibrationValid(joint) && joint.role == roleForServo(channel + 1)) {
        joints_[channel] = joint;
      }
    }
  }

  const JointCalibration& jointForServo(uint8_t servo) const {
    return joints_[channelForServo(servo)];
  }

  bool complete() const {
    for (const auto& joint : joints_) {
      if (!calibrationValid(joint)) return false;
    }
    return true;
  }

  bool storageReady() const { return storageReady_; }
  int invertMask() const { return invertMask_; }
  bool idleReleaseEnabled() const { return idleReleaseEnabled_; }
  int lyingReleaseSeconds() const { return lyingReleaseSeconds_; }
  static bool validLyingReleaseSeconds(int seconds) { return seconds >= 1 && seconds <= 30; }

  bool storeIdleRelease(bool enabled, int lyingSeconds) {
    if (!storageReady_ || !validLyingReleaseSeconds(lyingSeconds)) return false;
    if (idleReleaseEnabled_ == enabled && lyingReleaseSeconds_ == lyingSeconds) return true;
    const uint16_t config = (lyingSeconds << 8) | enabled;
    if (prefs_.putUShort("idle-config", config) != sizeof(uint16_t)) return false;
    idleReleaseEnabled_ = enabled;
    lyingReleaseSeconds_ = lyingSeconds;
    return true;
  }

  bool danceSupportPulseValid(int pulse) const {
    const auto& joint = jointForServo(DANCE_SUPPORT_SERVO);
    return calibrationValid(joint) && pulse >= joint.minimum && pulse <= joint.maximum;
  }

  int danceSupportPulse() const {
    return danceSupportPulseValid(danceSupportPulse_) ? danceSupportPulse_ : 0;
  }

  SaveResult storeDanceSupportPulse(int pulse) {
    if (!danceSupportPulseValid(pulse)) return SaveResult::Invalid;
    if (!storageReady_) return SaveResult::StorageError;
    if (danceSupportPulse_ == pulse) return SaveResult::Saved;
    if (prefs_.putUShort("dance-rr-yaw", pulse) != sizeof(uint16_t)) return SaveResult::StorageError;
    danceSupportPulse_ = pulse;
    return SaveResult::Saved;
  }

  bool storeInvertMask(uint8_t mask) {
    if (!storageReady_) return false;
    if (invertMask_ == mask) return true;
    if (prefs_.putUShort("invert", mask) != sizeof(uint16_t)) return false;
    invertMask_ = mask;
    return true;
  }

  SaveResult store(int servo, int minimum, int standing, int maximum, int target) {
    if (servo < 1 || servo > CHANNEL_COUNT || minimum < MIN_PULSE_US ||
        maximum > MAX_PULSE_US || minimum >= standing || standing >= maximum ||
        target < minimum || target > maximum) return SaveResult::Invalid;
    const JointCalibration joint{uint16_t(minimum), uint16_t(standing), uint16_t(maximum),
                                 uint16_t(target), roleForServo(servo), 0};
    if (!calibrationValid(joint)) return SaveResult::Invalid;
    const auto channel = channelForServo(servo);
    char key[] = "ch0";
    key[2] += channel;
    if (!storageReady_ || prefs_.putBytes(key, &joint, sizeof(joint)) != sizeof(joint)) {
      return SaveResult::StorageError;
    }
    joints_[channel] = joint;
    return SaveResult::Saved;
  }

  void list() const {
    Serial.println("Servo  PCA9685  role  min stand max target (us)");
    for (uint8_t servo = 1; servo <= CHANNEL_COUNT; ++servo) {
      const auto& joint = jointForServo(servo);
      Serial.printf("%u      CH%u      %s   ", unsigned(servo), unsigned(channelForServo(servo)),
                    JOINT_NAMES[roleForServo(servo)]);
      if (calibrationValid(joint)) {
        Serial.printf("%u %u %u %u\n", unsigned(joint.minimum), unsigned(joint.standing),
                      unsigned(joint.maximum), unsigned(joint.target));
      } else {
        Serial.println("--");
      }
    }
  }

  void help() const {
    Serial.println("CALIBRATE: Disconnect linkage for first signal; support chassis before testing assembled joint.");
    Serial.println("servo 1..8 | pulse <us> (outputs off) | on | + / - (5 us) | x (off) | list");
    Serial.println("save <min> <stand> <max> <target> | clear (selected servo, outputs off)");
    Serial.println("PWM holds after moving and saving. Send x to release it.");
    Serial.println("Example format: save 1400 1500 1600 1530. Use your measured values.");
    Serial.println("FL/FR/RL/RR are robot left/right looking forward. Y=forward sweep, P=foot lift.");
    Serial.println("Yaw travel uses the measured limits on each side. First on uses 1500 us or saved stand.");
  }

  void command(char* verb, char* context) {
    if (!strcmp(verb, "list")) {
      list();
      return;
    }
    if (!strcmp(verb, "+") || !strcmp(verb, "-") || !strcmp(verb, "on")) {
      if (strtok_r(nullptr, " \t", &context)) {
        help();
        return;
      }
      jog(verb[0]);
      return;
    }
    if (selected_ && !strcmp(verb, "save")) {
      save(context);
      return;
    }
    if (enabled_) {
      Serial.println("Send x to turn PWM off before selecting another servo or clearing values.");
      return;
    }
    int value;
    const bool legacyChannel = !strcmp(verb, "ch");
    if (legacyChannel || !strcmp(verb, "servo")) {
      const int first = legacyChannel ? 0 : 1;
      if (!parseNumber(strtok_r(nullptr, " \t", &context), first, first + CHANNEL_COUNT - 1, value) ||
          strtok_r(nullptr, " \t", &context)) {
        help();
        return;
      }
      selected_ = legacyChannel ? value + 1 : value;
      const auto& joint = jointForServo(selected_);
      pulse_ = calibrationValid(joint) ? joint.standing : CENTER_PULSE_US;
      Serial.printf("Servo %u (%s) selected, PWM off. Start at %d us.\n",
                    unsigned(selected_), JOINT_NAMES[roleForServo(selected_)], pulse_);
    } else if (selected_ && !strcmp(verb, "pulse") &&
               parseNumber(strtok_r(nullptr, " \t", &context), MIN_PULSE_US, MAX_PULSE_US, value)) {
      pulse_ = value;
      Serial.printf("Next on: Servo %u at %d us.\n", unsigned(selected_), pulse_);
    } else if (selected_ && !strcmp(verb, "clear") && !strtok_r(nullptr, " \t", &context)) {
      const auto channel = channelForServo(selected_);
      char key[] = "ch0";
      key[2] += channel;
      if (storageReady_ && prefs_.remove(key)) {
        joints_[channel] = {};
        Serial.printf("Cleared Servo %u.\n", unsigned(selected_));
      } else {
        Serial.println("No saved value removed.");
      }
    } else {
      help();
    }
  }

  void cancel() { enabled_ = false; }

 private:
  ServoOutputs& outputs_;
  Preferences prefs_;
  JointCalibration joints_[CHANNEL_COUNT]{};
  bool storageReady_ = false;
  int invertMask_ = -1;
  uint16_t danceSupportPulse_ = 0;
  bool idleReleaseEnabled_ = true;
  uint8_t lyingReleaseSeconds_ = 3;
  bool enabled_ = false;
  uint8_t selected_ = 0;
  int pulse_ = CENTER_PULSE_US;

  void jog(char command) {
    if (!selected_ || (!enabled_ && command != 'o')) {
      Serial.println("Select a servo with servo 1..8 and send on before jogging.");
      return;
    }
    int next = pulse_;
    if (command == '+') next += 5;
    if (command == '-') next -= 5;
    // Calibration can refine saved limits on a supported bench. Live mode uses the saved limits.
    if (next < MIN_PULSE_US || next > MAX_PULSE_US) {
      Serial.println("Pulse outside the 1000-2000 us bench range.");
      return;
    }
    if (!outputs_.begin() || !outputs_.single(channelForServo(selected_), next)) {
      cancel();
      if (!outputs_.stop()) Serial.println("PWM off unconfirmed. Disconnect servo power.");
      Serial.println("PCA9685 write failed. Check wiring.");
      return;
    }
    pulse_ = next;
    enabled_ = true;
    Serial.printf("Servo %u = %d us\n", unsigned(selected_), pulse_);
  }

  void save(char* context) {
    const uint8_t role = roleForServo(selected_);
    const char* token = strtok_r(nullptr, " \t", &context);
    // Older save commands may still include the role, provided it matches the fixed wiring.
    if (token && !strcmp(token, JOINT_NAMES[role])) token = strtok_r(nullptr, " \t", &context);
    int values[4];
    for (auto& value : values) {
      if (!parseNumber(token, MIN_PULSE_US, MAX_PULSE_US, value)) {
        Serial.printf("Servo %u uses %s in the wiring map.\n", unsigned(selected_), JOINT_NAMES[role]);
        help();
        return;
      }
      token = strtok_r(nullptr, " \t", &context);
    }
    if (token) {
      help();
      return;
    }
    const auto result = store(selected_, values[0], values[1], values[2], values[3]);
    if (result == SaveResult::Invalid) {
      Serial.println("Invalid pulses. Check min < stand < max and verify target travel.");
      return;
    }
    if (result == SaveResult::StorageError) {
      Serial.println("Could not save calibration to ESP32 flash.");
      return;
    }
    Serial.printf("Saved Servo %u as %s.\n", unsigned(selected_), JOINT_NAMES[role]);
  }
};
