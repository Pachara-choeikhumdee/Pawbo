#include "ServoControl.h"

// Arduino adds the source sketch folder to its include paths.
#include "LiveMotion.h"

#include <WiFi.h>
#include <atomic>
#include <mutex>

namespace ServoControl {
namespace {
static_assert(SERVO_COUNT == CHANNEL_COUNT);
constexpr int CALIBRATION_STEP_US = 10;
constexpr uint32_t IDLE_RELEASE_DELAY_MS = 6000;
ServoOutputs outputs;
Calibration calibration(outputs);
MotionTest motion(outputs, calibration);
bool healthy = false;
bool calibrated = false;
bool shutdownPending = false;
int activeServo = 0;
int targetAngle = -1;
int calibrationPulse = 0;
int calibrationTargetPulse = 0;
uint8_t activeChannels = 0;
bool calibrationStanding = false;
uint8_t nextStandPhase = STAND_PHASE_COUNT;
uint32_t lastStandWrite = 0;
char playing = 0;
bool holdPosition = false;
uint32_t deadline = 0;
uint32_t lastOffAttempt = 0;
std::recursive_mutex lock;
std::atomic<bool> brokerConnected{false};

constexpr uint8_t channelBit(int channel) { return 1u << channel; }

bool connected() {
  return brokerConnected.load() && WiFi.status() == WL_CONNECTED;
}

int pulseForAngle(int degrees) {
  return 1000 + (degrees * 1000 + 90) / 180;
}

bool positionReady(uint32_t now) {
  return playing ? !motion.running() : static_cast<int32_t>(now - deadline) >= 0;
}

bool calibrationMoving() {
  return calibrationPulse != calibrationTargetPulse;
}

bool standPending() { return nextStandPhase < STAND_PHASE_COUNT; }

bool endsLying(char action) { return action == 'n' || MotionTest::isLyingShow(action); }

uint32_t idleReleaseDelay() {
  return endsLying(playing) ? 1000u * calibration.lyingReleaseSeconds() : IDLE_RELEASE_DELAY_MS;
}

const char* writeCalibrationPulse(int servo, int pulse);
const char* beginStagedStand(bool forCalibration);

const char* writeServoChannel(int servo, int pulse) {
  const int channel = channelForServo(servo);
  if (!outputs.single(channel, pulse)) {
    healthy = false;
    stop();
    return "SERVO_DRIVER";
  }
  if (pulse) activeChannels |= channelBit(channel);
  else activeChannels &= ~channelBit(channel);
  return nullptr;
}

bool writeNextStandPhase() {
  while (standPending()) {
    const auto& phase = STAND_PHASES[nextStandPhase++];
    bool written = false;
    for (const auto& joint : phase.joints) {
      if (!joint.servo) continue;
      const auto saved = calibrationFor(joint.servo);
      if (!saved.standing) continue;
      const int travel = calibrated ? joint.liftPercent : 0;
      const int pulse = saved.standing + (saved.target - saved.standing) * travel / 100;
      if (writeServoChannel(joint.servo, pulse)) return false;
      written = true;
    }
    if (written) break;
  }
  return true;
}

void watchdog(void*) {
  for (;;) {
    {
      const std::lock_guard<std::recursive_mutex> guard(lock);
      const uint32_t now = millis();
      const bool timedOut = playing ? motion.expired(now) : !holdPosition && positionReady(now);
      const bool active = activeChannels || standPending();
      const bool linkLost = active && !connected();
      if (shutdownPending || (active && (!healthy || timedOut || linkLost))) {
        if (now - lastOffAttempt >= 25) {
          if (linkLost && !shutdownPending) Serial.println("[Servo] PWM off: Wi-Fi or MQTT disconnected");
          stop();
        }
      } else if (standPending()) {
        const uint16_t wait = nextStandPhase ? STAND_PHASES[nextStandPhase - 1].settleMs : 0;
        if (now - lastStandWrite >= wait && writeNextStandPhase()) {
          lastStandWrite = now;
          deadline = now + (calibrationStanding ? STAND_PHASE_INTERVAL_MS : IDLE_RELEASE_DELAY_MS);
          if (!standPending() && !calibrationStanding && motion.arm(false, true, true)) {
            // Reuse the held stance for the next routine without switching PWM off.
            playing = 's';
          }
        }
      } else if (calibrationMoving()) {
        const int delta = calibrationTargetPulse - calibrationPulse;
        const int step = max(-CALIBRATION_STEP_US, min(CALIBRATION_STEP_US, delta));
        if (!writeCalibrationPulse(activeServo, calibrationPulse + step) && !calibrationMoving()) {
          Serial.printf("[CAL] target applied servo=%d pulse=%d\n", activeServo, calibrationPulse);
        }
      } else if (playing) {
        const bool wasRunning = motion.running();
        motion.tick(now);
        if (!motion.armed()) {
          healthy = false;
          stop();
        } else if (wasRunning && !motion.running()) {
          deadline = now + idleReleaseDelay();
        } else if (!motion.running() && holdPosition && calibration.idleReleaseEnabled() &&
                   static_cast<int32_t>(now - deadline) >= 0) {
          Serial.println("[Servo] Idle timeout: releasing all eight channels");
          stop();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
}

void begin() {
  calibration.begin();
  calibrated = calibration.complete();
  healthy = outputs.begin();
  if (healthy && xTaskCreate(watchdog, "servo-watch", 4096, nullptr, 2, nullptr) != pdPASS) {
    healthy = false;
  }
  Serial.println(healthy ? "[Servo] PCA9685 ready; outputs off" : "[Servo] Driver initialization failed");
}

JointLimits limitsFor(int servo) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (servo < 1 || servo > SERVO_COUNT) return {0, -1};
  const auto& joint = calibration.jointForServo(servo);
  if (!calibrationValid(joint)) return {0, 180};  // Bench range for an uncalibrated joint.
  int minimum = (joint.minimum - 1000) * 180 / 1000;
  int maximum = (joint.maximum - 1000) * 180 / 1000;
  if (pulseForAngle(minimum) < joint.minimum) ++minimum;
  if (maximum < 180 && pulseForAngle(maximum + 1) <= joint.maximum) ++maximum;
  return {minimum, maximum};
}

const char* roleFor(int servo) {
  if (servo < 1 || servo > SERVO_COUNT) return "";
  return JOINT_NAMES[roleForServo(servo)];
}

bool withinRange(int servo, int degrees) {
  const auto limits = limitsFor(servo);
  return degrees >= limits.minimum && degrees <= limits.maximum;
}

bool stop() {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (healthy && !activeChannels && !standPending() && !shutdownPending) return true;
  lastOffAttempt = millis();
  motion.cancel();
  playing = 0;
  holdPosition = false;
  calibrationPulse = 0;
  calibrationTargetPulse = 0;
  calibrationStanding = false;
  nextStandPhase = STAND_PHASE_COUNT;
  shutdownPending = !outputs.stop();
  if (shutdownPending) {
    healthy = false;
    Serial.println("[Servo] Could not confirm PWM off");
    return false;
  }
  activeServo = 0;
  targetAngle = -1;
  activeChannels = 0;
  return true;
}

bool moveGroup(const int (&angles)[SERVO_COUNT], uint32_t durationMs, bool hold) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (!healthy || !connected() || motion.running() || standPending() || calibrationPulse || calibrationStanding ||
      durationMs < 100 || durationMs > 750) return false;
  uint16_t pulses[SERVO_COUNT]{};
  uint8_t selectedChannels = 0;
  int first = 0;
  for (int index = 0; index < SERVO_COUNT; ++index) {
    if (angles[index] == -1) continue;
    const int servo = index + 1;
    if (!withinRange(servo, angles[index])) return false;
    if (!selectedChannels) first = servo;
    const int channel = channelForServo(servo);
    selectedChannels |= channelBit(channel);
    pulses[channel] = pulseForAngle(angles[index]);
  }
  if (!selectedChannels) return false;
  motion.cancel();
  playing = 0;
  holdPosition = hold;
  activeChannels = selectedChannels;
  activeServo = first;
  targetAngle = angles[first - 1];
  if (!outputs.pose(pulses)) {
    healthy = false;
    stop();
    return false;
  }
  deadline = millis() + durationMs;
  return true;
}

bool move(int servo, int degrees, uint32_t durationMs) {
  if (!withinRange(servo, degrees)) return false;
  int angles[SERVO_COUNT];
  for (auto& angle : angles) angle = -1;
  angles[channelForServo(servo)] = degrees;
  return moveGroup(angles, durationMs);
}

int legIndex(const char* name) {
  if (name) {
    for (int leg = 0; leg < LEG_COUNT; ++leg) {
      if (!strcmp(name, LEG_NAMES[leg])) return leg;
    }
  }
  return -1;
}

bool isShowMotion(char action) { return MotionTest::isShow(action); }

bool play(char action, bool trial, bool hold, int leg, bool singleStep) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (isBodyPosture(action) || isShowMotion(action)) {
    trial = false;
    hold = true;
  } else if (action != 'w' && action != 'd' && action != 'f') {
    return false;
  }
  if (leg < -1 || leg >= LEG_COUNT || (leg != -1 && action != 'f') || (singleStep && action != 'w')) return false;
  if (!healthy || !connected() || (!trial && !calibrated) || motion.running() || standPending()) return false;
  if (action == 's') return beginStagedStand(false) == nullptr;
  if (calibrationPulse || calibrationStanding) return false;
  if (activeChannels && (!playing || motion.trial() != trial) && !stop()) return false;
  if (!motion.arm(trial, hold, false, MotionTest::isLyingShow(action))) {
    healthy = false;
    stop();
    return false;
  }
  motion.start(action, leg, true, hold, singleStep);
  playing = action;
  holdPosition = hold;
  activeChannels = (1u << SERVO_COUNT) - 1;
  activeServo = 0;
  targetAngle = -1;
  return true;
}

CalibrationValues calibrationFor(int servo) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (servo < 1 || servo > SERVO_COUNT) return {};
  const auto& joint = calibration.jointForServo(servo);
  if (!calibrationValid(joint)) return {};
  return {joint.minimum, joint.standing, joint.maximum, joint.target};
}

const char* setLegPose(int servo, bool lift) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (servo < 1 || servo > SERVO_COUNT) return "INVALID_SERVO";
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (calibrationPulse || calibrationStanding) return "CALIBRATION_BUSY";
  if (motion.running() || standPending() || (activeChannels && !holdPosition)) return "MOTION_BUSY";

  const int leg = roleForServo(servo) / 2;
  const int yaw = yawServo(leg);
  const int pitch = pitchServo(leg);
  const auto yawTune = calibrationFor(yaw);
  const auto pitchTune = calibrationFor(pitch);
  if (!yawTune.standing || !pitchTune.standing) return "LEG_NOT_CALIBRATED";

  const int yawChannel = channelForServo(yaw);
  const int pitchChannel = channelForServo(pitch);
  // A completed routine can still be holding PWM. Replace only this leg's pulses.
  if (!outputs.single(yawChannel, yawTune.standing) ||
      !outputs.single(pitchChannel, lift ? pitchTune.target : pitchTune.standing)) {
    healthy = false;
    stop();
    return "SERVO_DRIVER";
  }
  motion.cancel();
  playing = 0;
  activeChannels |= channelBit(yawChannel) | channelBit(pitchChannel);
  activeServo = servo;
  targetAngle = -1;
  holdPosition = true;
  deadline = millis() + 650;
  return nullptr;
}

namespace {
const char* beginStagedStand(bool forCalibration) {
  uint8_t savedChannels = 0;
  for (int servo = 1; servo <= SERVO_COUNT; ++servo) {
    if (calibrationFor(servo).standing) savedChannels |= channelBit(channelForServo(servo));
  }
  if (!savedChannels) return "CALIBRATION_STAND_MISSING";

  for (int servo = 1; servo <= SERVO_COUNT; ++servo) {
    const auto bit = channelBit(channelForServo(servo));
    if ((activeChannels & bit) && !(savedChannels & bit)) {
      if (const char* error = writeServoChannel(servo, 0)) return error;
    }
  }
  motion.cancel();
  playing = 0;
  calibrationPulse = calibrationTargetPulse = 0;
  activeServo = 0;
  targetAngle = -1;
  holdPosition = true;
  calibrationStanding = forCalibration;
  nextStandPhase = 0;
  lastStandWrite = millis();
  return nullptr;
}

const char* writeCalibrationPulse(int servo, int pulse) {
  if (const char* error = writeServoChannel(servo, pulse)) return error;
  activeServo = servo;
  targetAngle = -1;
  calibrationPulse = pulse;
  holdPosition = true;
  return nullptr;
}
const char* positionCalibration(int servo, int pulse) {
  if (servo < 1 || servo > SERVO_COUNT) return "INVALID_CALIBRATION";
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (!calibration.storageReady()) return "CALIBRATION_STORAGE";
  if (standPending() || (activeChannels && !calibrationPulse && !calibrationStanding)) return "MOTION_BUSY";
  if (calibrationPulse && activeServo != servo) {
    if (calibrationStanding) {
      if (calibrationMoving()) return "CALIBRATION_MOVING";
      if (const char* error = writeServoChannel(activeServo, calibrationFor(activeServo).standing)) return error;
      calibrationPulse = calibrationTargetPulse = 0;
    } else if (!stop()) {
      return "SERVO_DRIVER";
    }
  }
  if (!calibrationPulse) {
    const auto saved = calibrationFor(servo);
    const int startingPulse = saved.standing ? saved.standing : CENTER_PULSE_US;
    if (const char* error = writeCalibrationPulse(servo, startingPulse)) return error;
  }
  calibrationTargetPulse = pulse ? pulse : calibrationPulse;
  return nullptr;
}
}

const char* standForCalibration() {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (!calibration.storageReady()) return "CALIBRATION_STORAGE";
  if (motion.running() || standPending()) return "MOTION_BUSY";
  return beginStagedStand(true);
}

const char* startCalibration(int servo) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  return positionCalibration(servo, 0);
}

const char* setCalibrationPulse(int servo, int pulse) {
  if (pulse < MIN_PULSE_US || pulse > MAX_PULSE_US) return "CALIBRATION_RANGE";
  const std::lock_guard<std::recursive_mutex> guard(lock);
  return positionCalibration(servo, pulse);
}

const char* jogCalibration(int servo, int step) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (!calibrationPulse || activeServo != servo) return "CALIBRATION_INACTIVE";
  if (calibrationMoving()) return "CALIBRATION_MOVING";
  if (step != -5 && step != 5) return "INVALID_CALIBRATION";
  const int pulse = calibrationPulse + step;
  if (pulse < MIN_PULSE_US || pulse > MAX_PULSE_US) return "CALIBRATION_RANGE";
  if (const char* error = writeCalibrationPulse(servo, pulse)) return error;
  calibrationTargetPulse = pulse;
  return nullptr;
}

const char* saveCalibration(int servo, const CalibrationValues& values) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (standPending() || (activeChannels && (!calibrationPulse || activeServo != servo))) return "MOTION_BUSY";
  if (calibrationMoving()) return "CALIBRATION_MOVING";
  switch (calibration.store(servo, values.minimum, values.standing, values.maximum, values.target)) {
    case Calibration::SaveResult::Saved:
      calibrated = calibration.complete();
      return nullptr;
    case Calibration::SaveResult::Invalid: return "INVALID_CALIBRATION";
    case Calibration::SaveResult::StorageError: return "CALIBRATION_STORAGE";
  }
  return "CALIBRATION_STORAGE";
}

const char* saveDanceSupport(int servo) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  if (!healthy || !connected()) return "SERVO_DRIVER";
  if (servo != DANCE_SUPPORT_SERVO || !calibrationPulse || activeServo != servo) return "CALIBRATION_INACTIVE";
  if (calibrationMoving()) return "CALIBRATION_MOVING";
  switch (calibration.storeDanceSupportPulse(calibrationPulse)) {
    case Calibration::SaveResult::Saved: return nullptr;
    case Calibration::SaveResult::Invalid: return "DANCE_SUPPORT_RANGE";
    case Calibration::SaveResult::StorageError: return "CALIBRATION_STORAGE";
  }
  return "CALIBRATION_STORAGE";
}

bool saveInvertMask(int mask) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  return connected() && mask >= 0 && mask <= 0xFF && calibration.storeInvertMask(mask);
}

bool validLyingReleaseSeconds(int seconds) { return Calibration::validLyingReleaseSeconds(seconds); }

bool saveIdleRelease(bool enabled, int lyingSeconds) {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  const int previousDelay = calibration.lyingReleaseSeconds();
  if (!lyingSeconds) lyingSeconds = previousDelay;
  const bool startingTimer = enabled && (!calibration.idleReleaseEnabled() ||
      (endsLying(playing) && lyingSeconds != previousDelay));
  if (!connected() || !calibration.storeIdleRelease(enabled, lyingSeconds)) return false;
  if (startingTimer && playing && holdPosition && !motion.running()) deadline = millis() + idleReleaseDelay();
  return true;
}

void setBrokerConnected(bool value) { brokerConnected.store(value); }

Status status() {
  const std::lock_guard<std::recursive_mutex> guard(lock);
  const bool holding = healthy && activeChannels && holdPosition && !standPending() &&
      (calibrationPulse ? !calibrationMoving() : positionReady(millis()));
  const char activeMotion = standPending() && !calibrationStanding ? 's' : motion.running() ? playing : char(0);
  return {healthy, activeServo, targetAngle, __builtin_popcount(activeChannels), calibrated, activeMotion,
          calibration.storageReady(), calibrationPulse, calibrationTargetPulse, calibrationStanding,
          calibrationStanding && standPending(), calibration.danceSupportPulse(), motion.armed() && motion.trial(),
          calibration.invertMask(), motion.frameNumber(), motion.frameTotal(), motion.frameLeg(),
          playing == 'f' || playing == 'w' || playing == 'd' || isShowMotion(playing) ? motion.frameAction() : nullptr,
          holding, calibration.idleReleaseEnabled(), calibration.lyingReleaseSeconds(), motion.eyeCue()};
}
}
