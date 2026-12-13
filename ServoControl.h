#pragma once

#include <stdint.h>

namespace ServoControl {
constexpr int SERVO_COUNT = 8;

struct JointLimits {
  int minimum;
  int maximum;
};

struct Status {
  bool ready;
  int activeServo;
  int targetAngle;
  int activeCount;
  bool calibrated;
  char activeMotion;
  bool calibrationReady;
  int calibrationPulse;
  int calibrationTargetPulse;
  bool calibrationStanding;
  bool calibrationStandingPending;
  int danceSupportPulse;
  bool trialActive;
  int invertMask;
  int motionFrame;
  int motionFrameTotal;
  const char* motionLeg;
  const char* motionPhase;
  bool holdingPosition;
  bool idleReleaseEnabled;
  int lyingReleaseSeconds;
  char motionEyeCue;
};

struct CalibrationValues {
  int minimum;
  int standing;
  int maximum;
  int target;
};

void begin();
void setBrokerConnected(bool connected);
bool move(int servo, int angle, uint32_t durationMs);
bool moveGroup(const int (&angles)[SERVO_COUNT], uint32_t durationMs, bool hold = true);
constexpr bool isBodyPosture(char action) { return action == 's' || action == 'n'; }
bool isShowMotion(char action);
bool play(char motion, bool trial = false, bool hold = true, int leg = -1, bool singleStep = false);
int legIndex(const char* name);
const char* setLegPose(int servo, bool lift);
bool stop();
Status status();
inline bool ready() { return status().ready; }
inline bool active() { return status().activeCount != 0; }
bool withinRange(int servo, int angle);
JointLimits limitsFor(int servo);
const char* roleFor(int servo);
CalibrationValues calibrationFor(int servo);
const char* startCalibration(int servo);
const char* standForCalibration();
const char* setCalibrationPulse(int servo, int pulse);
const char* jogCalibration(int servo, int step);
const char* saveCalibration(int servo, const CalibrationValues& values);
const char* saveDanceSupport(int servo);
bool saveInvertMask(int mask);
bool validLyingReleaseSeconds(int seconds);
bool saveIdleRelease(bool enabled, int lyingSeconds = 0);
}
