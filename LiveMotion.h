#pragma once

#include "Calibrate.h"

class MotionTest {
 public:
  MotionTest(ServoOutputs& outputs, const Calibration& calibration)
      : outputs_(outputs), calibration_(calibration) {}

  void help(bool live) const {
    if (live) {
      Serial.println("LIVE: Support chassis. arm uses saved values; arm lying starts low; arm trial uses defaults.");
      Serial.println("Test f RL and f RR first, then all feet and w1. Use x if a foot drags or the chassis tips.");
    } else {
      Serial.println("DRY RUN: Prints the same pose sequence the live test uses. PWM stays off.");
    }
    Serial.println("s stand | f [FL/FR/RL/RR] high lift | l <leg> high lift | w1 one step | w full cycle | d dance | x stop");
    Serial.println("c lying tap | h standing wave | b standing bow | t turtle | r corner sway");
  }

  static constexpr bool isLyingShow(char action) { return action == 'c' || action == 't'; }
  static constexpr bool isShow(char action) { return isLyingShow(action) || action == 'h' || action == 'b' || action == 'r'; }

  bool arm(bool trial = false, bool hold = false, bool alreadyStanding = false, bool startLying = false) {
    if (armed_) {
      if (trial_ == trial) return true;
      Serial.println("Send x before changing the armed mode.");
      return false;
    }
    if (!trial && !calibration_.complete()) {
      Serial.println("Live mode needs all eight roles calibrated. Send 2 and list.");
      return false;
    }
    trial_ = trial;
    holdAfterMotion_ = hold;
    current_ = {};
    if (startLying) {
      for (auto& pitch : current_.pitch) pitch = LYING_PITCH;
    }
    nextStandPhase_ = alreadyStanding ? STAND_PHASE_COUNT : 0;
    if (!alreadyStanding && (!outputs_.begin() || !writeStandPhase())) {
      fault();
      return false;
    }
    armed_ = true;
    idleSince_ = millis();
    lastEnableAt_ = idleSince_;
    idleHoldMs_ = STAND_HOLD_MS;
    Serial.println(startLying ? "Armed at lying pose." :
      trial ? "Trial armed. Support the chassis; use l FL, l FR, l RL or l RR first."
            : "Armed at saved stand. Use l FL, l FR, l RL or l RR first.");
    return true;
  }

  void start(char action, int leg, bool live, bool hold = false, bool singleStep = false) {
    if (running_) {
      Serial.println("Sequence running. Send x to stop.");
      return;
    }
    if (live && !armed_) {
      Serial.println("Send arm first with the chassis supported.");
      return;
    }
    if (leg >= LEG_COUNT || leg < -1 || (action == 'l' && leg < 0)) return;
    live_ = live;
    holdAfterMotion_ = live && hold;
    frameCount_ = 0;
    eyeCue_ = 0;
    Pose next{};
    if (isLyingShow(action)) {
      next = current_;
      bool alreadyLying = true;
      for (auto& pitch : next.pitch) {
        alreadyLying &= pitch == LYING_PITCH;
        pitch = LYING_PITCH;
      }
      if (!alreadyLying) add(next, POSTURE_TRANSITION_MS, "Lower chassis");
    } else if (action != 'n') {
      bool changingHeight = false;
      for (const int pitch : current_.pitch) changingHeight |= pitch != 0;
      if (changingHeight) addRiseFrames();
      else add(next, 260, "Stand");
    }
    switch (action) {
      case 'n':
        for (auto& pitch : next.pitch) pitch = LYING_PITCH;
        add(next, POSTURE_TRANSITION_MS, "Lower chassis");
        break;
      case 'l':
      case 'f':
        if (leg >= 0) checkFoot(leg);
        else for (uint8_t active : WALK_ORDER) checkFoot(active);
        break;
      case 'w':
        planWalk(singleStep ? 1 : LEG_COUNT);
        break;
      case 'd':
        for (uint8_t active : DANCE_ORDER) danceFoot(active);
        break;
      case 'c': lyingTap(next); break;
      case 'h':
        for (int repeat = 0; repeat < 2; ++repeat) danceFoot(0);
        break;
      case 'b': standingBow(); break;
      case 't': turtle(next); break;
      case 'r': cornerSway(); break;
    }
    frameIndex_ = 0;
    running_ = true;
    if (!live_ || stanceReady()) beginFrame(millis());
  }

  bool cancel() {
    const bool wasArmed = armed_;
    armed_ = false;
    running_ = false;
    trial_ = false;
    holdAfterMotion_ = false;
    eyeCue_ = 0;
    nextStandPhase_ = STAND_PHASE_COUNT;
    current_ = {};
    return wasArmed;
  }

  bool expired(uint32_t now) const {
    return armed_ && !running_ && !holdAfterMotion_ && now - idleSince_ >= idleHoldMs_;
  }

  bool running() const { return running_; }
  bool armed() const { return armed_; }
  bool trial() const { return trial_; }
  int frameNumber() const {
    return running_ && (!live_ || stanceReady()) ? frameIndex_ + 1 : 0;
  }
  int frameTotal() const { return running_ ? frameCount_ : 0; }
  const char* frameAction() const { return frameNumber() ? frames_[frameIndex_].action : nullptr; }
  char eyeCue() const { return eyeCue_; }
  const char* frameLeg() const {
    if (!frameNumber() || frames_[frameIndex_].leg < 0) return nullptr;
    return LEG_NAMES[frames_[frameIndex_].leg];
  }

  void tick(uint32_t now) {
    if (armed_ && nextStandPhase_ < STAND_PHASE_COUNT) {
      const uint16_t wait = current_.pitch[0] == LYING_PITCH ? STAND_PHASE_INTERVAL_MS
                                                           : STAND_PHASES[nextStandPhase_ - 1].settleMs;
      if (now - lastEnableAt_ < wait) return;
      lastEnableAt_ = now;
      if (!writeStandPhase()) {
        fault();
        return;
      }
      if (stanceReady()) {
        idleSince_ = now;
        if (running_) beginFrame(now);
      }
      return;
    }
    if (!running_ || now - lastWrite_ < 20) return;
    lastWrite_ = now;
    const Frame& frame = frames_[frameIndex_];
    const uint32_t elapsed = min(now - frameStart_, uint32_t(frame.duration));
    const float fraction = float(elapsed) / frame.duration;
    const float smooth = fraction * fraction * (3 - 2 * fraction);
    for (uint8_t leg = 0; leg < LEG_COUNT; ++leg) {
      current_.yaw[leg] = interpolate(from_.yaw[leg], frame.pose.yaw[leg], smooth);
      current_.pitch[leg] = interpolate(from_.pitch[leg], frame.pose.pitch[leg], smooth);
    }
    current_.danceSupportPulse = frame.pose.danceSupportPulse;
    if (elapsed < frame.duration && (from_.danceSupportPulse || frame.pose.danceSupportPulse)) {
      current_.danceSupportPulse = interpolate(danceSupportPulseFor(from_), danceSupportPulseFor(frame.pose), smooth);
    }
    if (live_ && !sendPose(current_)) {
      fault();
      return;
    }
    if (elapsed < frame.duration) return;
    if (++frameIndex_ < frameCount_) {
      beginFrame(now);
      return;
    }
    running_ = false;
    idleSince_ = now;
    idleHoldMs_ = trial_ ? TRIAL_HOLD_MS : STAND_HOLD_MS;
    if (holdAfterMotion_) Serial.println("Motion finished. Holding PWM until stopped.");
    else if (live_) Serial.printf("Motion finished. PWM turns off after %lu ms.\n", (unsigned long)idleHoldMs_);
    else Serial.println("Dry run complete.");
  }

 private:
  struct Pose {
    int yaw[LEG_COUNT]{};
    int pitch[LEG_COUNT]{};
    int danceSupportPulse = 0;  // Absolute pulse when the right rear leg braces the dance.
  };
  struct Frame {
    Pose pose{};
    uint16_t duration;
    const char* action;
    int leg;
    char eyeCue;
  };

  static constexpr uint8_t WALK_ORDER[] = {0, 3, 1, 2};  // FL, RR, FR, RL
  static constexpr uint8_t CLOCKWISE_ORDER[] = {1, 3, 2, 0};  // FR, RR, RL, FL
  static constexpr uint8_t DANCE_ORDER[] = {0, 1, 0, 1};
  static constexpr const char* TURTLE_ROUNDS[] = {"Turtle paddle 1", "Turtle paddle 2", "Turtle paddle 3"};
  // Keyframes of the front stroke and the rear stroke that follows 160 ms later.
  static constexpr uint16_t TURTLE_PAIR_TIMES[] = {40, 140, 160, 200, 240, 300, 340, 400, 440, 480, 500, 600, 640};
  static constexpr uint8_t TURTLE_FRAMES = 1 + (sizeof(TURTLE_ROUNDS) / sizeof(TURTLE_ROUNDS[0])) *
      (2 * sizeof(TURTLE_PAIR_TIMES) / sizeof(TURTLE_PAIR_TIMES[0]) + 1);
  static constexpr uint8_t RISE_FRAMES = STAND_PHASE_COUNT + 2;  // Two rear-leg settling frames.
  static constexpr uint8_t STANDING_FRAMES = RISE_FRAMES + LEG_COUNT * 8;
  static constexpr uint8_t MAX_FRAMES = TURTLE_FRAMES > STANDING_FRAMES ? TURTLE_FRAMES : STANDING_FRAMES;
  static constexpr int WALK_LIFT = 24;
  static constexpr int FOOT_CHECK_HOLD_MS = 1000;
  // Percent of calibrated travel. Rows select the lifting foot, columns are FL, FR, RL, RR.
  // Shift both adjacent support feet toward the lifting end to move the support-triangle edge.
  static constexpr int FOOT_SUPPORT_YAW[LEG_COUNT][LEG_COUNT] = {
    {0, 12, 12, 0},
    {12, 0, 0, 12},
    {-18, 0, 0, -18},
    {0, -18, -18, 0}
  };
  // Shorten the diagonal support to tilt toward it, with a larger offset for rear lifts.
  static constexpr int FOOT_SUPPORT_PITCH[LEG_COUNT][LEG_COUNT] = {
    {-20, 0, 0, 20},
    {0, -20, 20, 0},
    {0, 28, -28, 0},
    {28, 0, 0, -28}
  };
  static constexpr int FOOT_CHECK_LIFT[LEG_COUNT] = {85, 85, 85, 85};
  static constexpr int DANCE_LIFT = 100;  // Reach the saved lift target, within the calibrated endpoints.
  static constexpr int DANCE_SWEEP = 75;
  struct WalkJointTravel {
    int forwardYaw;
    int backwardYaw;
    int pitchAtReach;
  };
  // Per-leg gains for short ground-relative offsets. Pitch correction starts at zero
  // until the change in foot height over the yaw arc can be measured.
  static constexpr WalkJointTravel WALK_TRAVEL[LEG_COUNT] = {
    {24, 24, 0}, {24, 24, 0}, {24, 24, 0}, {24, 24, 0}
  };
  static constexpr int WALK_STRIDE = LEG_COUNT;  // Relative units, one body increment per landing.
  // Bringing all feet up relative to the chassis lowers it toward the floor.
  static constexpr int LYING_PITCH = 70;  // Percent of saved lift travel.
  static constexpr uint16_t POSTURE_TRANSITION_MS = 1500;
  static constexpr uint32_t STAND_HOLD_MS = 12000;
  static constexpr uint32_t TRIAL_HOLD_MS = 1000;
  static constexpr int TRIAL_TRAVEL_US = 140;

  ServoOutputs& outputs_;
  const Calibration& calibration_;
  Frame frames_[MAX_FRAMES]{};
  Pose from_{};
  Pose current_{};
  uint8_t frameCount_ = 0;
  uint8_t frameIndex_ = 0;
  uint32_t frameStart_ = 0;
  uint32_t lastWrite_ = 0;
  uint32_t lastEnableAt_ = 0;
  uint32_t idleSince_ = 0;
  uint32_t idleHoldMs_ = STAND_HOLD_MS;
  bool armed_ = false;
  bool live_ = false;
  bool running_ = false;
  bool trial_ = false;
  bool holdAfterMotion_ = false;
  uint8_t nextStandPhase_ = STAND_PHASE_COUNT;
  char eyeCue_ = 0;

  static int interpolate(int start, int end, float fraction) {
    return lroundf(start + (end - start) * fraction);
  }

  void add(const Pose& pose, uint16_t duration, const char* action, int leg = -1, bool fixedDuration = false,
           char eyeCue = 0) {
    const uint16_t frameDuration = fixedDuration ? duration : duration * 4 / 5;
    frames_[frameCount_++] = {pose, frameDuration, action, leg, eyeCue};
  }

  bool stanceReady() const { return nextStandPhase_ == STAND_PHASE_COUNT; }

  bool writeStandPhase() {
    for (const auto& joint : STAND_PHASES[nextStandPhase_++].joints) {
      if (!joint.servo) continue;
      const uint8_t role = roleForServo(joint.servo);
      const int travel = role % 2 && current_.pitch[0] == LYING_PITCH ? LYING_PITCH : joint.liftPercent;
      const int pulse = jointPulse(joint.servo, travel);
      if (!pulse || !outputs_.single(channelForServo(joint.servo), pulse)) return false;
    }
    return true;
  }

  void addRiseFrames() {
    Pose pose = current_;
    for (const auto& phase : STAND_PHASES) {
      for (const auto& joint : phase.joints) {
        if (!joint.servo) continue;
        const uint8_t role = roleForServo(joint.servo);
        if (role % 2) pose.pitch[role / 2] = joint.liftPercent;
        else pose.yaw[role / 2] = 0;
        if (joint.servo == DANCE_SUPPORT_SERVO) pose.danceSupportPulse = 0;
      }
      add(pose, 240, phase.label);
      if (phase.settleMs > STAND_PHASE_INTERVAL_MS) {
        add(pose, phase.settleMs - STAND_PHASE_INTERVAL_MS, phase.label, -1, true);
      }
    }
  }

  static Pose angleSupport(Pose pose, uint8_t leg) {
    for (uint8_t foot = 0; foot < LEG_COUNT; ++foot) pose.yaw[foot] += FOOT_SUPPORT_YAW[leg][foot];
    return pose;
  }

  static Pose loadSupport(Pose pose, uint8_t leg) {
    pose = angleSupport(pose, leg);
    for (uint8_t foot = 0; foot < LEG_COUNT; ++foot) pose.pitch[foot] += FOOT_SUPPORT_PITCH[leg][foot];
    return pose;
  }

  void checkFoot(uint8_t leg) {
    const Pose support = loadSupport({}, leg);
    add(angleSupport({}, leg), 450, "Set support yaw", leg);
    add(support, 650, "Shift weight", leg);

    Pose lifted = support;
    lifted.pitch[leg] = FOOT_CHECK_LIFT[leg];
    add(lifted, 600, "Lift foot", leg);
    add(lifted, FOOT_CHECK_HOLD_MS, "Hold foot", leg, true);

    add(support, 600, "Lower foot", leg);
    add({}, 650, "Return to stand", leg);
  }

  void danceFoot(uint8_t leg) {
    Pose supportAngles = angleSupport({}, leg);
    Pose support = loadSupport({}, leg);
    if (leg == 1) {  // Right front lifts, right rear braces.
      supportAngles.yaw[3] = support.yaw[3] = 0;
      supportAngles.danceSupportPulse = support.danceSupportPulse = calibration_.danceSupportPulse();
    }
    add(supportAngles, 520, "Set support yaw", leg);
    add(support, 650, "Shift weight", leg);

    Pose lifted = support;
    lifted.pitch[leg] = DANCE_LIFT;
    add(lifted, 560, "Lift foot", leg);
    lifted.yaw[leg] = DANCE_SWEEP;
    add(lifted, 420, "Dance sweep", leg);
    add(lifted, 220, "Hold dance accent", leg, true);
    lifted.yaw[leg] = 0;
    add(lifted, 420, "Dance return", leg);
    add(support, 550, "Lower foot", leg);
    add({}, 650, "Return to stand", leg);
  }

  void lyingTap(const Pose& lying) {
    add(lying, 180, "Eyes closed", -1, true, 'c');
    for (int lap = 0; lap < 2; ++lap) {
      for (const uint8_t leg : CLOCKWISE_ORDER) {
        Pose lifted = lying;
        lifted.pitch[leg] = 100;
        Pose tapped = lying;
        tapped.pitch[leg] -= 6;
        for (int tap = 0; tap < 2; ++tap) {
          add(lifted, 250, "Lift to tap", leg);
          add(tapped, 170, "Tap foot", leg);
          add(tapped, 80, "Touch down", leg, true);
        }
        add(lying, 100, "Pause after two taps", leg, true);
      }
    }
    add(lying, 450, "Look up", -1, true);
  }

  void standingBow() {
    Pose bow{};
    bow.pitch[0] = bow.pitch[1] = 58;
    add(bow, 520, "Bow");
    add(bow, 1200, "Hold bow", -1, true);
    bow.pitch[0] = bow.pitch[1] = 100;
    add(bow, 380, "Deeper bow");
    add(bow, 160, "Blink", -1, true, 'c');
    add(bow, 1500, "Hold bow", -1, true);
    add({}, 600, "Return to stand");
  }

  void cornerSway() {
    for (int lap = 0; lap < 2; ++lap) {
      for (const uint8_t corner : CLOCKWISE_ORDER) {
        Pose lean{};
        lean.pitch[corner] = 50;
        lean.pitch[LEG_COUNT - 1 - corner] = -28;
        add(lean, 720, "Lean toward corner", corner);
        add(lean, 480, "Hold corner lean", corner, true);
      }
    }
    add({}, 620, "Return to stand");
  }

  static void turtlePaddle(Pose& pose, uint8_t leg, int time) {
    const int clearance = min(40, min(time, 480 - time));
    if (clearance <= 0) return;
    const bool front = leg < 2;
    pose.pitch[leg] += (front ? 16 : 12) * clearance / 40;
    // Lift before the yaw sweep begins and lower after it has returned to center.
    const int sweepAge = max(0, min(400, time - 40));
    const int sweep = sweepAge <= 100 ? sweepAge : sweepAge <= 300 ? 200 - sweepAge : sweepAge - 400;
    pose.yaw[leg] += (front ? 55 : -45) * sweep / 100;
  }

  void turtle(const Pose& lying) {
    for (const char* label : TURTLE_ROUNDS) {
      for (uint8_t front = 0; front < 2; ++front) {
        int previous = 0;
        for (const int time : TURTLE_PAIR_TIMES) {
          Pose pose = lying;
          turtlePaddle(pose, front, time);
          turtlePaddle(pose, LEG_COUNT - 1 - front, time - 160);
          add(pose, time - previous, label, -1, true);
          previous = time;
        }
      }
      add(lying, 220, label, -1, true);
    }
  }

  static Pose walkPose(const int (&footholds)[LEG_COUNT], int body) {
    Pose pose{};
    for (uint8_t leg = 0; leg < LEG_COUNT; ++leg) {
      const int reach = footholds[leg] - body;
      const auto& travel = WALK_TRAVEL[leg];
      const int yaw = reach >= 0 ? travel.forwardYaw : travel.backwardYaw;
      pose.yaw[leg] = reach * yaw / WALK_STRIDE;
      pose.pitch[leg] = abs(reach) * travel.pitchAtReach / WALK_STRIDE;
    }
    return pose;
  }

  void planWalk(uint8_t steps) {
    int footholds[LEG_COUNT]{};
    for (uint8_t step = 0; step < steps; ++step) {
      const uint8_t leg = WALK_ORDER[step];
      const Pose planted = walkPose(footholds, step);
      Pose swing = loadSupport(planted, leg);
      add(angleSupport(planted, leg), 450, "Set support yaw", leg);
      add(swing, 650, "Shift weight", leg);

      swing.pitch[leg] = planted.pitch[leg] + WALK_LIFT;
      add(swing, 380, "Lift foot", leg);

      // Swing the selected foot while its three support points remain unchanged.
      footholds[leg] = WALK_STRIDE;
      const Pose landed = walkPose(footholds, step);
      swing.yaw[leg] = landed.yaw[leg];
      swing.pitch[leg] = landed.pitch[leg] + WALK_LIFT;
      add(swing, 450, "Place foot forward", leg);
      add(loadSupport(landed, leg), 450, "Lower foot", leg);
      add(landed, 450, "Load foot", leg);

      // Advance the body reference with all four ground targets fixed. After
      // four steps body and footholds have advanced equally, restoring neutral.
      add(walkPose(footholds, step + 1), 650, "Advance body");
    }
  }

  void beginFrame(uint32_t now) {
    from_ = current_;
    frameStart_ = now;
    lastWrite_ = now;
    const Frame& frame = frames_[frameIndex_];
    eyeCue_ = frame.eyeCue;
    Serial.printf("%u/%u  %s  %s  %u ms",
                  unsigned(frameIndex_ + 1), unsigned(frameCount_),
                  frame.leg >= 0 ? LEG_NAMES[frame.leg] : "--", frame.action, unsigned(frame.duration));
    if (!live_) {
      Serial.print(" | yaw/pitch (% of calibrated travel)");
      for (uint8_t leg = 0; leg < LEG_COUNT; ++leg) {
        Serial.printf(" %s S%u:%d/S%u:%d", LEG_NAMES[leg], unsigned(yawServo(leg)),
                      frame.pose.yaw[leg], unsigned(pitchServo(leg)), frame.pose.pitch[leg]);
      }
    }
    Serial.println();
  }

  bool sendPose(const Pose& pose) {
    uint16_t pulses[CHANNEL_COUNT]{};
    for (uint8_t leg = 0; leg < LEG_COUNT; ++leg) {
      if (!setJointPulse(pulses, yawServo(leg), pose.yaw[leg]) ||
          !setJointPulse(pulses, pitchServo(leg), pose.pitch[leg])) return false;
    }
    if (pose.danceSupportPulse) pulses[channelForServo(DANCE_SUPPORT_SERVO)] = pose.danceSupportPulse;
    return outputs_.pose(pulses);
  }

  bool setJointPulse(uint16_t (&pulses)[CHANNEL_COUNT], uint8_t servo, int travel) const {
    const int pulse = jointPulse(servo, travel);
    if (!pulse) return false;
    pulses[channelForServo(servo)] = pulse;
    return true;
  }

  int danceSupportPulseFor(const Pose& pose) const {
    return pose.danceSupportPulse ? pose.danceSupportPulse : jointPulse(DANCE_SUPPORT_SERVO, pose.yaw[3]);
  }

  int jointPulse(uint8_t servo, int travel) const {
    const auto& joint = calibration_.jointForServo(servo);
    const bool measured = calibrationValid(joint);
    if (!measured && !trial_) return 0;
    const int standing = measured ? joint.standing : CENTER_PULSE_US;
    const int offset = joint.target - joint.standing;
    const int invertMask = calibration_.invertMask();
    const bool reversed = measured ? offset < 0 :
        invertMask < 0 ? (roleForServo(servo) / 2) % 2 != 0 : (invertMask & (1 << channelForServo(servo))) != 0;
    const int boundedTravel = max(-100, min(100, travel));
    const int direction = reversed ? -boundedTravel : boundedTravel;
    int amplitude = trial_ ? TRIAL_TRAVEL_US : abs(offset);
    if (measured) {
      const int room = direction < 0 ? standing - joint.minimum : joint.maximum - standing;
      amplitude = min(amplitude, room);
    }
    return standing + amplitude * direction / 100;
  }

  void fault() {
    cancel();
    Serial.println("Motion aborted: pulse validation or PCA9685 write failed.");
    if (!outputs_.stop()) Serial.println("PWM off unconfirmed. Disconnect servo power.");
  }
};
