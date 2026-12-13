#include "RobotMqtt.h"
#include "BrokerCA.h"
#include "MqttCredentials.h"
#include "ServoControl.h"
#include "TouchPages.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <esp_random.h>
#include <mqtt_client.h>
#include <time.h>

namespace RobotMqtt {
namespace {
constexpr char BROKER[] = "mqtts://d6d9f116.ala.asia-southeast1.emqxsl.com:8883";
constexpr char MOTION[] = "pawbo/robot01/cmd/motion";
constexpr char STOP[] = "pawbo/robot01/cmd/stop";
constexpr char ALARM[] = "pawbo/robot01/cmd/alarm";
constexpr char EYES[] = "pawbo/robot01/cmd/eyes";
constexpr char STATUS[] = "pawbo/robot01/status";
constexpr char ACK[] = "pawbo/robot01/ack";
constexpr char ALARM_EVENT[] = "pawbo/robot01/event/alarm";
constexpr char OFFLINE[] = R"({"schema_version":1,"device_id":"robot01","online":false,"robot_state":null,"fault":null})";
constexpr size_t MAX_COMMAND_PAYLOAD = 384;
constexpr size_t MAX_OUTBOUND_PAYLOAD = 1408;
constexpr int MQTT_OUTPUT_BUFFER = 1536;  // Leaves room for the topic and MQTT packet headers.
constexpr time_t MAX_AGE_SECONDS = 5;
constexpr time_t FUTURE_SKEW_SECONDS = 2;
constexpr size_t MAX_ID = 48;
constexpr uint32_t STATUS_INTERVAL_MS = 1000;
constexpr int PAYLOAD_TOO_LARGE = -3;
enum class Route : uint8_t { Motion, Stop, Alarm, Eyes };
enum class CalibrationAction : uint8_t { None, Start, Jog, Set, Save, Stand, SaveDanceSupport };

struct Message {
  Route route;
  size_t length;
  uint32_t session;
  uint32_t sequence;
  char body[MAX_COMMAND_PAYLOAD];
};

struct Receipt {
  char id[MAX_ID + 1];
  const char* status;
  const char* error;
  uint32_t validUntil;
};

esp_mqtt_client_handle_t client = nullptr;
QueueHandle_t commands = nullptr;
QueueHandle_t priorityStop = nullptr;
std::atomic<uint32_t> session{0};
uint32_t sequence = 0;           // Owned by the MQTT event task.
uint32_t subscriptionToken = 0;  // Owned by the MQTT event task.
int subscriptionId = -1;
uint32_t readySession = 0;
uint32_t lastStatus = 0;
uint32_t stopSequence = 0;
uint32_t stopSession = 0;
Receipt receipts[32]{};
Receipt lastStop{};
bool lastAlarmRinging = false;
bool statusPublishFailed = false;

bool isTopic(const esp_mqtt_event_t& event, const char* topic) {
  return event.topic && event.topic_len == static_cast<int>(strlen(topic)) &&
         memcmp(event.topic, topic, event.topic_len) == 0;
}

void onEvent(void*, esp_event_base_t, int32_t eventId, void* data) {
  const auto& event = *static_cast<esp_mqtt_event_t*>(data);
  switch (eventId) {
    case MQTT_EVENT_BEFORE_CONNECT:
      Serial.printf("[MQTT] CONNECTING wifi=%d uptime_ms=%lu\n",
                    int(WiFi.status()), (unsigned long)millis());
      break;
    case MQTT_EVENT_CONNECTED: {
      Serial.printf("[MQTT] CONNECT rssi=%ld dBm uptime_ms=%lu\n",
                    (long)WiFi.RSSI(), (unsigned long)millis());
      ServoControl::setBrokerConnected(false);
      session.store(0);
      subscriptionToken = esp_random();
      if (!subscriptionToken) subscriptionToken = 1;
      const esp_mqtt_topic_t topics[] = {{MOTION, 1}, {STOP, 1}, {ALARM, 1}, {EYES, 1}};
      subscriptionId = esp_mqtt_client_subscribe_multiple(event.client, topics, 4);
      if (subscriptionId < 0) Serial.println("[MQTT] Subscribe request failed");
      break;
    }
    case MQTT_EVENT_SUBSCRIBED: {
      if (event.msg_id != subscriptionId) break;
      // MQTT 3.1.1 SUBACK contains one return code per requested topic.
      bool granted = event.data && event.data_len == 4;
      for (int i = 0; granted && i < event.data_len; ++i) {
        granted = static_cast<uint8_t>(event.data[i]) <= 2;
      }
      if (granted) {
        ServoControl::setBrokerConnected(true);
        session.store(subscriptionToken);
        Serial.printf("[MQTT] READY session=%lu\n", (unsigned long)subscriptionToken);
      } else {
        Serial.println("[MQTT] Check broker subscribe ACL for the four V1 command topics");
      }
      break;
    }
    case MQTT_EVENT_DISCONNECTED:
      ServoControl::setBrokerConnected(false);
      session.store(0);
      Serial.printf("[MQTT] DISCONNECT wifi=%d uptime_ms=%lu\n",
                    int(WiFi.status()), (unsigned long)millis());
      break;
    case MQTT_EVENT_ERROR: {
      ServoControl::setBrokerConnected(false);
      session.store(0);
      const auto* error = event.error_handle;
      if (!error) {
        Serial.println("[MQTT] ERROR no details");
      } else if (error->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
        Serial.printf("[MQTT] ERROR transport tls=0x%x stack=%d errno=%d wifi=%d\n",
                      unsigned(error->esp_tls_last_esp_err), error->esp_tls_stack_err,
                      error->esp_transport_sock_errno, int(WiFi.status()));
      } else if (error->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
        Serial.printf("[MQTT] ERROR connection refused code=%d\n", int(error->connect_return_code));
      } else {
        Serial.printf("[MQTT] ERROR type=%d\n", int(error->error_type));
      }
      break;
    }
    case MQTT_EVENT_DATA: {
      const uint32_t token = session.load();
      if (!token || event.retain || event.current_data_offset || event.data_len <= 0 ||
          event.data_len != event.total_data_len ||
          event.data_len > static_cast<int>(MAX_COMMAND_PAYLOAD)) break;
      Message message{};
      if (isTopic(event, STOP)) message.route = Route::Stop;
      else if (isTopic(event, MOTION)) message.route = Route::Motion;
      else if (isTopic(event, ALARM)) message.route = Route::Alarm;
      else if (isTopic(event, EYES)) message.route = Route::Eyes;
      else break;
      message.length = event.data_len;
      message.session = token;
      message.sequence = ++sequence;
      memcpy(message.body, event.data, message.length);
      if (message.route == Route::Stop) {
        xQueueOverwrite(priorityStop, &message);
      } else if (xQueueSend(commands, &message, 0) != pdPASS) {
        Serial.println("[MQTT] Command queue full");
      }
      break;
    }
    default:
      break;
  }
}

bool start() {
  if (strcmp(MQTT_USERNAME, "YOUR_MQTT_USERNAME") == 0 ||
      strcmp(MQTT_PASSWORD, "YOUR_MQTT_PASSWORD") == 0) return false;
  if (!commands) commands = xQueueCreate(8, sizeof(Message));
  if (!priorityStop) priorityStop = xQueueCreate(1, sizeof(Message));
  if (!commands || !priorityStop) return false;

  esp_mqtt_client_config_t config{};
  config.broker.address.uri = BROKER;
  config.broker.verification.certificate = CA_CERT;
  config.credentials.username = MQTT_USERNAME;
  config.credentials.authentication.password = MQTT_PASSWORD;
  config.session.protocol_ver = MQTT_PROTOCOL_V_3_1_1;
  config.session.keepalive = 10;
  config.session.last_will.topic = STATUS;
  config.session.last_will.msg = OFFLINE;
  config.session.last_will.qos = 1;
  config.session.last_will.retain = true;
  config.network.reconnect_timeout_ms = 5000;
  config.network.timeout_ms = 4000;
  config.buffer.size = 1024;
  config.buffer.out_size = MQTT_OUTPUT_BUFFER;
  config.outbox.limit = 8192;
  client = esp_mqtt_client_init(&config);
  if (!client) return false;
  if (esp_mqtt_client_register_event(client, MQTT_EVENT_ANY, onEvent, nullptr) != ESP_OK ||
      esp_mqtt_client_start(client) != ESP_OK) {
    esp_mqtt_client_destroy(client);
    client = nullptr;
    return false;
  }
  return true;
}

const char* robotState(const ServoControl::Status& servo, bool alarmRinging) {
  if (!servo.ready) return "FAULT";
  if (servo.holdingPosition) return "HOLDING";
  if (servo.activeCount) return "MOVING";
  if (alarmRinging) return "ALARM_ACTIVE";
  return "IDLE";
}

int publish(const char* topic, const JsonDocument& doc, bool retain = false) {
  // All publish calls run on the Arduino loop task. Enqueue copies the packet into the outbox.
  static char payload[MAX_OUTBOUND_PAYLOAD + 1];
  if (measureJson(doc) > MAX_OUTBOUND_PAYLOAD) return PAYLOAD_TOO_LARGE;
  const size_t len = serializeJson(doc, payload, sizeof(payload));
  return esp_mqtt_client_enqueue(client, topic, payload, len, 1, retain, true);
}

void publishAck(const char* id, const char* status, const char* error = nullptr) {
  JsonDocument reply;
  reply["schema_version"] = 1;
  if (*id) reply["command_id"] = id;
  else reply["command_id"] = nullptr;
  reply["status"] = status;
  reply["robot_state"] = robotState(ServoControl::status(), touchPageStatus().alarmRinging);
  if (error) reply["error_code"] = error;
  else reply["error_code"] = nullptr;
  const int result = publish(ACK, reply);
  if (result < 0) Serial.printf("[MQTT] ACK enqueue failed code=%d\n", result);
}

void publishStatus(uint32_t token) {
  lastStatus = millis();
  const auto ui = touchPageStatus();
  const auto servo = ServoControl::status();
  JsonDocument status;
  status["schema_version"] = 1;
  status["device_id"] = "robot01";
  status["online"] = true;
  status["session"] = token;
  status["robot_state"] = robotState(servo, ui.alarmRinging);
  if (servo.ready) status["fault"] = nullptr;
  else status["fault"] = "SERVO_DRIVER";
  status["wifi_rssi"] = WiFi.RSSI();
  status["uptime_s"] = millis() / 1000;
  status["clock_synced"] = time(nullptr) >= 1704067200;
  status["eye_style"] = ui.eyeStyle;
  status["active_servo"] = servo.activeServo;
  status["active_servo_count"] = servo.activeCount;
  status["holding_position"] = servo.holdingPosition;
  status["idle_release_enabled"] = servo.idleReleaseEnabled;
  status["lying_release_seconds"] = servo.lyingReleaseSeconds;
  if (servo.ready && servo.activeCount == 1 && !servo.calibrationPulse) status["target_angle"] = servo.targetAngle;
  else status["target_angle"] = nullptr;
  status["motion_calibrated"] = servo.calibrated;
  status["motion_trial_available"] = true;
  status["foot_check_available"] = true;
  status["gait_test_available"] = true;
  status["show_motions_available"] = true;
  status["corner_sway_available"] = true;
  status["leg_pose_available"] = true;
  status["body_posture_available"] = true;
  status["staged_stand_available"] = true;
  status["motion_trial_active"] = servo.trialActive;
  status["motion_frame"] = servo.motionFrame;
  status["motion_frame_total"] = servo.motionFrameTotal;
  status["motion_leg"] = servo.motionLeg;
  status["motion_phase"] = servo.motionPhase;
  switch (servo.activeMotion) {
    case 'w': status["active_motion"] = "walk_forward"; break;
    case 'd': status["active_motion"] = "dance"; break;
    case 'f': status["active_motion"] = "check_feet"; break;
    case 's': status["active_motion"] = "stand_up"; break;
    case 'n': status["active_motion"] = "lie_down"; break;
    case 'c': status["active_motion"] = "show_lying_tap"; break;
    case 'h': status["active_motion"] = "show_wave"; break;
    case 'b': status["active_motion"] = "show_bow"; break;
    case 't': status["active_motion"] = "show_turtle"; break;
    case 'r': status["active_motion"] = "show_sway"; break;
    default: status["active_motion"] = nullptr; break;
  }
  auto limits = status["servo_limits"].to<JsonArray>();
  auto roles = status["servo_roles"].to<JsonArray>();
  status["calibration_ready"] = servo.calibrationReady;
  if (servo.invertMask >= 0) status["servo_invert_mask"] = servo.invertMask;
  else status["servo_invert_mask"] = nullptr;
  status["calibration_pulse"] = servo.calibrationPulse;
  status["calibration_target_pulse"] = servo.calibrationTargetPulse;
  status["calibration_standing"] = servo.calibrationStanding;
  status["calibration_standing_pending"] = servo.calibrationStandingPending;
  status["dance_support_pulse"] = servo.danceSupportPulse;
  auto saved = status["servo_calibration"].to<JsonArray>();
  for (int channel = 1; channel <= ServoControl::SERVO_COUNT; ++channel) {
    roles.add(ServoControl::roleFor(channel));
    const auto range = ServoControl::limitsFor(channel);
    auto pair = limits.add<JsonArray>();
    pair.add(range.minimum);
    pair.add(range.maximum);
    const auto joint = ServoControl::calibrationFor(channel);
    if (joint.standing) {
      auto values = saved.add<JsonArray>();
      values.add(joint.minimum);
      values.add(joint.standing);
      values.add(joint.maximum);
      values.add(joint.target);
    } else {
      saved.add(nullptr);
    }
  }
  auto alarm = status["alarm"].to<JsonObject>();
  alarm["hour"] = ui.alarmMinute / 60;
  alarm["minute"] = ui.alarmMinute % 60;
  alarm["enabled"] = ui.alarmEnabled;
  alarm["ringing"] = ui.alarmRinging;
  const int result = publish(STATUS, status, true);
  if (result < 0 && !statusPublishFailed) {
    Serial.printf("[MQTT] STATUS enqueue failed code=%d payload=%u/%u bytes outbox=%d bytes\n",
                  result, unsigned(measureJson(status)), unsigned(MAX_OUTBOUND_PAYLOAD),
                  esp_mqtt_client_get_outbox_size(client));
  } else if (result >= 0 && statusPublishFailed) {
    Serial.println("[MQTT] STATUS recovered");
  }
  statusPublishFailed = result < 0;
}

bool freshTimestamp(const char* timestamp) {
  if (!timestamp || strlen(timestamp) != 20) return false;
  struct tm utc{};
  const char* tail = strptime(timestamp, "%Y-%m-%dT%H:%M:%SZ", &utc);
  if (!tail || *tail) return false;
  using namespace std::chrono;
  const year_month_day date = year{utc.tm_year + 1900} /
      month{static_cast<unsigned>(utc.tm_mon + 1)} / day{static_cast<unsigned>(utc.tm_mday)};
  if (!date.ok() || utc.tm_sec > 59) return false;
  const auto issuedUtc = sys_days{date} + hours{utc.tm_hour} +
      minutes{utc.tm_min} + seconds{utc.tm_sec};
  const time_t issued = static_cast<time_t>(issuedUtc.time_since_epoch().count());
  const time_t age = time(nullptr) - issued;
  return age >= -FUTURE_SKEW_SECONDS && age <= MAX_AGE_SECONDS;
}

Receipt* receiptSlot(const char* id, uint32_t now, bool stop) {
  if (stop) return &lastStop;
  Receipt* available = nullptr;
  for (auto& receipt : receipts) {
    const bool valid = receipt.id[0] && static_cast<int32_t>(receipt.validUntil - now) > 0;
    if (valid && strcmp(receipt.id, id) == 0) return &receipt;
    if (!valid && !available) available = &receipt;
  }
  return available;
}

void handle(const Message& message, uint32_t token) {
  if (message.session != token || session.load() != token || WiFi.status() != WL_CONNECTED) return;
  JsonDocument command;
  const auto parseError = deserializeJson(command, message.body, message.length,
                                           DeserializationOption::NestingLimit(3));
  const char* id = command["command_id"] | "";
  if (strlen(id) > MAX_ID) id = "";
  if (parseError || !command.is<JsonObject>() || !*id ||
      !command["schema_version"].is<int>() || command["schema_version"].as<int>() != 1 ||
      !command["session"].is<uint32_t>() || command["session"].as<uint32_t>() != token) {
    publishAck(id, "rejected", "INVALID_ENVELOPE");
    return;
  }

  const bool isStop = message.route == Route::Stop;
  const uint32_t now = millis();
  Receipt* receipt = receiptSlot(id, now, isStop);
  if (!receipt) {
    publishAck(id, "rejected", "BUSY");
    return;
  }
  if (strcmp(receipt->id, id) == 0 && static_cast<int32_t>(receipt->validUntil - now) > 0) {
    publishAck(id, receipt->status, receipt->error);
    return;
  }
  if (!freshTimestamp(command["issued_at"] | static_cast<const char*>(nullptr))) {
    publishAck(id, "rejected", "STALE_COMMAND");
    return;
  }

  const char* action = command["action"] | "";
  const char* invalid = nullptr;
  int angles[ServoControl::SERVO_COUNT];
  for (auto& angle : angles) angle = -1;
  char routine = 0;
  bool trial = false;
  bool hold = true;
  bool saveIdleRelease = false;
  int lyingReleaseSeconds = 0;
  int checkLeg = -1;
  bool singleStep = false;
  int legServo = 0;
  bool liftLeg = false;
  CalibrationAction tune = CalibrationAction::None;
  ServoControl::CalibrationValues tuneValues{};
  int tuneServo = 0;
  int tuneStep = 0;
  int tunePulse = 0;
  bool saveInvert = false;
  int invertMask = -1;
  int duration = 0;
  int hours = 0;
  int minutes = 0;
  int style = 0;
  bool enabled = false;
  switch (message.route) {
    case Route::Motion: {
      duration = command["duration_ms"] | 0;
      if (!strcmp(action, "walk_forward")) routine = 'w';
      else if (!strcmp(action, "dance")) routine = 'd';
      else if (!strcmp(action, "check_feet")) routine = 'f';
      else if (!strcmp(action, "stand_up")) routine = 's';
      else if (!strcmp(action, "lie_down")) routine = 'n';
      else if (!strcmp(action, "show_lying_tap")) routine = 'c';
      else if (!strcmp(action, "show_wave")) routine = 'h';
      else if (!strcmp(action, "show_bow")) routine = 'b';
      else if (!strcmp(action, "show_turtle")) routine = 't';
      else if (!strcmp(action, "show_sway")) routine = 'r';
      else if (!strcmp(action, "set_leg_pose")) {
        legServo = command["servo"] | 0;
        const char* pose = command["pose"] | "";
        liftLeg = !strcmp(pose, "lift");
        if (!command["servo"].is<int>() || legServo < 1 || legServo > ServoControl::SERVO_COUNT) {
          invalid = "INVALID_SERVO";
        } else if (!liftLeg && strcmp(pose, "stand")) {
          invalid = "INVALID_ACTION";
        }
      }
      else if (!strcmp(action, "cal_start")) tune = CalibrationAction::Start;
      else if (!strcmp(action, "cal_stand")) tune = CalibrationAction::Stand;
      else if (!strcmp(action, "cal_jog")) tune = CalibrationAction::Jog;
      else if (!strcmp(action, "cal_set")) tune = CalibrationAction::Set;
      else if (!strcmp(action, "cal_save")) tune = CalibrationAction::Save;
      else if (!strcmp(action, "cal_dance_support")) tune = CalibrationAction::SaveDanceSupport;
      else if (!strcmp(action, "save_idle_release")) {
        saveIdleRelease = true;
        enabled = command["enabled"] | false;
        const JsonVariantConst delay = command["lying_seconds"];
        if (!command["enabled"].is<bool>()) invalid = "INVALID_ACTION";
        else if (!delay.isUnbound()) {
          lyingReleaseSeconds = delay | 0;
          if (!delay.is<int>() || !ServoControl::validLyingReleaseSeconds(lyingReleaseSeconds)) {
            invalid = "INVALID_IDLE_RELEASE";
          }
        }
      }
      else if (!strcmp(action, "save_servo_invert")) {
        saveInvert = true;
        invertMask = command["mask"] | -1;
        if (!command["mask"].is<int>() || invertMask < 0 || invertMask > 0xFF) invalid = "INVALID_INVERT";
      }
      else if (!strcmp(action, "set_servo")) {
        const int servo = command["servo"] | 0;
        const int angle = command["angle"] | -1;
        if (!command["servo"].is<int>() || !command["angle"].is<int>() ||
            !ServoControl::withinRange(servo, angle)) invalid = "INVALID_SERVO";
        else angles[servo - 1] = angle;
      } else if (!strcmp(action, "set_servos")) {
        const auto targets = command["angles"].as<JsonArrayConst>();
        if (targets.size() != ServoControl::SERVO_COUNT) invalid = "INVALID_SERVO";
        int selected = 0;
        for (int index = 0; !invalid && index < ServoControl::SERVO_COUNT; ++index) {
          const auto target = targets[index];
          if (target.isNull()) continue;
          if (!target.is<int>() || !ServoControl::withinRange(index + 1, target.as<int>())) {
            invalid = "INVALID_SERVO";
            break;
          }
          angles[index] = target.as<int>();
          ++selected;
        }
        if (!selected) invalid = "INVALID_SERVO";
      } else {
        invalid = "INVALID_ACTION";
      }
      if (invalid) break;
      const JsonVariantConst legOption = command["leg"];
      const JsonVariantConst stepsOption = command["steps"];
      if (!legOption.isUnbound()) {
        checkLeg = ServoControl::legIndex(legOption.as<const char*>());
        if (routine != 'f' || checkLeg < 0) invalid = "INVALID_ACTION";
      }
      if (!stepsOption.isUnbound()) {
        if (routine != 'w' || !stepsOption.is<int>() || stepsOption.as<int>() != 1) invalid = "INVALID_ACTION";
        else singleStep = true;
      }
      if (invalid) break;
      const JsonVariantConst trialOption = command["trial"];
      if (routine && !trialOption.isUnbound()) {
        if (!trialOption.is<bool>()) {
          invalid = "INVALID_ACTION";
          break;
        }
        trial = trialOption.as<bool>();
      }
      const JsonVariantConst holdOption = command["hold"];
      if (!legServo && !saveInvert && !saveIdleRelease && tune == CalibrationAction::None && !holdOption.isUnbound()) {
        if (!holdOption.is<bool>()) {
          invalid = "INVALID_ACTION";
          break;
        }
        hold = holdOption.as<bool>();
      }
      if (tune != CalibrationAction::None && tune != CalibrationAction::Stand) {
        tuneServo = command["servo"] | 0;
        if (!command["servo"].is<int>() || tuneServo < 1 || tuneServo > ServoControl::SERVO_COUNT) {
          invalid = "INVALID_CALIBRATION";
        } else if (tune == CalibrationAction::Jog) {
          tuneStep = command["step"] | 0;
          if (!command["step"].is<int>() || (tuneStep != -5 && tuneStep != 5)) invalid = "INVALID_CALIBRATION";
        } else if (tune == CalibrationAction::Set) {
          if (!command["pulse"].is<int>()) invalid = "INVALID_CALIBRATION";
          else tunePulse = command["pulse"].as<int>();
        } else if (tune == CalibrationAction::Save) {
          const auto values = command["values"].as<JsonArrayConst>();
          if (values.size() != 4 || !values[0].is<int>() || !values[1].is<int>() ||
              !values[2].is<int>() || !values[3].is<int>()) invalid = "INVALID_CALIBRATION";
          else tuneValues = {values[0].as<int>(), values[1].as<int>(), values[2].as<int>(), values[3].as<int>()};
        }
      }
      if (invalid) break;
      if (!routine && !legServo && !saveInvert && !saveIdleRelease && tune == CalibrationAction::None &&
          (!command["duration_ms"].is<int>() || duration < 100 || duration > 750)) {
        invalid = "INVALID_SERVO";
      } else if (stopSession == token && static_cast<int32_t>(message.sequence - stopSequence) <= 0) {
        invalid = "STOPPED";
      } else {
        const auto servo = ServoControl::status();
        if (saveInvert) {
          if (!servo.calibrationReady) invalid = "INVERT_STORAGE";
        } else if (saveIdleRelease) {
          if (!servo.calibrationReady) invalid = "IDLE_RELEASE_STORAGE";
        } else if (!servo.ready) invalid = "SERVO_DRIVER";
        else if (touchPageStatus().alarmRinging) invalid = "ALARM_ACTIVE";
        else if (servo.activeMotion) invalid = "MOTION_BUSY";
        else if (tune == CalibrationAction::None && routine != 's' && (servo.calibrationPulse || servo.calibrationStanding)) {
          invalid = "CALIBRATION_BUSY";
        } else if (tune != CalibrationAction::None && !servo.calibrationReady) invalid = "CALIBRATION_STORAGE";
        else if (ServoControl::isBodyPosture(routine) && !servo.calibrated) invalid = "POSTURE_NOT_CALIBRATED";
        else if (ServoControl::isShowMotion(routine) && !servo.calibrated) invalid = "SHOW_NOT_CALIBRATED";
        else if (routine && !trial && !servo.calibrated) invalid = "SERVO_NOT_CALIBRATED";
      }
      break;
    }
    case Route::Stop:
      if (strcmp(action, "stop")) invalid = "INVALID_ACTION";
      break;
    case Route::Alarm:
      hours = command["hour"] | -1;
      minutes = command["minute"] | -1;
      enabled = command["enabled"] | false;
      if (strcmp(action, "set_alarm") || !command["hour"].is<int>() ||
          !command["minute"].is<int>() || !command["enabled"].is<bool>() ||
          hours < 0 || hours > 23 || minutes < 0 || minutes > 59) invalid = "INVALID_ALARM";
      break;
    case Route::Eyes:
      style = command["style"] | -1;
      if (strcmp(action, "set_eyes") || !command["style"].is<int>() || style < 0 || style >= 5) {
        invalid = "INVALID_EYE_STYLE";
      } else if (touchPageStatus().alarmRinging) invalid = "ALARM_ACTIVE";
      break;
  }

  strlcpy(receipt->id, id, sizeof(receipt->id));
  receipt->validUntil = now + 8000;
  if (invalid) {
    if (tune != CalibrationAction::None) {
      Serial.printf("[CAL] %s servo=%d rejected: %s\n", action, tuneServo, invalid);
    }
    receipt->status = "rejected";
    receipt->error = invalid;
    publishAck(id, receipt->status, receipt->error);
    return;
  }

  // STOP is applied before publishing so network I/O cannot postpone PWM shutoff.
  bool ok = false;
  if (isStop) {
    stopSession = token;
    stopSequence = message.sequence;
    ok = ServoControl::stop();
  }
  publishAck(id, "accepted");
  const char* failure = "SERVO_DRIVER";
  switch (message.route) {
    case Route::Motion:
      if (session.load() != token ||
          !freshTimestamp(command["issued_at"] | static_cast<const char*>(nullptr))) {
        failure = "STALE_COMMAND";
      } else if (uxQueueMessagesWaiting(priorityStop) != 0) {
        failure = "STOP_PENDING";
      } else if (saveInvert) {
        ok = ServoControl::saveInvertMask(invertMask);
        failure = "INVERT_STORAGE";
      } else if (saveIdleRelease) {
        ok = ServoControl::saveIdleRelease(enabled, lyingReleaseSeconds);
        failure = "IDLE_RELEASE_STORAGE";
      } else if (tune != CalibrationAction::None) {
        Serial.printf("[CAL] %s servo=%d pulse=%d step=%d uptime_ms=%lu\n",
                      action, tuneServo, tunePulse, tuneStep, (unsigned long)millis());
        if (tune == CalibrationAction::Stand) failure = ServoControl::standForCalibration();
        else if (tune == CalibrationAction::Start) failure = ServoControl::startCalibration(tuneServo);
        else if (tune == CalibrationAction::Jog) failure = ServoControl::jogCalibration(tuneServo, tuneStep);
        else if (tune == CalibrationAction::Set) failure = ServoControl::setCalibrationPulse(tuneServo, tunePulse);
        else if (tune == CalibrationAction::SaveDanceSupport) failure = ServoControl::saveDanceSupport(tuneServo);
        else failure = ServoControl::saveCalibration(tuneServo, tuneValues);
        ok = failure == nullptr;
        const auto servo = ServoControl::status();
        Serial.printf("[CAL] %s servo=%d result=%s active_pulse=%d target_pulse=%d\n",
                      action, tuneServo, ok ? "ok" : failure, servo.calibrationPulse,
                      servo.calibrationTargetPulse);
      } else if (legServo) {
        failure = ServoControl::setLegPose(legServo, liftLeg);
        ok = failure == nullptr;
      } else {
        ok = routine ? ServoControl::play(routine, trial, hold, checkLeg, singleStep)
                     : ServoControl::moveGroup(angles, duration, hold);
        if (ok && ServoControl::isShowMotion(routine)) selectEyes(touchPageStatus().eyeStyle);
      }
      break;
    case Route::Stop:
      break;
    case Route::Alarm:
      ok = setDailyAlarm(hours * 60 + minutes, enabled);
      failure = "ALARM_STORAGE";
      break;
    case Route::Eyes:
      ok = selectEyes(style);
      failure = "EYES_BUSY";
      break;
  }
  receipt->status = ok ? "completed" : "failed";
  receipt->error = ok ? nullptr : failure;
  const bool publishesSettings = saveInvert || saveIdleRelease || tune != CalibrationAction::None;
  if (publishesSettings && session.load() == token) publishStatus(token);
  publishAck(id, receipt->status, receipt->error);
  if (!publishesSettings && session.load() == token) publishStatus(token);
}
}

void tick() {
  if (!client) {
    static uint32_t attemptedAt = 0;
    static bool announcedClockWait = false;
    if (WiFi.status() != WL_CONNECTED) return;
    if (time(nullptr) < 1704067200) {
      if (!announcedClockWait) {
        Serial.println("[MQTT] Waiting for NTP time before TLS connect");
        announcedClockWait = true;
      }
      return;
    }
    if (millis() - attemptedAt >= 5000) {
      attemptedAt = millis();
      if (!start()) Serial.println("[MQTT] Could not start. Check MqttCredentials.h and available memory.");
    }
    return;
  }
  const uint32_t token = session.load();
  if (!token || WiFi.status() != WL_CONNECTED) return;
  if (readySession != token) {
    readySession = token;
    memset(receipts, 0, sizeof(receipts));
    lastStop = {};
    lastStatus = millis() - STATUS_INTERVAL_MS;
    statusPublishFailed = false;
    // A quick reconnect must still clear any previously energized output.
    ServoControl::stop();
  }

  Message message{};
  if (xQueueReceive(priorityStop, &message, 0) == pdPASS) {
    handle(message, token);
  } else if (xQueueReceive(commands, &message, 0) == pdPASS) {
    handle(message, token);
  }

  const bool ringing = touchPageStatus().alarmRinging;
  if (lastAlarmRinging != ringing) {
    if (ringing && ServoControl::active()) ServoControl::stop();
    JsonDocument event;
    event["schema_version"] = 1;
    event["device_id"] = "robot01";
    event["event"] = ringing ? "started" : "dismissed";
    if (publish(ALARM_EVENT, event) >= 0) lastAlarmRinging = ringing;
  }
  if (session.load() == token && millis() - lastStatus >= STATUS_INTERVAL_MS) {
    publishStatus(token);
  }
}
}
