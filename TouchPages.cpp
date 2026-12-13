#include "TouchPages.h"
#include "ServoControl.h"
#include <Arduino.h>
#include <algorithm>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <time.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <DFRobotDFPlayerMini.h>
#include <esp_random.h>

extern Adafruit_ST7789 tft1;
extern Adafruit_ST7789 tft2;

namespace {

constexpr int TFT_WIDTH = 240;
constexpr int TFT_HEIGHT = 240;
constexpr uint32_t BLINK_DURATION = 150;
constexpr uint32_t LOOK_INTERVAL = 3200;
constexpr uint32_t BUTTON_REPEAT_DELAY_MS = 380;
constexpr uint32_t BUTTON_REPEAT_FAST_AFTER_MS = 1200;

enum class Page { Eyes, Clock, Alarm };
enum class AlarmField { Hour, Minute, Enabled };

struct Button {
  int pin;
  bool candidate = false;
  bool pressed = false;
  uint32_t changedAt = 0;
  uint32_t pressedAt = 0;
  uint32_t repeatAt = 0;
  bool repeating = false;
};

constexpr uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
  return ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3);
}

constexpr uint16_t BACKGROUND = rgb565(7, 4, 13);
constexpr uint16_t HIGHLIGHT = rgb565(255, 201, 182);

constexpr int MOOD_TOUCH_PIN = 35;  // Massmore IO7
constexpr int PAGE_TOUCH_PIN = 34;
constexpr int LEFT_BUTTON_PIN = 25;
constexpr int RIGHT_BUTTON_PIN = 27;
constexpr int ALARM_RX_PIN = 13;
constexpr int ALARM_TX_PIN = 14;
constexpr int TOUCH_ACTIVE_LEVEL = HIGH;
constexpr uint32_t TOUCH_STABLE_MS = 40;
constexpr uint32_t LONG_TOUCH_MS = 700;
constexpr uint32_t TOUCH_STARTUP_MS = 700;
constexpr uint32_t ALARM_RING_MS = 60000;
constexpr uint32_t SLIDE_MS = 640;
constexpr uint32_t SLIDE_FRAME_MS = 20;

constexpr time_t FIRST_VALID_TIME = 1704067200;  // 2024-01-01 UTC

Page currentPage = Page::Eyes;
Page incomingPage = Page::Eyes;
bool sliding = false;
int slideDirection = 1;
uint32_t slideStartedAt = 0;
uint32_t lastSlideFrameAt = 0;
struct TouchInput {
  int pin;
  bool candidate = false;
  bool pressed = false;
  uint32_t changedAt = 0;

  bool update(uint32_t now) {
    const bool active = digitalRead(pin) == TOUCH_ACTIVE_LEVEL;
    if (active != candidate) {
      candidate = active;
      changedAt = now;
    }
    if (candidate == pressed || now - changedAt < TOUCH_STABLE_MS) return false;
    pressed = candidate;
    return true;
  }
};

TouchInput moodTouch{MOOD_TOUCH_PIN};
TouchInput pageTouch{PAGE_TOUCH_PIN};
uint32_t touchReadyAt = 0;
uint32_t pagePressedAt = 0;
bool pageHoldHandled = true;
Button leftButton{LEFT_BUTTON_PIN};
Button rightButton{RIGHT_BUTTON_PIN};
uint8_t eyeStyle = 0;
char showEyeCue = 0;
bool eyeBlinking = false;
uint32_t blinkChanged = 0;
uint32_t nextBlink = 2500;
uint32_t lastLook = 0;
int lookX = 0;
int lookY = 0;
bool eyeDirty = true;
constexpr const char* EYE_NAMES[] = {"Normal", "Sweet", "Angry", "Crying", "Sad"};
constexpr unsigned EYE_COUNT = sizeof(EYE_NAMES) / sizeof(EYE_NAMES[0]);
Preferences preferences;
HardwareSerial alarmSerial(2);
DFRobotDFPlayerMini alarmPlayer;
constexpr uint16_t MINUTES_PER_DAY = 24 * 60;
constexpr uint16_t ALARM_ENABLED_BIT = 0x8000;
bool settingsReady = false;
uint16_t alarmMinute = 7 * 60;
uint16_t draftMinute = alarmMinute;
bool alarmEnabled = false;
bool draftEnabled = false;
bool editingAlarm = false;
AlarmField alarmField = AlarmField::Hour;
bool alarmRinging = false;
uint32_t alarmStartedAt = 0;
uint32_t lastAlarmDay = 0;
time_t lastClockSecond = -1;
time_t clockAtSlideStart = -1;
char clockTime[9] = "--:--:--";
char clockDate[11] = "----/--/--";

constexpr int BATCH_ROWS = 16;
uint16_t pixelTransfer[TFT_WIDTH * BATCH_ROWS];

struct SlideSnapshot {
  uint16_t* runs = nullptr;
  uint16_t rowStarts[TFT_HEIGHT + 1]{};
  uint16_t palette[16]{};
};

// The eye and text scenes use at most 16 colors per panel.
class SlideCanvas : public Adafruit_GFX {
 public:
  SlideCanvas() : Adafruit_GFX(TFT_WIDTH, TFT_HEIGHT) {}

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (x >= 0 && x < TFT_WIDTH && y >= 0 && y < TFT_HEIGHT) {
      uint8_t& packed = pixels[y][x / 2];
      const uint8_t index = findColor(color);
      packed = x & 1 ? (packed & 0x0F) | (index << 4) : (packed & 0xF0) | index;
    }
  }

  void fillScreen(uint16_t color) override {
    palette[0] = color;
    paletteSize = 1;
    lastIndex = 0;
    memset(pixels, 0, sizeof(pixels));
  }

  void cache(SlideSnapshot& snapshot) {
    constexpr size_t MAX_CACHE_BYTES = 10240;
    std::free(snapshot.runs);
    snapshot.runs = nullptr;
    const unsigned runCount = encodeRuns(snapshot, nullptr);
    const size_t bytes = runCount * sizeof(uint16_t);
    if (bytes > MAX_CACHE_BYTES) {
      return;
    }
    snapshot.runs = static_cast<uint16_t*>(std::malloc(bytes));
    if (snapshot.runs != nullptr) {
      memcpy(snapshot.palette, palette, sizeof(palette));
      encodeRuns(snapshot, snapshot.runs);
    }
  }

  void sendSlice(Adafruit_ST7789& display, int sourceX, int destX, int width,
                 int top = 0, int height = TFT_HEIGHT, const SlideSnapshot* snapshot = nullptr) {
    display.startWrite();
    display.setAddrWindow(destX, top, width, height);
    const int bottom = top + height;
    for (int y = top; y < bottom; y += BATCH_ROWS) {
      const int rows = min(BATCH_ROWS, bottom - y);
      uint16_t* output = pixelTransfer;
      for (int row = 0; row < rows; ++row) {
        if (snapshot != nullptr) {
          output = decodeRow(*snapshot, y + row, sourceX, width, output);
          continue;
        }
        const uint8_t* source = pixels[y + row];
        int x = sourceX;
        const int end = x + width;
        if (x & 1) {
          *output++ = palette[source[x++ / 2] >> 4];
        }
        for (; x + 1 < end; x += 2) {
          const uint8_t packed = source[x / 2];
          *output++ = palette[packed & 0x0F];
          *output++ = palette[packed >> 4];
        }
        if (x < end) {
          *output++ = palette[source[x / 2] & 0x0F];
        }
      }
      display.writePixels(pixelTransfer, rows * width);
    }
    display.endWrite();
  }

 private:
  uint8_t colorIndexAt(int y, int x) const {
    const uint8_t packed = pixels[y][x / 2];
    return (x & 1) ? packed >> 4 : packed & 0x0F;
  }

  unsigned encodeRuns(SlideSnapshot& snapshot, uint16_t* runs) const {
    unsigned count = 0;
    for (int y = 0; y < TFT_HEIGHT; ++y) {
      snapshot.rowStarts[y] = count;
      int start = 0;
      while (start < TFT_WIDTH) {
        const uint8_t color = colorIndexAt(y, start);
        int end = start + 1;
        while (end < TFT_WIDTH && colorIndexAt(y, end) == color) {
          ++end;
        }
        if (runs != nullptr) {
          runs[count] = ((end - start) << 4) | color;
        }
        ++count;
        start = end;
      }
    }
    snapshot.rowStarts[TFT_HEIGHT] = count;
    return count;
  }

  static uint16_t* decodeRow(const SlideSnapshot& snapshot, int y, int sourceX,
                             int width, uint16_t* output) {
    const int sliceEnd = sourceX + width;
    int x = 0;
    for (unsigned i = snapshot.rowStarts[y]; i < snapshot.rowStarts[y + 1] && x < sliceEnd; ++i) {
      const uint16_t run = snapshot.runs[i];
      const int end = x + (run >> 4);
      const int visible = min(end, sliceEnd) - max(x, sourceX);
      if (visible > 0) {
        std::fill_n(output, visible, snapshot.palette[run & 0x0F]);
        output += visible;
      }
      x = end;
    }
    return output;
  }

  uint8_t findColor(uint16_t color) {
    if (palette[lastIndex] == color) {
      return lastIndex;
    }
    for (unsigned i = 0; i < paletteSize; ++i) {
      if (palette[i] == color) {
        lastIndex = i;
        return lastIndex;
      }
    }
    if (paletteSize == PALETTE_CAPACITY) {
      return 0;
    }
    lastIndex = paletteSize++;
    palette[lastIndex] = color;
    return lastIndex;
  }

  static constexpr unsigned PALETTE_CAPACITY = 16;
  uint16_t palette[PALETTE_CAPACITY]{};
  unsigned paletteSize = 1;
  uint8_t lastIndex = 0;
  uint8_t pixels[TFT_HEIGHT][TFT_WIDTH / 2];
};

SlideCanvas slideCanvas;
SlideSnapshot slideFrames[4];

void clearSlideCache() {
  for (auto& frame : slideFrames) {
    std::free(frame.runs);
    frame.runs = nullptr;
  }
}

void drawStyledEye(Adafruit_GFX& display, bool right) {
  constexpr int cx = 120, cy = 120;
  constexpr uint16_t white = ST77XX_WHITE;
  constexpr uint16_t glint = rgb565(151, 235, 255);
  constexpr uint16_t irisColors[] = {
      rgb565(24, 32, 49), rgb565(129, 52, 86), rgb565(119, 64, 43),
      rgb565(27, 89, 139), rgb565(65, 64, 106)};
  const int mood = eyeStyle;
  const int mirror = right ? -1 : 1;
  display.fillScreen(ST77XX_BLACK);
  if (showEyeCue == 'c' || eyeBlinking) {
    display.fillRoundRect(65, 115, 110, 10, 5, white);
    return;
  }

  const int x = cx + lookX / 2;
  const int y = cy + lookY / 2 + (mood == 4 ? 7 : 0);
  display.fillCircle(cx, cy, 65, white);
  display.fillCircle(x, y, 48, irisColors[mood]);
  display.fillCircle(x - 17, y - 19, 12, white);
  display.fillCircle(x + 17, y + 16, 5, glint);

  if (mood == 1) {
    const uint16_t pink = rgb565(255, 156, 184);
    display.fillRoundRect(38, 156, 35, 14, 7, pink);
    display.fillRoundRect(167, 156, 35, 14, 7, pink);
    display.fillCircle(x + 19, y - 22, 6, pink);
    display.fillCircle(x + 29, y - 22, 6, pink);
    display.fillTriangle(x + 14, y - 21, x + 34, y - 21, x + 24, y - 9, pink);
  } else if (mood == 2 || mood == 4) {
    const int outsideY = mood == 2 ? 60 : 83;
    const int insideY = mood == 2 ? 83 : 60;
    const int outsideX = cx - mirror * 43;
    const int insideX = cx + mirror * 39;
    for (int dy = 0; dy < 8; ++dy) {
      display.drawLine(outsideX, outsideY + dy, insideX, insideY + dy, irisColors[mood]);
    }
  } else if (mood == 3) {
    const int tearX = cx - mirror * 53;
    display.fillTriangle(tearX, 151, tearX - 12, 177, tearX + 12, 177, glint);
    display.fillCircle(tearX, 178, 12, glint);
    display.fillCircle(tearX - 3, 176, 4, white);
  }
}

void updateEyeAnimation(uint32_t now) {
  if (eyeBlinking && now - blinkChanged >= BLINK_DURATION) {
    eyeBlinking = false;
    blinkChanged = now;
    nextBlink = random(1500, 5000);
    eyeDirty = true;
  } else if (!eyeBlinking && now - blinkChanged >= nextBlink) {
    eyeBlinking = true;
    blinkChanged = now;
    eyeDirty = true;
  }

  if (!eyeBlinking && now - lastLook >= LOOK_INTERVAL) {
    constexpr int X[] = {-12, 12, 0, 0, 0};
    constexpr int Y[] = {0, 0, -12, 12, 0};
    const int look = random(0, 5);
    lookX = X[look];
    lookY = Y[look];
    lastLook = now;
    eyeDirty = true;
  }
}
void centerText(Adafruit_GFX& display, const char* text, int y, uint8_t size, uint16_t color) {
  const int textWidth = static_cast<int>(strlen(text)) * 6 * size;  // Default GFX font
  display.setTextSize(size);
  display.setTextColor(color);
  display.setCursor((TFT_WIDTH - textWidth) / 2, y);
  display.print(text);
}

void drawClockValue(Adafruit_GFX& display, bool rightPanel) {
  const char* value = rightPanel ? clockDate : clockTime;
  display.fillRect(0, 96, TFT_WIDTH, 48, BACKGROUND);
  centerText(display, value, 106, rightPanel ? 3 : 4, ST77XX_WHITE);
}

void drawAlarm(Adafruit_GFX& display, bool rightPanel) {
  const uint16_t minutes = editingAlarm ? draftMinute : alarmMinute;
  const bool enabled = editingAlarm ? draftEnabled : alarmEnabled;
  display.fillScreen(BACKGROUND);
  if (rightPanel) {
    centerText(display, editingAlarm && alarmField == AlarmField::Enabled ? "[ ALARM ]" : "ALARM",
               36, 2, HIGHLIGHT);
    centerText(display, enabled ? "ON" : "OFF", 94, 4, ST77XX_WHITE);
    centerText(display, lastClockSecond < 0 ? "Waiting for time" : "Daily / UTC+7", 152, 2, HIGHLIGHT);
    centerText(display, editingAlarm ? "Hold T2: save" : "Hold T2: edit", 192, 2, HIGHLIGHT);
  } else {
    char text[6];
    const unsigned hour = minutes / 60;
    const unsigned minute = minutes % 60;
    snprintf(text, sizeof(text), "%02u:%02u", hour, minute);
    centerText(display, editingAlarm ? "SET ALARM" : "WAKE TIME", 36, 2, HIGHLIGHT);
    centerText(display, text, 94, 5, ST77XX_WHITE);
    if (editingAlarm && alarmField != AlarmField::Enabled) {
      display.fillRect(alarmField == AlarmField::Hour ? 45 : 135, 139, 54, 3, HIGHLIGHT);
    }
    centerText(display, editingAlarm ? "T2: next field" : "T2: next page", 192, 2, HIGHLIGHT);
  }
}

void drawPage(Adafruit_GFX& display, Page page, bool rightPanel) {
  switch (page) {
    case Page::Eyes:
      drawStyledEye(display, rightPanel);
      break;
    case Page::Clock:
      display.fillScreen(BACKGROUND);
      centerText(display, rightPanel ? "DATE" : "THAILAND TIME", 42, 2, HIGHLIGHT);
      drawClockValue(display, rightPanel);
      if (!rightPanel) {
        centerText(display, "UTC+7", 168, 2, HIGHLIGHT);
      }
      break;
    case Page::Alarm:
      drawAlarm(display, rightPanel);
      break;
  }
}

void drawCurrentPage() {
  drawPage(tft1, currentPage, false);
  drawPage(tft2, currentPage, true);
}

void drawEyeFrame() {
  if (showEyeCue == 'c') {
    eyeDirty = false;
    return;
  }
  drawStyledEye(slideCanvas, false);
  slideCanvas.sendSlice(tft1, 35, 35, 170, 35, 170);
  drawStyledEye(slideCanvas, true);
  slideCanvas.sendSlice(tft2, 35, 35, 170, 35, 170);
  eyeDirty = false;
}

void drawSlideFrame(int offset) {
  // Treat the pair of panels as one 480-pixel viewport.
  for (int slot = 0; slot < 4; ++slot) {
    const int incomingShift = slot >= 2 && slideDirection < 0 ? -4 * TFT_WIDTH : 0;
    const int left = slot * TFT_WIDTH + incomingShift - slideDirection * offset;
    const int right = left + TFT_WIDTH;
    if (right <= 0 || left >= 2 * TFT_WIDTH) {
      continue;
    }
    const SlideSnapshot* snapshot = &slideFrames[slot];
    if (snapshot->runs == nullptr) {
      drawPage(slideCanvas, slot < 2 ? currentPage : incomingPage, (slot % 2) != 0);
      snapshot = nullptr;
    }
    for (int panel = 0; panel < 2; ++panel) {
      const int panelLeft = panel * TFT_WIDTH;
      const int panelRight = panelLeft + TFT_WIDTH;
      const int start = max(left, panelLeft);
      const int end = min(right, panelRight);
      if (end > start) {
        slideCanvas.sendSlice(panel == 0 ? tft1 : tft2, start - left, start - panelLeft,
                              end - start, 0, TFT_HEIGHT, snapshot);
      }
    }
  }
}

int slideOffset(uint32_t elapsed) {
  const float progress = static_cast<float>(elapsed) / SLIDE_MS;
  const float eased = progress * progress * (3.0f - 2.0f * progress);
  return static_cast<int>(2 * TFT_WIDTH * eased + 0.5f);
}

void startPageMove(int direction) {
  if (sliding) {
    return;
  }
  constexpr int PAGE_COUNT = 3;
  incomingPage = static_cast<Page>((static_cast<int>(currentPage) + direction + PAGE_COUNT) % PAGE_COUNT);
  clockAtSlideStart = lastClockSecond;
  for (int slot = 0; slot < 4; ++slot) {
    drawPage(slideCanvas, slot < 2 ? currentPage : incomingPage, (slot % 2) != 0);
    slideCanvas.cache(slideFrames[slot]);
  }
  slideDirection = direction;
  sliding = true;
  slideStartedAt = millis();
  lastSlideFrameAt = slideStartedAt;
}

void showAlarmAlert(uint32_t now) {
  alarmRinging = true;
  alarmStartedAt = now;
  sliding = false;
  clearSlideCache();
  alarmPlayer.volume(50);
  alarmPlayer.loop(1);
  tft1.fillScreen(BACKGROUND);
  tft2.fillScreen(BACKGROUND);
  centerText(tft1, "WAKE UP!", 108, 4, HIGHLIGHT);
  centerText(tft2, "Tap to dismiss", 112, 2, ST77XX_WHITE);
}

void dismissAlarm() {
  alarmPlayer.stop();
  alarmRinging = false;
  drawCurrentPage();
}

void handlePageTap() {
  if (alarmRinging) {
    dismissAlarm();
  } else if (editingAlarm) {
    alarmField = static_cast<AlarmField>((static_cast<int>(alarmField) + 1) % 3);
    drawCurrentPage();
  } else {
    startPageMove(1);
  }
}

void handleAlarmHold() {
  if (sliding || currentPage != Page::Alarm || alarmRinging) return;
  if (editingAlarm) {
    if (!setDailyAlarm(draftMinute, draftEnabled)) {
      Serial.println("Could not save alarm to flash.");
      return;
    }
  } else {
    draftMinute = alarmMinute;
    draftEnabled = alarmEnabled;
    alarmField = AlarmField::Hour;
  }
  editingAlarm = !editingAlarm;
  drawCurrentPage();
}

void updateTouch(uint32_t now) {
  const bool moodChanged = moodTouch.update(now);
  const bool pageChanged = pageTouch.update(now);

  if (moodChanged && moodTouch.pressed) {
    Serial.println("[Touch 1] pressed");
    if (alarmRinging) {
      dismissAlarm();
    } else if (!editingAlarm && selectEyes((eyeStyle + 1) % EYE_COUNT)) {
      pageHoldHandled = true;
      Serial.printf("[Eyes] Mood: %s\n", EYE_NAMES[eyeStyle]);
    }
  }

  if (pageChanged && pageTouch.pressed) {
    Serial.println("[Touch 2] pressed");
    pagePressedAt = pageTouch.changedAt;
    pageHoldHandled = sliding;
    if (alarmRinging || (!sliding && currentPage != Page::Alarm)) {
      pageHoldHandled = true;
      handlePageTap();
    }
  } else if (pageChanged && !pageHoldHandled) {
    pageHoldHandled = true;
    if (pageTouch.changedAt - pagePressedAt >= LONG_TOUCH_MS) {
      handleAlarmHold();
    } else {
      handlePageTap();
    }
  }
  if (pageTouch.pressed && pageTouch.candidate && !pageHoldHandled &&
      now - pagePressedAt >= LONG_TOUCH_MS) {
    pageHoldHandled = true;
    handleAlarmHold();
  }
}

bool buttonPressed(Button& button, uint32_t now, bool allowRepeat) {
  const bool pressed = digitalRead(button.pin) == LOW;
  if (pressed != button.candidate) {
    button.candidate = pressed;
    button.changedAt = now;
  }
  if (button.pressed != button.candidate && now - button.changedAt >= TOUCH_STABLE_MS) {
    button.pressed = button.candidate;
    button.repeating = button.pressed && allowRepeat;
    button.pressedAt = now;
    button.repeatAt = now + BUTTON_REPEAT_DELAY_MS;
    return button.pressed;
  }
  if (!allowRepeat) {
    button.repeating = false;
  }
  if (button.repeating && button.candidate && static_cast<int32_t>(now - button.repeatAt) >= 0) {
    button.repeatAt = now + (now - button.pressedAt >= BUTTON_REPEAT_FAST_AFTER_MS ? 55 : 120);
    return true;
  }
  return false;
}

void updateButtons(uint32_t now) {
  const bool repeat = editingAlarm && !alarmRinging && alarmField != AlarmField::Enabled;
  const bool left = buttonPressed(leftButton, now, repeat);
  const bool right = buttonPressed(rightButton, now, repeat);
  if (left == right) {
    return;
  }
  if (alarmRinging) {
    dismissAlarm();
    return;
  }
  const int direction = right ? 1 : -1;
  if (!editingAlarm) {
    startPageMove(direction);
    return;
  }
  switch (alarmField) {
    case AlarmField::Hour:
      draftMinute = (draftMinute + MINUTES_PER_DAY + direction * 60) % MINUTES_PER_DAY;
      break;
    case AlarmField::Minute: {
      const int minute = (draftMinute % 60 + 60 + direction) % 60;
      draftMinute = draftMinute / 60 * 60 + minute;
      break;
    }
    case AlarmField::Enabled:
      draftEnabled = !draftEnabled;
      break;
  }
  if (alarmField == AlarmField::Enabled) {
    drawAlarm(tft2, true);
  } else {
    drawAlarm(tft1, false);
  }
}

void updateClock() {
  const time_t now = time(nullptr);
  if (now < FIRST_VALID_TIME || now == lastClockSecond) {
    return;
  }
  struct tm localTime{};
  if (!localtime_r(&now, &localTime)) {
    return;
  }
  const bool firstSync = lastClockSecond == -1;
  lastClockSecond = now;
  strftime(clockTime, sizeof(clockTime), "%H:%M:%S", &localTime);
  strftime(clockDate, sizeof(clockDate), "%Y/%m/%d", &localTime);
  const uint32_t day = static_cast<uint32_t>((now + 7 * 3600) / 86400);
  if (alarmEnabled && !alarmRinging && day != lastAlarmDay &&
      localTime.tm_hour * 60 + localTime.tm_min == alarmMinute) {
    lastAlarmDay = day;
    showAlarmAlert(millis());
  } else if (!alarmRinging && !sliding && currentPage == Page::Clock) {
    drawClockValue(tft1, false);
    drawClockValue(tft2, true);
  } else if (firstSync && !alarmRinging && !sliding && currentPage == Page::Alarm) {
    drawCurrentPage();
  }
}

}  // namespace

TouchPageStatus touchPageStatus() {
  return {alarmMinute, alarmEnabled, alarmRinging, eyeStyle};
}

bool setDailyAlarm(uint16_t minutes, bool enabled) {
  if (minutes >= MINUTES_PER_DAY) return false;
  if (minutes != alarmMinute || enabled != alarmEnabled) {
    const uint16_t value = minutes | (enabled ? ALARM_ENABLED_BIT : 0);
    if (!settingsReady || preferences.putUShort("daily", value) != sizeof(value)) return false;
    alarmMinute = minutes;
    alarmEnabled = enabled;
  }
  if (!enabled && alarmRinging) dismissAlarm();
  if (!alarmRinging && !sliding && currentPage == Page::Alarm) drawCurrentPage();
  return true;
}

bool selectEyes(uint8_t style) {
  if (style >= EYE_COUNT || alarmRinging) return false;
  eyeStyle = style;
  const uint32_t now = millis();
  eyeBlinking = false;
  lookX = lookY = 0;
  blinkChanged = lastLook = now;
  nextBlink = random(1500, 5000);
  eyeDirty = true;
  editingAlarm = false;
  sliding = false;
  clearSlideCache();
  currentPage = Page::Eyes;
  drawCurrentPage();
  return true;
}

void enterTouchPages() {
  pinMode(MOOD_TOUCH_PIN, INPUT);
  pinMode(PAGE_TOUCH_PIN, INPUT);
  pinMode(LEFT_BUTTON_PIN, INPUT_PULLUP);
  pinMode(RIGHT_BUTTON_PIN, INPUT_PULLUP);
  settingsReady = preferences.begin("pawbo-alarm", false);
  if (settingsReady) {
    const uint16_t saved = preferences.getUShort("daily", alarmMinute);
    const uint16_t minutes = saved & ~ALARM_ENABLED_BIT;
    if (minutes < MINUTES_PER_DAY) {
      alarmMinute = minutes;
      alarmEnabled = (saved & ALARM_ENABLED_BIT) != 0;
    }
  }
  alarmSerial.begin(9600, SERIAL_8N1, ALARM_RX_PIN, ALARM_TX_PIN);
  alarmPlayer.begin(alarmSerial, false, false);
  randomSeed(esp_random());
  touchReadyAt = millis() + TOUCH_STARTUP_MS;
  moodTouch.candidate = moodTouch.pressed = digitalRead(moodTouch.pin) == TOUCH_ACTIVE_LEVEL;
  pageTouch.candidate = pageTouch.pressed = digitalRead(pageTouch.pin) == TOUCH_ACTIVE_LEVEL;
  selectEyes(eyeStyle);
}

void tickTouchPages() {
  updateClock();
  const uint32_t inputTime = millis();
  if (static_cast<int32_t>(inputTime - touchReadyAt) >= 0) updateTouch(inputTime);
  updateButtons(millis());
  const uint32_t now = millis();
  const char nextEyeCue = ServoControl::status().motionEyeCue;
  if (nextEyeCue != showEyeCue) {
    showEyeCue = nextEyeCue;
    if (!alarmRinging && !sliding && currentPage == Page::Eyes) drawCurrentPage();
  }
  if (alarmRinging) {
    if (millis() - alarmStartedAt >= ALARM_RING_MS) {
      dismissAlarm();
    }
  } else if (sliding) {
    const uint32_t elapsed = now - slideStartedAt;
    if (elapsed >= SLIDE_MS) {
      drawSlideFrame(2 * TFT_WIDTH);
      clearSlideCache();
      currentPage = incomingPage;
      sliding = false;
      if (currentPage == Page::Eyes) {
        drawCurrentPage();
      } else if (currentPage == Page::Clock && clockAtSlideStart != lastClockSecond) {
        drawClockValue(tft1, false);
        drawClockValue(tft2, true);
      } else if (currentPage == Page::Alarm && clockAtSlideStart < 0 && lastClockSecond >= 0) {
        drawAlarm(tft2, true);
      }
    } else if (now - lastSlideFrameAt >= SLIDE_FRAME_MS) {
      lastSlideFrameAt = now;
      drawSlideFrame(slideOffset(elapsed));
    }
  } else if (currentPage == Page::Eyes) {
    updateEyeAnimation(now);
    if (eyeDirty) drawEyeFrame();
  }
}
