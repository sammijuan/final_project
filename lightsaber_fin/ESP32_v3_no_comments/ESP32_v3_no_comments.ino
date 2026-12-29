#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "esp_system.h"
#include <Adafruit_NeoPixel.h>

#define PIN_DF_RX   16
#define PIN_DF_TX   17
#define PIN_BTN     18
#define PIN_SDA     21
#define PIN_SCL     23
#define PIN_LED      2
#define PIN_MOSFET   5
#define PIN_PIXEL    4
#define PIN_DF_BUSY -1

enum : uint8_t { T_NONE = 0, T_IGNITE = 1, T_HUM = 2, T_SWING = 3, T_CLASH = 4, T_RETRACT = 5 };

uint32_t TRACK_LEN_MS[6] = {
  0,
  1330,
  48500,
  950,
  630,
  1100
};

const uint8_t  VOLUME_PRESET[3]  = {22, 26, 30};
const uint8_t  DF_PLAY_CMD       = 0x12;
const bool     DF_USE_CHECKSUM   = true;
const bool     DF_USE_FINISH_MSG = true;
const uint32_t DF_CMD_GAP_MS     = 150;
const uint32_t DF_BOOT_WAIT_MS   = 2500;
const uint32_t FINISH_GUARD_MS   = 350;
const uint32_t END_MARGIN_MS     = 200;
const bool     DF_STATUS_POLL    = false;

struct Sens { const char* name; float swingOnDps; float swingRearmDps; float clashJerkG; };
const Sens SENS[3] = {

  { "低",   300.0f,          130.0f,       2.2f },
  { "中",   200.0f,           90.0f,       1.4f },
  { "高",   140.0f,           60.0f,       0.9f },
};
const uint32_t SWING_COOLDOWN_MS          = 600;
const uint32_t CLASH_COOLDOWN_MS          = 300;
const uint32_t SWING_BLOCK_AFTER_CLASH_MS = 250;
const uint32_t SAMPLE_US                  = 2000;
const uint32_t I2C_HZ                     = 400000;
const float    ACC_LSB_PER_G              = 4096.0f;
const float    GYR_LSB_PER_DPS            = 16.4f;
uint8_t        MPU_ADDR                   = 0x68;

const uint32_t BTN_DEBOUNCE_MS = 25;
const uint32_t HOLD_VOLUME_MS  = 1500;
const uint32_t HOLD_SENS_MS    = 4000;
const uint32_t DOUBLE_CLICK_MS = 300;
const uint32_t COLOR_HOLD_MS   = 700;
const uint32_t COLOR_STEP_MS   = 900;

#define NUM_LEDS 125
const uint8_t  STRIPS_IN_PARALLEL = 2;
const bool     BLADE_REVERSED     = false;
const uint8_t  BLADE_BRIGHTNESS   = 255;

const float    MAX_STRIP_MA       = 450;
const uint32_t FRAME_MS           = 16;
const float    HUM_LEVEL          = 0.80f;
const float    IGN_TRAIL          = 0.45f;
const uint32_t IGN_SHOOT_MS       = 420;
const uint32_t IGN_BRIGHT_MS      = 800;
const uint32_t RETRACT_ANIM_MS    = 900;
const uint32_t SWING_FX_MS        = 450;
const uint32_t CLASH_FX_MS        = 280;

enum SaberState : uint8_t { ST_OFF, ST_IGNITING, ST_ON, ST_RETRACTING };
SaberState state = ST_OFF;
uint32_t   stateSince = 0;

uint8_t volIdx  = 2;
uint8_t sensIdx = 1;
bool    plotOn  = false;
bool    bootDone = false;

Preferences prefs;

struct Stats {
  uint32_t boots, brownouts, swings, clashes, mpuFaults, dfReboots, dfErrors, dfSilence, ignites;
};
Stats st = {}, stSaved = {};
bool  statsDirty = false;
uint32_t lastStatsSave = 0;

uint8_t  ovPulses = 0;
uint16_t ovOn = 0, ovOff = 0;
uint32_t ovStart = 0;
bool     mpuOk = false;

void ledEvent(uint8_t n, uint16_t onMs, uint16_t offMs) {
  ovPulses = n; ovOn = onMs; ovOff = offMs; ovStart = millis();
}

void ledUpdate(uint32_t now) {
  bool lvl;
  if (!mpuOk && state == ST_OFF) {
    lvl = (now / 60) % 2;
  } else if (!mpuOk && state == ST_ON) {
    lvl = (now % 1000) >= 120;
  } else {
    bool dominant = (state == ST_ON);
    switch (state) {
      case ST_OFF: lvl = (now % 2000) < 40; break;
      case ST_ON:  lvl = true; break;
      default:     lvl = (now / 125) % 2; break;
    }
    if (ovPulses) {
      uint32_t t = now - ovStart, period = (uint32_t)ovOn + ovOff;
      if (t / period >= ovPulses) ovPulses = 0;
      else lvl = ((t % period) < ovOn) ? !dominant : dominant;
    }
  }
  digitalWrite(PIN_LED, lvl ? HIGH : LOW);
}

#define SAVE_KEY(field) if (st.field != stSaved.field) { prefs.putUInt(#field, st.field); stSaved.field = st.field; }
void saveStats() {
  SAVE_KEY(boots) SAVE_KEY(brownouts) SAVE_KEY(swings) SAVE_KEY(clashes)
  SAVE_KEY(mpuFaults) SAVE_KEY(dfReboots) SAVE_KEY(dfErrors) SAVE_KEY(dfSilence) SAVE_KEY(ignites)
  statsDirty = false;
  lastStatsSave = millis();
}
#define LOAD_KEY(field) st.field = prefs.getUInt(#field, 0);
void loadAll() {
  LOAD_KEY(boots) LOAD_KEY(brownouts) LOAD_KEY(swings) LOAD_KEY(clashes)
  LOAD_KEY(mpuFaults) LOAD_KEY(dfReboots) LOAD_KEY(dfErrors) LOAD_KEY(dfSilence) LOAD_KEY(ignites)
  stSaved = st;
  volIdx  = prefs.getUChar("vol", 2);  if (volIdx > 2)  volIdx = 2;
  sensIdx = prefs.getUChar("sens", 1); if (sensIdx > 2) sensIdx = 1;
}
void clearStats() {
  Stats z = {};
  st = z;
  stSaved.boots = 1;
  stSaved.brownouts = stSaved.swings = stSaved.clashes = 1;
  stSaved.mpuFaults = stSaved.dfReboots = stSaved.dfErrors = stSaved.dfSilence = stSaved.ignites = 1;
  saveStats();
  Serial.println(F("[黑盒子] 已清除"));
}
void printStats() {
  Serial.println(F("========== 黑盒子紀錄（累積，含電池測試期間） =========="));
  Serial.printf("開機次數            : %lu\n", (unsigned long)st.boots);
  Serial.printf("欠壓重置(brownout)  : %lu   ← >0 代表供電有壓降，ESP32 曾被拉到重開\n", (unsigned long)st.brownouts);
  Serial.printf("按鈕開劍次數        : %lu   ← 用電池時按過按鈕卻是 0 = 按鈕沒被讀到\n", (unsigned long)st.ignites);
  Serial.printf("開劍中揮動觸發      : %lu\n", (unsigned long)st.swings);
  Serial.printf("開劍中打擊觸發      : %lu\n", (unsigned long)st.clashes);
  Serial.printf("MPU6050 故障/重連   : %lu   ← >0 多半是 3V3 掉電或 I2C 線接觸不良\n", (unsigned long)st.mpuFaults);
  Serial.printf("DFPlayer 自行重開   : %lu   ← >0 代表大音量時 5V 掉下去\n", (unsigned long)st.dfReboots);
  Serial.printf("DFPlayer 回報錯誤   : %lu\n", (unsigned long)st.dfErrors);
  Serial.printf("開劍中斷音自動接回  : %lu   ← >0 代表模組曾無聲（接觸不良或壓降）\n", (unsigned long)st.dfSilence);
  Serial.printf("目前音量 %u / 靈敏度 %s\n", VOLUME_PRESET[volIdx], SENS[sensIdx].name);
  Serial.println(F("========================================================="));
}

void bladeIgnite(uint32_t now);
void bladeRetract(uint32_t now);
struct DfCmd { uint8_t cmd; uint16_t param; };
DfCmd    dfQ[8];
uint8_t  dfQn = 0;
uint32_t dfLastSend = 0;
uint32_t dfLastPlaySent = 0;
bool     dfOnline = false;
uint8_t  curTrack = T_NONE;
uint32_t curTrackEnd = 0;

void dfSendRaw(uint8_t cmd, uint16_t param) {
  uint8_t f[10] = {0x7E, 0xFF, 0x06, cmd, 0x00, (uint8_t)(param >> 8), (uint8_t)(param & 0xFF), 0, 0, 0xEF};
  if (DF_USE_CHECKSUM) {
    uint16_t sum = 0;
    for (int i = 1; i < 7; i++) sum += f[i];
    uint16_t chk = (uint16_t)(0 - sum);
    f[7] = chk >> 8; f[8] = chk & 0xFF; f[9] = 0xEF;
    Serial2.write(f, 10);
  } else {
    f[7] = 0xEF;
    Serial2.write(f, 8);
  }
}

bool isPlayCmd(uint8_t c) { return c == DF_PLAY_CMD || c == 0x16; }

void dfEnqueue(uint8_t cmd, uint16_t param) {
  if (isPlayCmd(cmd)) {
    uint8_t j = 0;
    for (uint8_t i = 0; i < dfQn; i++) if (!isPlayCmd(dfQ[i].cmd)) dfQ[j++] = dfQ[i];
    dfQn = j;
  } else if (cmd == 0x06) {
    for (uint8_t i = 0; i < dfQn; i++) if (dfQ[i].cmd == 0x06) { dfQ[i].param = param; return; }
  }
  if (dfQn < 8) { dfQ[dfQn].cmd = cmd; dfQ[dfQn].param = param; dfQn++; }
}

uint8_t dfPendingTrack() {
  for (uint8_t i = 0; i < dfQn; i++) if (dfQ[i].cmd == DF_PLAY_CMD) return (uint8_t)dfQ[i].param;
  return T_NONE;
}
bool dfPlayPending() {
  for (uint8_t i = 0; i < dfQn; i++) if (isPlayCmd(dfQ[i].cmd)) return true;
  return false;
}

void dfService(uint32_t now) {
  if (!dfQn || now - dfLastSend < DF_CMD_GAP_MS) return;
  DfCmd c = dfQ[0];
  for (uint8_t i = 1; i < dfQn; i++) dfQ[i - 1] = dfQ[i];
  dfQn--;
  dfSendRaw(c.cmd, c.param);
  dfLastSend = now;
  if (c.cmd == DF_PLAY_CMD) {
    curTrack = (uint8_t)c.param;
    dfLastPlaySent = now;
    uint32_t len = (c.param <= 5) ? TRACK_LEN_MS[c.param] : 1000;
    curTrackEnd = now + len + (DF_USE_FINISH_MSG ? END_MARGIN_MS : 0);
    if (c.param == T_IGNITE  && state == ST_IGNITING)   bladeIgnite(now);
    if (c.param == T_RETRACT && state == ST_RETRACTING) bladeRetract(now);
  } else if (c.cmd == 0x16) {
    curTrack = T_NONE;
  }
}

void dfOnFrame(uint8_t cmd, uint16_t param, uint32_t now) {
  switch (cmd) {
    case 0x3C: case 0x3D: case 0x3E:
      if (DF_USE_FINISH_MSG && curTrack != T_NONE && now - dfLastPlaySent > FINISH_GUARD_MS)
        curTrackEnd = now;
      break;
    case 0x3F:
      dfOnline = true;
      if (bootDone) {
        st.dfReboots++; statsDirty = true;
        dfEnqueue(0x06, VOLUME_PRESET[volIdx]);
        curTrack = T_NONE;
        Serial.println(F("[DF] 模組自行重開！（多半是 5V 壓降）"));
      }
      break;
    case 0x42:
      if (state == ST_ON && (param & 0xFF) == 0 && now - dfLastPlaySent > 800 && !dfPlayPending()) {
        curTrack = T_NONE;
        st.dfSilence++; statsDirty = true;
        Serial.println(F("[DF] 偵測到無聲 → 自動接回嗡嗡聲"));
      }
      break;
    case 0x40:
      st.dfErrors++; statsDirty = true;
      Serial.printf("[DF] 錯誤碼 %u\n", param);
      break;
    default: break;
  }
}

uint8_t dfRx[10];
uint8_t dfRxN = 0;
void dfPoll(uint32_t now) {
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (dfRxN == 0 && b != 0x7E) continue;
    dfRx[dfRxN++] = b;
    if (dfRxN == 8 && b == 0xEF) {
      dfOnFrame(dfRx[3], (dfRx[5] << 8) | dfRx[6], now); dfRxN = 0;
    } else if (dfRxN == 10) {
      if (b == 0xEF) dfOnFrame(dfRx[3], (dfRx[5] << 8) | dfRx[6], now);
      dfRxN = 0;
    }
  }
}

Adafruit_NeoPixel strip(NUM_LEDS, PIN_PIXEL, NEO_GRB + NEO_KHZ800);

struct RGB { uint8_t r, g, b; const char* name; };
const RGB COLORS[] = {
  {  0,  90, 255, "藍" }, {  0, 255,  40, "綠" }, { 255,   0,   0, "紅" },
  { 150,   0, 255, "紫" }, { 255, 140,   0, "橘" }, {  0, 220, 220, "青" }, { 255, 255, 255, "白" },
};
const uint8_t NUM_COLORS = sizeof(COLORS) / sizeof(COLORS[0]);
const uint8_t DEFAULT_COLOR = 1;
uint8_t colorIdx = DEFAULT_COLOR;

enum BladeMode : uint8_t { B_OFF, B_IGNITE, B_ON, B_RETRACT };
BladeMode bladeMode = B_OFF;
uint32_t  bladeT0 = 0;
uint32_t  lastFrame = 0;
uint32_t  swingAt = 0, clashAt = 0;
bool      bladeDark = true;

float lvl[NUM_LEDS];
float wht[NUM_LEDS];

inline float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
inline float smooth(float x)  { x = clamp01(x); return x * x * (3 - 2 * x); }

void bladeIgnite(uint32_t now) {
  digitalWrite(PIN_MOSFET, HIGH);
  bladeMode = B_IGNITE; bladeT0 = now; bladeDark = false;
}
void bladeRetract(uint32_t now) {
  if (bladeMode == B_OFF) return;
  bladeMode = B_RETRACT; bladeT0 = now;
}
void bladeSwing() { swingAt = millis(); }
void bladeClash() { clashAt = millis(); }

void bladePush() {

  static uint8_t buf[NUM_LEDS][3];

  static float cr = -1, cg = 0, cb = 0;
  const RGB& tc = COLORS[colorIdx];
  if (cr < 0 || bladeMode == B_IGNITE) { cr = tc.r; cg = tc.g; cb = tc.b; }
  else { cr += (tc.r - cr) * 0.18f; cg += (tc.g - cg) * 0.18f; cb += (tc.b - cb) * 0.18f; }
  struct { float r, g, b; } c = { cr, cg, cb };
  uint32_t sum = 0;
  for (int i = 0; i < NUM_LEDS; i++) {
    float L = lvl[i] * lvl[i];
    float w = wht[i];
    float k = L * (BLADE_BRIGHTNESS / 255.0f);
    uint8_t r = (uint8_t)(k * (c.r + (255 - c.r) * w));
    uint8_t g = (uint8_t)(k * (c.g + (255 - c.g) * w));
    uint8_t b = (uint8_t)(k * (c.b + (255 - c.b) * w));
    buf[i][0] = r; buf[i][1] = g; buf[i][2] = b;
    sum += r + g + b;
  }
  float idleMa = NUM_LEDS * STRIPS_IN_PARALLEL * 0.8f;
  float lightMa = sum * (20.0f / 255.0f) * STRIPS_IN_PARALLEL;
  float budget = MAX_STRIP_MA - idleMa; if (budget < 0) budget = 0;
  float scale = (lightMa > budget) ? (budget / lightMa) : 1.0f;
  for (int i = 0; i < NUM_LEDS; i++) {
    int p = BLADE_REVERSED ? (NUM_LEDS - 1 - i) : i;
    strip.setPixelColor(p, (uint8_t)(buf[i][0] * scale), (uint8_t)(buf[i][1] * scale), (uint8_t)(buf[i][2] * scale));
  }
  strip.show();
}

void bladeService(uint32_t now) {
  if (now - lastFrame < FRAME_MS) return;
  lastFrame = now;

  if (state == ST_OFF && (bladeMode == B_ON || bladeMode == B_IGNITE)) bladeRetract(now);

  if (bladeMode == B_OFF) {
    if (!bladeDark) {
      strip.clear(); strip.show();
      digitalWrite(PIN_MOSFET, LOW);
      bladeDark = true;
    }
    return;
  }

  const int   N = NUM_LEDS;
  const float hum = HUM_LEVEL;
  uint32_t t = now - bladeT0;

  if (bladeMode == B_IGNITE) {
    if (t < IGN_SHOOT_MS) {

      float u = (float)t / IGN_SHOOT_MS;
      float head = u * u * (N - 1 + 6);
      for (int i = 0; i < N; i++) {
        float d = head - i;
        if (d < 0)       { lvl[i] = 0;       wht[i] = 0; }
        else if (d < 6)  { lvl[i] = 1.0f;    wht[i] = 0.6f * (1 - d / 6); }
        else             { lvl[i] = IGN_TRAIL; wht[i] = 0; }
      }
    } else if (t < IGN_SHOOT_MS + IGN_BRIGHT_MS) {

      float u = (float)(t - IGN_SHOOT_MS) / IGN_BRIGHT_MS;
      for (int i = 0; i < N; i++) {
        float fromTip = (float)(N - 1 - i) / (N - 1);
        float p = smooth((u - 0.55f * fromTip) / 0.45f);
        lvl[i] = IGN_TRAIL + (hum - IGN_TRAIL) * p;
        wht[i] = 0.35f * (1 - p) * p * 4 * 0.5f;
      }
    } else {
      bladeMode = B_ON;
    }
  }

  if (bladeMode == B_ON) {

    float flick = 0.04f * sinf(now * 0.011f) + 0.025f * sinf(now * 0.037f + 1.3f);
    float sw = 1.0f - clamp01((now - swingAt) / (float)SWING_FX_MS);
    if (now - swingAt > SWING_FX_MS) sw = 0;
    float cl = 1.0f - clamp01((now - clashAt) / (float)CLASH_FX_MS);
    if (now - clashAt > CLASH_FX_MS) cl = 0;
    for (int i = 0; i < N; i++) {
      float ripple = 0.03f * sinf(now * 0.02f - i * 0.35f);
      float L = hum + flick + ripple + (1.0f - hum) * sw * 0.9f;
      lvl[i] = clamp01(cl > 0 ? 1.0f : L);
      wht[i] = cl * cl * 0.9f + sw * 0.12f;
    }
  }

  if (bladeMode == B_RETRACT) {
    if (t >= RETRACT_ANIM_MS) {
      for (int i = 0; i < N; i++) { lvl[i] = 0; wht[i] = 0; }
      bladePush();
      bladeMode = B_OFF;
      return;
    }

    float u = (float)t / RETRACT_ANIM_MS;
    float edge = (1.0f - u * (2 - u)) * (N + 3);
    for (int i = 0; i < N; i++) {
      float d = edge - i;
      if (d <= 0)      { lvl[i] = 0;   wht[i] = 0; }
      else if (d < 3)  { lvl[i] = 1.0f; wht[i] = 0.4f; }
      else             { lvl[i] = hum; wht[i] = 0; }
    }
  }

  bladePush();
}

void cycleColorLive() {
  colorIdx = (colorIdx + 1) % NUM_COLORS;
  bladeSwing();
  ledEvent(1, 80, 80);
  Serial.printf("[設定] 劍刃顏色 → %s\n", COLORS[colorIdx].name);
}
void saveColor() { prefs.putUChar("col", colorIdx); }

void cycleColor() {
  colorIdx = (colorIdx + 1) % NUM_COLORS;
  prefs.putUChar("col", colorIdx);
  Serial.printf("[設定] 劍刃顏色 = %s\n", COLORS[colorIdx].name);
}

void setState(SaberState s) { state = s; stateSince = millis(); }

void ignite() {
  setState(ST_IGNITING);
  st.ignites++; statsDirty = true;
  dfEnqueue(DF_PLAY_CMD, T_IGNITE);
  Serial.println(F("[劍] 開劍"));
}

void retract() {
  setState(ST_RETRACTING);
  dfEnqueue(DF_PLAY_CMD, T_RETRACT);
  Serial.println(F("[劍] 關劍"));
}

void onClipEnded(uint8_t t) {
  if (t == T_IGNITE && state == ST_IGNITING) setState(ST_ON);
  else if (t == T_RETRACT && state == ST_RETRACTING) { setState(ST_OFF); saveStats(); }
}

void audioService(uint32_t now) {
  if (curTrack != T_NONE && (int32_t)(now - curTrackEnd) >= 0) {
    uint8_t ended = curTrack;
    curTrack = T_NONE;
    onClipEnded(ended);
  }

  static uint32_t lastQuery = 0;
  if (DF_STATUS_POLL && state == ST_ON && dfQn == 0 && now - lastQuery > 1500 && now - dfLastPlaySent > 800) {
    lastQuery = now;
    dfEnqueue(0x42, 0);
  }

  static uint32_t busyHighSince = 0;
  if (PIN_DF_BUSY >= 0 && state == ST_ON && curTrack != T_NONE && !dfPlayPending() && now - dfLastPlaySent > 700) {
    if (digitalRead(PIN_DF_BUSY) == HIGH) {
      if (!busyHighSince) busyHighSince = now;
      else if (now - busyHighSince > 300) {
        busyHighSince = 0; curTrack = T_NONE;
        st.dfSilence++; statsDirty = true;
        Serial.println(F("[DF] BUSY 顯示無聲 → 自動接回嗡嗡聲"));
      }
    } else busyHighSince = 0;
  } else busyHighSince = 0;

  if (state == ST_ON && curTrack == T_NONE && !dfPlayPending()) dfEnqueue(DF_PLAY_CMD, T_HUM);

  if (state == ST_IGNITING && now - stateSince > 10000) setState(ST_ON);
  if (state == ST_RETRACTING && now - stateSince > 10000) setState(ST_OFF);
}

extern float gyroF;
void onSwing() {
  ledEvent(1, 90, 90);
  if (state != ST_ON) return;
  st.swings++; statsDirty = true;
  if (curTrack == T_CLASH || dfPendingTrack() == T_CLASH) { Serial.println(F("[動作] 揮動（打擊聲播放中，略過）")); return; }
  dfEnqueue(DF_PLAY_CMD, T_SWING);
  bladeSwing();
  Serial.printf("[動作] 揮動 → 播放 0003（角速度 %.0f 度/秒）\n", gyroF);
}

void onClash() {
  ledEvent(3, 60, 60);
  if (state != ST_ON) return;
  st.clashes++; statsDirty = true;
  dfEnqueue(DF_PLAY_CMD, T_CLASH);
  bladeClash();
  Serial.println(F("[動作] 打擊 → 播放 0004"));
}

uint8_t  mpuWho = 0;
uint8_t  mpuFailStreak = 0;
uint16_t mpuSameCount = 0;
uint8_t  mpuLast[14];
int32_t  gbx = 0, gby = 0, gbz = 0;
uint32_t mpuLastSample = 0, mpuLastHealth = 0, mpuLastRetry = 0;

float gyroF = 0;
float a1x = 0, a1y = 0, a1z = 0, a2x = 0, a2y = 0, a2z = 0;
uint8_t histN = 0;
bool  swingArmed = true;
uint32_t lastSwing = 0, lastClash = 0, lastPlot = 0;
float lastJerk = 0;
uint32_t s1us = 0, s2us = 0;

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void i2cBusClear() {
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(5);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5);
  }
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);  delayMicroseconds(5);
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(5);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(10);
}

bool mpuInit() {
  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1)) {
    MPU_ADDR = (MPU_ADDR == 0x68) ? 0x69 : 0x68;
    if (!mpuRead(0x75, &who, 1)) { MPU_ADDR = 0x68; return false; }
  }
  mpuWho = who;
  if (who == 0x00 || who == 0xFF) return false;
  mpuWrite(0x6B, 0x80); delay(100);
  mpuWrite(0x6B, 0x01); delay(10);
  mpuWrite(0x68, 0x07); delay(10);
  bool ok = mpuWrite(0x19, 0x00)
         && mpuWrite(0x1A, 0x01)
         && mpuWrite(0x1B, 0x18)
         && mpuWrite(0x1C, 0x10);
  delay(20);
  uint8_t pm = 0xFF;
  if (!mpuRead(0x6B, &pm, 1) || (pm & 0x40)) return false;
  mpuFailStreak = 0; mpuSameCount = 0; histN = 0; gyroF = 0; swingArmed = true;
  return ok;
}

void mpuCalibrate() {
  int32_t sx = 0, sy = 0, sz = 0;
  int16_t mn[3] = {32767, 32767, 32767}, mx[3] = {-32768, -32768, -32768};
  int n = 0;
  for (int i = 0; i < 200; i++) {
    uint8_t b[14];
    if (mpuRead(0x3B, b, 14)) {
      int16_t g[3] = { (int16_t)((b[8] << 8) | b[9]), (int16_t)((b[10] << 8) | b[11]), (int16_t)((b[12] << 8) | b[13]) };
      sx += g[0]; sy += g[1]; sz += g[2]; n++;
      for (int k = 0; k < 3; k++) { if (g[k] < mn[k]) mn[k] = g[k]; if (g[k] > mx[k]) mx[k] = g[k]; }
    }
    delay(2);
  }
  bool still = n > 150 && (mx[0] - mn[0]) < 300 && (mx[1] - mn[1]) < 300 && (mx[2] - mn[2]) < 300;
  if (still) { gbx = sx / n; gby = sy / n; gbz = sz / n; Serial.println(F("[MPU] 零點校正完成")); }
  else Serial.println(F("[MPU] 開機時有晃動，略過零點校正（不影響觸發）"));
}

void mpuFault(const char* why) {
  if (mpuOk) { st.mpuFaults++; statsDirty = true; }
  mpuOk = false;
  mpuLastRetry = millis();
  Serial.printf("[MPU] 異常：%s → 每秒自動重連\n", why);
}

void mpuProcess(uint32_t now) {
  if (!mpuOk) {
    if (now - mpuLastRetry >= 1000) {
      mpuLastRetry = now;
      i2cBusClear();
      if (mpuInit()) { mpuOk = true; Serial.println(F("[MPU] 重連成功")); }
    }
    return;
  }

  if (now - mpuLastHealth >= 1000) {
    mpuLastHealth = now;
    uint8_t pm;
    if (mpuRead(0x6B, &pm, 1) && (pm & 0x40)) { mpuFault("進入睡眠（疑似 3V3 壓降重置）"); return; }
  }

  uint32_t us = micros();
  if (us - mpuLastSample < SAMPLE_US) return;
  mpuLastSample = us;

  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) {
    if (++mpuFailStreak >= 5) mpuFault("I2C 連續讀取失敗");
    return;
  }
  mpuFailStreak = 0;

  bool same = memcmp(b, mpuLast, 6) == 0 && memcmp(b + 8, mpuLast + 8, 6) == 0;
  memcpy(mpuLast, b, 14);
  if (same) { if (++mpuSameCount > 250) { mpuFault("資料凍結"); return; } }
  else mpuSameCount = 0;

  float ax = (int16_t)((b[0] << 8) | b[1]) / ACC_LSB_PER_G;
  float ay = (int16_t)((b[2] << 8) | b[3]) / ACC_LSB_PER_G;
  float az = (int16_t)((b[4] << 8) | b[5]) / ACC_LSB_PER_G;
  float gx = ((int16_t)((b[8]  << 8) | b[9])  - gbx) / GYR_LSB_PER_DPS;
  float gy = ((int16_t)((b[10] << 8) | b[11]) - gby) / GYR_LSB_PER_DPS;
  float gz = ((int16_t)((b[12] << 8) | b[13]) - gbz) / GYR_LSB_PER_DPS;

  float gmag = sqrtf(gx * gx + gy * gy + gz * gz);
  gyroF += 0.4f * (gmag - gyroF);

  float jerk = 0;
  if (histN >= 2) {
    uint32_t dt = us - s2us;
    if (dt >= 3000 && dt < 20000) {
      float dx = ax - a2x, dy = ay - a2y, dz = az - a2z;
      jerk = sqrtf(dx * dx + dy * dy + dz * dz) * (4000.0f / dt);
    }
  }
  s2us = s1us; s1us = us;
  a2x = a1x; a2y = a1y; a2z = a1z;
  a1x = ax;  a1y = ay;  a1z = az;
  if (histN < 2) histN++;
  if (jerk > lastJerk) lastJerk = jerk;

  const Sens& S = SENS[sensIdx];
  if (jerk > S.clashJerkG && now - lastClash > CLASH_COOLDOWN_MS) {
    lastClash = now;
    onClash();
  }
  if (!swingArmed && gyroF < S.swingRearmDps) swingArmed = true;
  if (swingArmed && gyroF > S.swingOnDps &&
      now - lastSwing > SWING_COOLDOWN_MS && now - lastClash > SWING_BLOCK_AFTER_CLASH_MS) {
    swingArmed = false;
    lastSwing = now;
    onSwing();
  }

  if (plotOn && now - lastPlot >= 20) {
    lastPlot = now;
    Serial.printf("gyro:%.0f,swingTh:%.0f,jerkX100:%.0f,clashThX100:%.0f\n",
                  gyroF, S.swingOnDps, lastJerk * 100.0f, S.clashJerkG * 100.0f);
    lastJerk = 0;
  }
}

bool     btnRaw = HIGH, btnStable = HIGH;
uint32_t btnChangeAt = 0, btnPressAt = 0, btnReleaseAt = 0, colorStepAt = 0;
bool     pressFromOff = false, cue1 = false, cue2 = false;
bool     pressUsed = false;
bool     clickPending = false;
bool     holdingColor = false;

void cycleVolume() {
  volIdx = (volIdx + 1) % 3;
  prefs.putUChar("vol", volIdx);
  dfEnqueue(0x06, VOLUME_PRESET[volIdx]);
  dfEnqueue(DF_PLAY_CMD, T_CLASH);
  ledEvent(volIdx + 1, 250, 250);
  Serial.printf("[設定] 音量 = %u\n", VOLUME_PRESET[volIdx]);
}

void cycleSens() {
  sensIdx = (sensIdx + 1) % 3;
  prefs.putUChar("sens", sensIdx);
  ledEvent(sensIdx + 1, 120, 500);
  Serial.printf("[設定] 靈敏度 = %s\n", SENS[sensIdx].name);
}

void buttonService(uint32_t now) {
  bool raw = digitalRead(PIN_BTN);
  if (raw != btnRaw) { btnRaw = raw; btnChangeAt = now; }
  if (now - btnChangeAt >= BTN_DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (btnStable == LOW) {
      btnPressAt = now; cue1 = cue2 = false; pressUsed = false;
      pressFromOff = (state == ST_OFF);
      if (state == ST_IGNITING) { retract(); pressUsed = true; }
      else if (state == ST_ON && clickPending) {
        clickPending = false; pressUsed = true;
        cycleColorLive(); saveColor();
      }
    } else {
      uint32_t held = now - btnPressAt;
      if (holdingColor) {
        holdingColor = false; saveColor();
      } else if (pressFromOff && state == ST_OFF) {
        if (held < 1000)                 ignite();
        else if (held >= HOLD_SENS_MS)   cycleSens();
        else if (held >= HOLD_VOLUME_MS) cycleVolume();
      } else if (state == ST_ON && !pressUsed && !pressFromOff) {
        if (DOUBLE_CLICK_MS == 0) retract();
        else { clickPending = true; btnReleaseAt = now; }
      }
      pressFromOff = false;
    }
  }

  if (clickPending && now - btnReleaseAt > DOUBLE_CLICK_MS) {
    clickPending = false;
    if (state == ST_ON) retract();
  }

  if (btnStable == LOW) {
    uint32_t held = now - btnPressAt;

    if (state == ST_ON && !pressUsed && !pressFromOff && held >= COLOR_HOLD_MS) {
      if (!holdingColor) { holdingColor = true; cycleColorLive(); colorStepAt = now; }
      else if (now - colorStepAt >= COLOR_STEP_MS) { cycleColorLive(); colorStepAt = now; }
    }

    if (pressFromOff) {
      if (!cue1 && held >= HOLD_VOLUME_MS) { cue1 = true; ledEvent(1, 150, 100); }
      if (!cue2 && held >= HOLD_SENS_MS)   { cue2 = true; ledEvent(2, 150, 100); }
    }
  }
}

void serialService() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '5') { dfEnqueue(DF_PLAY_CMD, c - '0'); Serial.printf("[測試] 播放 %c\n", c); }
    else if (c == 'p') { plotOn = !plotOn; }
    else if (c == 's') { printStats(); }
    else if (c == 'c') { clearStats(); }
    else if (c == 'v') { cycleVolume(); }
    else if (c == 'n') { cycleSens(); }
    else if (c == 'k') { cycleColor(); }
  }
}

const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "正常上電";
    case ESP_RST_BROWNOUT: return "欠壓重置 BROWNOUT（供電壓降！）";
    case ESP_RST_PANIC:    return "程式崩潰";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "看門狗重置";
    case ESP_RST_SW:       return "軟體重置";
    case ESP_RST_EXT:      return "EN 按鍵重置";
    default:               return "其他";
  }
}

void setup() {
  pinMode(PIN_MOSFET, OUTPUT); digitalWrite(PIN_MOSFET, LOW);
  strip.begin(); strip.clear(); strip.show();
  pinMode(PIN_LED, OUTPUT);    digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BTN, INPUT_PULLUP);
  if (PIN_DF_BUSY >= 0) pinMode(PIN_DF_BUSY, INPUT_PULLUP);
  Serial.begin(115200);
  delay(50);

  esp_reset_reason_t rr = esp_reset_reason();
  prefs.begin("saber", false);
  loadAll();
  colorIdx = prefs.getUChar("col", DEFAULT_COLOR); if (colorIdx >= NUM_COLORS) colorIdx = DEFAULT_COLOR;
  st.boots++;
  if (rr == ESP_RST_BROWNOUT) st.brownouts++;
  saveStats();

  Serial.println();
  Serial.println(F("=== ESP32 光劍 音效＋動作感測＋燈條 v3.0 ==="));
  Serial.printf("上次重置原因：%s\n", resetName(rr));
  printStats();
  Serial.println(F("指令：1~5 播音軌｜p 繪圖｜s 紀錄｜c 清除紀錄｜v 音量｜n 靈敏度｜k 劍刃顏色"));

  Serial2.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  uint32_t t0 = millis();
  while (millis() - t0 < DF_BOOT_WAIT_MS) {
    dfPoll(millis());
    digitalWrite(PIN_LED, ((millis() / 100) % 2) ? HIGH : LOW);
    if (dfOnline && millis() - t0 > 600) { delay(200); break; }
    delay(1);
  }
  digitalWrite(PIN_LED, LOW);
  Serial.println(dfOnline ? F("[DF] 收到上線訊號") : F("[DF] 未收到上線訊號（副廠常見，照常運作）"));
  dfSendRaw(0x06, VOLUME_PRESET[volIdx]); delay(200);
  dfSendRaw(0x06, VOLUME_PRESET[volIdx]);
  dfLastSend = millis();

  if (rr == ESP_RST_BROWNOUT) {
    for (int i = 0; i < 5; i++) { digitalWrite(PIN_LED, HIGH); delay(400); digitalWrite(PIN_LED, LOW); delay(400); }
  }

  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(10);
  if (mpuInit()) {
    Serial.printf("[MPU] WHO_AM_I = 0x%02X 初始化成功\n", mpuWho);
    mpuCalibrate();
    mpuOk = true;
  } else {

    Wire.end();
    pinMode(PIN_SDA, INPUT); pinMode(PIN_SCL, INPUT); delay(2);
    Serial.printf("[I2C] SDA(GPIO21) 閒置電位 = %s, SCL(GPIO23) = %s   （正常兩個都要是 HIGH）\n",
                  digitalRead(PIN_SDA) ? "HIGH" : "LOW !!", digitalRead(PIN_SCL) ? "HIGH" : "LOW !!");
    Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ); Wire.setTimeOut(10);
    int found = 0;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { Serial.printf("[I2C] 找到裝置 0x%02X\n", a); found++; }
    }
    if (!found) Serial.println(F("[I2C] 匯流排上一個裝置都沒有 → 檢查 SDA/SCL 焊點、是否對調、MPU 的 GND"));
    mpuOk = true;
    mpuFault("開機找不到 MPU6050（檢查 SDA21/SCL23/3V3/GND）");
  }

  bootDone = true;
  setState(ST_OFF);
}

void loop() {
  uint32_t now = millis();
  dfPoll(now);
  buttonService(now);
  mpuProcess(now);
  audioService(now);
  dfService(now);
  serialService();
  ledUpdate(now);
  bladeService(now);

  if (statsDirty && now - lastStatsSave > 3000) saveStats();
}
