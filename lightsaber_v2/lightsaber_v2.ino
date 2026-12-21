// =====================================================================
//  ESP32 無線像素光劍 — 音效＋動作感測除錯版 v2.0
//  （純音效階段：WS2812B 尚未接上，GPIO5 MOSFET 固定 LOW）
//
//  對應電路圖接腳：
//    GPIO17 (TX2) ──1kΩ──> DFPlayer RX (Pin2)
//    GPIO16 (RX2) <──────── DFPlayer TX (Pin3)
//    GPIO18 ── 微動開關 ── GND        （內建上拉，按下 = LOW）
//    GPIO21 SDA / GPIO22 SCL ── MPU6050（吃 ESP32 3V3）
//    GPIO2  內建藍燈 = 狀態指示燈
//    GPIO5  MOSFET 閘極（本階段固定 LOW，燈條負極斷開）
//    GPIO4  WS2812B DATA（本階段不使用）
//
//  不需要安裝任何第三方函式庫（DFPlayer 與 MPU6050 都用原生指令驅動）
//  ESP32 Arduino Core 2.x / 3.x 皆可編譯
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "esp_system.h"

// ---------------- 腳位 ----------------
#define PIN_DF_RX   16
#define PIN_DF_TX   17
#define PIN_BTN     18
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_LED      2
#define PIN_MOSFET   5

// ---------------- 音軌編號（/mp3/000N.mp3） ----------------
enum : uint8_t { T_NONE = 0, T_IGNITE = 1, T_HUM = 2, T_SWING = 3, T_CLASH = 4, T_RETRACT = 5 };

// ★ 每個音檔的「實際長度」(毫秒)：請照你的檔案修改（Audacity 下方可看長度）
//   這是「播完自動接回嗡嗡聲」的保險計時器，填太短會切掉尾音，填太長會多一段靜音
uint32_t TRACK_LEN_MS[6] = {
  0,
  1330,   // 0001 開劍
  48500,  // 0002 嗡嗡聲（已處理成 48.5 秒無縫長檔）
  550,    // 0003 揮動
  630,    // 0004 打擊
  1100    // 0005 關劍
};

// ---------------- DFPlayer（TD5580A）設定 ----------------
const uint8_t  VOLUME_PRESET[3]  = {22, 26, 30};  // 待機長按 1.5 秒循環切換
const uint8_t  DF_PLAY_CMD       = 0x12;  // 0x12 = 播 /mp3/000N.mp3；若完全無聲改成 0x03（依複製順序）
const bool     DF_USE_CHECKSUM   = true;  // 若指令完全沒反應可試 false
const bool     DF_USE_FINISH_MSG = true;  // 使用模組回傳的「播放完畢」訊息提早接回嗡嗡聲
const uint32_t DF_CMD_GAP_MS     = 150;   // 指令最小間隔（TD5580A 太密會漏接）
const uint32_t DF_BOOT_WAIT_MS   = 2500;  // 上電後等模組讀完 SD 卡
const uint32_t FINISH_GUARD_MS   = 350;   // 送出播放後這段時間內的「播完」訊息一律忽略（防誤判）
const uint32_t END_MARGIN_MS     = 200;   // 計時器保險多等的時間

// ---------------- 動作感測設定 ----------------
struct Sens { const char* name; float swingOnDps; float swingRearmDps; float clashJerkG; };
const Sens SENS[3] = {
  // 名稱   揮動觸發(度/秒)  揮動重新上膛  打擊衝擊門檻(g)
  { "低",   300.0f,          130.0f,       2.2f },
  { "中",   200.0f,           90.0f,       1.4f },
  { "高",   140.0f,           60.0f,       0.9f },
};
const uint32_t SWING_COOLDOWN_MS          = 350;
const uint32_t CLASH_COOLDOWN_MS          = 300;
const uint32_t SWING_BLOCK_AFTER_CLASH_MS = 250;
const uint32_t SAMPLE_US                  = 2000;    // 500 Hz 取樣
const uint32_t I2C_HZ                     = 400000;  // 麵包板線太長不穩可改 100000
const float    ACC_LSB_PER_G              = 4096.0f; // ±8g
const float    GYR_LSB_PER_DPS            = 16.4f;   // ±2000 dps
const uint8_t  MPU_ADDR                   = 0x68;

// ---------------- 按鍵時間 ----------------
const uint32_t BTN_DEBOUNCE_MS = 25;
const uint32_t HOLD_VOLUME_MS  = 1500;
const uint32_t HOLD_SENS_MS    = 4000;

// =====================================================================
//  全域狀態
// =====================================================================
enum SaberState : uint8_t { ST_OFF, ST_IGNITING, ST_ON, ST_RETRACTING };
SaberState state = ST_OFF;
uint32_t   stateSince = 0;

uint8_t volIdx  = 2;
uint8_t sensIdx = 1;
bool    plotOn  = false;
bool    bootDone = false;

Preferences prefs;

struct Stats {
  uint32_t boots, brownouts, swings, clashes, mpuFaults, dfReboots, dfErrors;
};
Stats st = {}, stSaved = {};
bool  statsDirty = false;
uint32_t lastStatsSave = 0;

// =====================================================================
//  狀態指示燈（GPIO2）
// =====================================================================
uint8_t  ovPulses = 0;
uint16_t ovOn = 0, ovOff = 0;
uint32_t ovStart = 0;
bool     mpuOk = false;

void ledEvent(uint8_t n, uint16_t onMs, uint16_t offMs) {
  ovPulses = n; ovOn = onMs; ovOff = offMs; ovStart = millis();
}

void ledUpdate(uint32_t now) {
  bool lvl;
  if (!mpuOk) {
    lvl = (now / 60) % 2;                       // 感測器異常：約 8Hz 急閃
  } else {
    bool dominant = (state == ST_ON);
    switch (state) {
      case ST_OFF: lvl = (now % 2000) < 40; break; // 待機：每 2 秒心跳一下
      case ST_ON:  lvl = true; break;              // 開劍：恆亮
      default:     lvl = (now / 125) % 2; break;   // 開/關劍過程：4Hz 閃
    }
    if (ovPulses) {
      uint32_t t = now - ovStart, period = (uint32_t)ovOn + ovOff;
      if (t / period >= ovPulses) ovPulses = 0;
      else lvl = ((t % period) < ovOn) ? !dominant : dominant;
    }
  }
  digitalWrite(PIN_LED, lvl ? HIGH : LOW);
}

// =====================================================================
//  黑盒子紀錄（存在 ESP32 Flash，下次插 USB 開機時印出來）
// =====================================================================
#define SAVE_KEY(field) if (st.field != stSaved.field) { prefs.putUInt(#field, st.field); stSaved.field = st.field; }
void saveStats() {
  SAVE_KEY(boots) SAVE_KEY(brownouts) SAVE_KEY(swings) SAVE_KEY(clashes)
  SAVE_KEY(mpuFaults) SAVE_KEY(dfReboots) SAVE_KEY(dfErrors)
  statsDirty = false;
  lastStatsSave = millis();
}
#define LOAD_KEY(field) st.field = prefs.getUInt(#field, 0);
void loadAll() {
  LOAD_KEY(boots) LOAD_KEY(brownouts) LOAD_KEY(swings) LOAD_KEY(clashes)
  LOAD_KEY(mpuFaults) LOAD_KEY(dfReboots) LOAD_KEY(dfErrors)
  stSaved = st;
  volIdx  = prefs.getUChar("vol", 2);  if (volIdx > 2)  volIdx = 2;
  sensIdx = prefs.getUChar("sens", 1); if (sensIdx > 2) sensIdx = 1;
}
void clearStats() {
  Stats z = {};
  st = z;
  stSaved.boots = 1;  // 強制寫入
  stSaved.brownouts = stSaved.swings = stSaved.clashes = 1;
  stSaved.mpuFaults = stSaved.dfReboots = stSaved.dfErrors = 1;
  saveStats();
  Serial.println(F("[黑盒子] 已清除"));
}
void printStats() {
  Serial.println(F("========== 黑盒子紀錄（累積，含電池測試期間） =========="));
  Serial.printf("開機次數            : %lu\n", (unsigned long)st.boots);
  Serial.printf("欠壓重置(brownout)  : %lu   ← >0 代表供電有壓降，ESP32 曾被拉到重開\n", (unsigned long)st.brownouts);
  Serial.printf("開劍中揮動觸發      : %lu\n", (unsigned long)st.swings);
  Serial.printf("開劍中打擊觸發      : %lu\n", (unsigned long)st.clashes);
  Serial.printf("MPU6050 故障/重連   : %lu   ← >0 多半是 3V3 掉電或 I2C 線接觸不良\n", (unsigned long)st.mpuFaults);
  Serial.printf("DFPlayer 自行重開   : %lu   ← >0 代表大音量時 5V 掉下去\n", (unsigned long)st.dfReboots);
  Serial.printf("DFPlayer 回報錯誤   : %lu\n", (unsigned long)st.dfErrors);
  Serial.printf("目前音量 %u / 靈敏度 %s\n", VOLUME_PRESET[volIdx], SENS[sensIdx].name);
  Serial.println(F("========================================================="));
}

// =====================================================================
//  DFPlayer 原生 UART 驅動（不等 ACK、不用 EQ、不軟重置）
// =====================================================================
struct DfCmd { uint8_t cmd; uint16_t param; };
DfCmd    dfQ[8];
uint8_t  dfQn = 0;
uint32_t dfLastSend = 0;
uint32_t dfLastPlaySent = 0;
bool     dfOnline = false;
uint8_t  curTrack = T_NONE;   // 推定目前正在播放的音軌
uint32_t curTrackEnd = 0;     // 推定播完的時間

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
  if (isPlayCmd(cmd)) {                       // 新播放指令取代還沒送出的舊播放指令
    uint8_t j = 0;
    for (uint8_t i = 0; i < dfQn; i++) if (!isPlayCmd(dfQ[i].cmd)) dfQ[j++] = dfQ[i];
    dfQn = j;
  } else if (cmd == 0x06) {                   // 音量指令只保留最新一筆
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
  } else if (c.cmd == 0x16) {
    curTrack = T_NONE;
  }
}

void dfOnFrame(uint8_t cmd, uint16_t param, uint32_t now) {
  (void)param;
  switch (cmd) {
    case 0x3C: case 0x3D: case 0x3E:          // 播放完畢
      if (DF_USE_FINISH_MSG && curTrack != T_NONE && now - dfLastPlaySent > FINISH_GUARD_MS)
        curTrackEnd = now;
      break;
    case 0x3F:                                 // 模組上線（開機中 = 正常；運作中 = 被壓降重開）
      dfOnline = true;
      if (bootDone) {
        st.dfReboots++; statsDirty = true;
        dfEnqueue(0x06, VOLUME_PRESET[volIdx]);
        curTrack = T_NONE;                     // 若在開劍中，會自動補回嗡嗡聲
        Serial.println(F("[DF] 模組自行重開！（多半是 5V 壓降）"));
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
    if (dfRxN == 8 && b == 0xEF) {             // 無校驗碼格式
      dfOnFrame(dfRx[3], (dfRx[5] << 8) | dfRx[6], now); dfRxN = 0;
    } else if (dfRxN == 10) {
      if (b == 0xEF) dfOnFrame(dfRx[3], (dfRx[5] << 8) | dfRx[6], now);
      dfRxN = 0;
    }
  }
}

// =====================================================================
//  光劍狀態機
// =====================================================================
void setState(SaberState s) { state = s; stateSince = millis(); }

void ignite() {
  setState(ST_IGNITING);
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
  // 開劍時「永遠要有聲音」：沒在播、也沒排隊 → 自動接回嗡嗡聲
  if (state == ST_ON && curTrack == T_NONE && !dfPlayPending()) dfEnqueue(DF_PLAY_CMD, T_HUM);

  // 安全網：開/關劍卡住超過 10 秒就強制切換
  if (state == ST_IGNITING && now - stateSince > 10000) setState(ST_ON);
  if (state == ST_RETRACTING && now - stateSince > 10000) setState(ST_OFF);
}

void onSwing() {
  ledEvent(1, 90, 90);                         // 待機時閃 1 下（只亮燈不出聲，可單獨測感測器）
  if (state != ST_ON) return;
  st.swings++; statsDirty = true;
  if (curTrack == T_CLASH || dfPendingTrack() == T_CLASH) return;  // 不打斷打擊聲
  dfEnqueue(DF_PLAY_CMD, T_SWING);
}

void onClash() {
  ledEvent(3, 60, 60);                         // 快閃 3 下
  if (state != ST_ON) return;
  st.clashes++; statsDirty = true;
  dfEnqueue(DF_PLAY_CMD, T_CLASH);
}

// =====================================================================
//  MPU6050 原生暫存器驅動（含自動偵測當機／睡眠並重連）
// =====================================================================
uint8_t  mpuWho = 0;
uint8_t  mpuFailStreak = 0;
uint16_t mpuSameCount = 0;
uint8_t  mpuLast[14];
int32_t  gbx = 0, gby = 0, gbz = 0;            // 陀螺儀零點
uint32_t mpuLastSample = 0, mpuLastHealth = 0, mpuLastRetry = 0;

float gyroF = 0;
float a1x = 0, a1y = 0, a1z = 0, a2x = 0, a2y = 0, a2z = 0;
uint8_t histN = 0;
bool  swingArmed = true;
uint32_t lastSwing = 0, lastClash = 0, lastPlot = 0;
float lastJerk = 0;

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

void i2cBusClear() {                           // 解開被卡死的 I2C 匯流排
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
  if (!mpuRead(0x75, &who, 1)) return false;
  mpuWho = who;
  if (who == 0x00 || who == 0xFF) return false; // 副廠 0x70/0x72/0x98 等一律接受
  mpuWrite(0x6B, 0x80); delay(100);             // 裝置重置
  mpuWrite(0x6B, 0x01); delay(10);              // 喚醒，時脈用陀螺儀 PLL
  mpuWrite(0x68, 0x07); delay(10);              // 訊號路徑重置
  bool ok = mpuWrite(0x19, 0x00)                // 取樣分頻 0
         && mpuWrite(0x1A, 0x01)                // DLPF 184Hz（太低會把打擊尖峰濾掉）
         && mpuWrite(0x1B, 0x18)                // 陀螺儀 ±2000 dps
         && mpuWrite(0x1C, 0x10);               // 加速度 ±8g
  delay(20);
  uint8_t pm = 0xFF;
  if (!mpuRead(0x6B, &pm, 1) || (pm & 0x40)) return false;
  mpuFailStreak = 0; mpuSameCount = 0; histN = 0; gyroF = 0; swingArmed = true;
  return ok;
}

void mpuCalibrate() {                          // 開機時靜置 0.5 秒取陀螺儀零點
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

  // 每秒健康檢查：MPU 被壓降重置後會自動進入睡眠，資料全部變 0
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

  // 數值完全凍結（連 0.5 秒一模一樣）→ 感測器當機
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

  // 揮動：角速度大小（輕度平滑，避免打擊瞬間的單點尖峰誤判）
  float gmag = sqrtf(gx * gx + gy * gy + gz * gz);
  gyroF += 0.4f * (gmag - gyroF);

  // 打擊：4ms 內加速度向量的變化量（衝擊 jerk），對「敲」很敏感、對「揮」不敏感
  float jerk = 0;
  if (histN >= 2) {
    float dx = ax - a2x, dy = ay - a2y, dz = az - a2z;
    jerk = sqrtf(dx * dx + dy * dy + dz * dz);
  }
  a2x = a1x; a2y = a1y; a2z = a1z;
  a1x = ax;  a1y = ay;  a1z = az;
  if (histN < 2) histN++;
  if (jerk > lastJerk) lastJerk = jerk;        // 給繪圖用的峰值保持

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

  // 序列埠繪圖家（Tools > Serial Plotter）調門檻用
  if (plotOn && now - lastPlot >= 20) {
    lastPlot = now;
    Serial.printf("gyro:%.0f,swingTh:%.0f,jerkX100:%.0f,clashThX100:%.0f\n",
                  gyroF, S.swingOnDps, lastJerk * 100.0f, S.clashJerkG * 100.0f);
    lastJerk = 0;
  }
}

// =====================================================================
//  按鍵：開劍中「按下」立即關劍；待機時依「放開時的按住長度」決定功能
//    短按 (<1 秒)       → 開劍
//    按住 1.5~4 秒放開   → 音量循環 22 → 26 → 30（試播打擊聲，藍燈閃 1~3 下）
//    按住 4 秒以上放開   → 靈敏度循環 低 → 中 → 高（藍燈慢閃 1~3 下）
// =====================================================================
bool     btnRaw = HIGH, btnStable = HIGH;
uint32_t btnChangeAt = 0, btnPressAt = 0;
bool     pressFromOff = false, cue1 = false, cue2 = false;

void cycleVolume() {
  volIdx = (volIdx + 1) % 3;
  prefs.putUChar("vol", volIdx);
  dfEnqueue(0x06, VOLUME_PRESET[volIdx]);
  dfEnqueue(DF_PLAY_CMD, T_CLASH);             // 試聽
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
    if (btnStable == LOW) {                    // 按下
      btnPressAt = now; cue1 = cue2 = false;
      pressFromOff = (state == ST_OFF);
      if (state == ST_ON || state == ST_IGNITING) retract();
    } else if (pressFromOff && state == ST_OFF) {  // 放開
      uint32_t held = now - btnPressAt;
      if (held < 1000)               ignite();
      else if (held >= HOLD_SENS_MS) cycleSens();
      else if (held >= HOLD_VOLUME_MS) cycleVolume();
      pressFromOff = false;
    }
  }
  // 待機按住時的提示：1.5 秒閃 1 下、4 秒閃 2 下
  if (btnStable == LOW && pressFromOff) {
    uint32_t held = now - btnPressAt;
    if (!cue1 && held >= HOLD_VOLUME_MS) { cue1 = true; ledEvent(1, 150, 100); }
    if (!cue2 && held >= HOLD_SENS_MS)   { cue2 = true; ledEvent(2, 150, 100); }
  }
}

// =====================================================================
//  USB 序列埠指令（115200）：1~5 直接播音軌、p 繪圖、s 紀錄、c 清除、v 音量、n 靈敏度
// =====================================================================
void serialService() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '5') { dfEnqueue(DF_PLAY_CMD, c - '0'); Serial.printf("[測試] 播放 %c\n", c); }
    else if (c == 'p') { plotOn = !plotOn; }
    else if (c == 's') { printStats(); }
    else if (c == 'c') { clearStats(); }
    else if (c == 'v') { cycleVolume(); }
    else if (c == 'n') { cycleSens(); }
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

// =====================================================================
void setup() {
  pinMode(PIN_MOSFET, OUTPUT); digitalWrite(PIN_MOSFET, LOW);  // 本階段燈條保持斷電
  pinMode(PIN_LED, OUTPUT);    digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BTN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(50);

  esp_reset_reason_t rr = esp_reset_reason();
  prefs.begin("saber", false);
  loadAll();
  st.boots++;
  if (rr == ESP_RST_BROWNOUT) st.brownouts++;
  saveStats();

  Serial.println();
  Serial.println(F("=== ESP32 光劍 音效＋動作感測 v2.0 ==="));
  Serial.printf("上次重置原因：%s\n", resetName(rr));
  printStats();
  Serial.println(F("指令：1~5 播音軌｜p 繪圖｜s 紀錄｜c 清除紀錄｜v 音量｜n 靈敏度"));

  // ---- DFPlayer：等模組讀完 SD 卡（藍燈 5Hz 閃）----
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
  dfSendRaw(0x06, VOLUME_PRESET[volIdx]); delay(200);   // 音量送兩次，防漏接
  dfSendRaw(0x06, VOLUME_PRESET[volIdx]);
  dfLastSend = millis();

  // ---- 上次是欠壓重置：藍燈長閃 5 下提醒 ----
  if (rr == ESP_RST_BROWNOUT) {
    for (int i = 0; i < 5; i++) { digitalWrite(PIN_LED, HIGH); delay(400); digitalWrite(PIN_LED, LOW); delay(400); }
  }

  // ---- MPU6050 ----
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(10);
  if (mpuInit()) {
    Serial.printf("[MPU] WHO_AM_I = 0x%02X 初始化成功\n", mpuWho);
    mpuCalibrate();
    mpuOk = true;
  } else {
    mpuOk = true;                              // 讓 mpuFault 記錄一次
    mpuFault("開機找不到 MPU6050（檢查 SDA21/SCL22/3V3/GND）");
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

  if (statsDirty && now - lastStatsSave > 30000) saveStats();
}
