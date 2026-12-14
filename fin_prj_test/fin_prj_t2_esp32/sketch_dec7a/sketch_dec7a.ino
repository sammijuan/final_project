#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// =================================
// 腳位設定
// =================================

#define LED_PIN     25
#define BUTTON_PIN  27
#define SDA_PIN     21
#define SCL_PIN     22

Adafruit_MPU6050 mpu;

// =================================
// 測試參數
// =================================

float swing_threshold = 80.0f;
float hit_threshold = 2.5f;

// 撞擊輔助判斷參數
float strong_hit_threshold = 4.0f;
float gyro_drop_threshold = 60.0f;

const uint32_t SWING_HOLD = 500;
const uint32_t HIT_COOLDOWN = 1000;
const uint32_t BREATH_PERIOD = 3000;
const uint32_t SAMPLE_PERIOD = 5;

// =================================
// 系統狀態
// =================================

enum SaberState
{
    OFF,
    IDLE,
    SWING,
    HIT
};

SaberState state = OFF;

bool saber_on = false;
bool mpu_ok = false;
bool first_sample = true;

bool last_button = HIGH;

uint32_t button_tick = 0;
uint32_t swing_tick = 0;
uint32_t hit_tick = 0;
uint32_t last_sample = 0;
uint32_t last_report = 0;

float gyro = 0;
float prev_gyro = 0;

float accel = 0;
float prev_accel = 0;

float delta_accel = 0;
float gyro_drop = 0;

// =================================
// PWM 亮度控制
// =================================

void LED_Set(int percent)
{
    percent = constrain(percent, 0, 100);

    int duty = percent * 255 / 100;

    ledcWrite(LED_PIN, duty);
}

// =================================
// 呼吸燈
// =================================

void LED_Breath(uint32_t now)
{
    uint32_t t = now % BREATH_PERIOD;

    int brightness;

    if (t < 1500)
    {
        brightness = 5 + t * 20 / 1500;
    }
    else
    {
        brightness =
            25 - (t - 1500) * 20 / 1500;
    }

    LED_Set(brightness);
}

// =================================
// 按鍵控制
// =================================

void Button_Process(uint32_t now)
{
    bool button = digitalRead(BUTTON_PIN);

    if (last_button == HIGH &&
        button == LOW &&
        now - button_tick >= 200)
    {
        button_tick = now;

        saber_on = !saber_on;

        if (saber_on)
        {
            state = IDLE;

            first_sample = true;

            hit_tick = now;

            Serial.println("SABER ON");
        }
        else
        {
            state = OFF;

            LED_Set(0);

            Serial.println("SABER OFF");
        }
    }

    last_button = button;
}

// =================================
// 六軸感測器讀取
// =================================

void MPU_Read()
{
    sensors_event_t a, g, temp;

    mpu.getEvent(&a, &g, &temp);

    // 三軸角速度合成
    // rad/s 轉換成 deg/s

    gyro = sqrtf(
        g.gyro.x * g.gyro.x +
        g.gyro.y * g.gyro.y +
        g.gyro.z * g.gyro.z
    ) * 57.2958f;

    // 三軸加速度合成
    // m/s^2 轉換成 g

    accel = sqrtf(
        a.acceleration.x * a.acceleration.x +
        a.acceleration.y * a.acceleration.y +
        a.acceleration.z * a.acceleration.z
    ) / 9.80665f;

    // 避免第一次讀取誤判

    if (first_sample)
    {
        prev_accel = accel;
        prev_gyro = gyro;

        first_sample = false;
    }

    // 加速度瞬間變化

    delta_accel = fabsf(
        accel - prev_accel
    );

    // 角速度瞬間下降量

    gyro_drop = prev_gyro - gyro;

    prev_accel = accel;
    prev_gyro = gyro;
}

// =================================
// 動作判斷
// =================================

void Motion_Detect(uint32_t now)
{
    if (!saber_on || state == HIT)
    {
        return;
    }

    // 一般撞擊：
    // 加速度突變 + 角速度突然下降
    // 或低角速度下受到撞擊

    bool normal_hit =
        delta_accel >= hit_threshold &&
        (
            gyro_drop >= gyro_drop_threshold ||
            gyro < swing_threshold
        );

    // 強烈撞擊：
    // 非常大的加速度瞬間變化

    bool strong_hit =
        delta_accel >= strong_hit_threshold;

    // 撞擊判斷

    if ((normal_hit || strong_hit) &&
        now - hit_tick >= HIT_COOLDOWN)
    {
        state = HIT;

        hit_tick = now;

        Serial.println("EVENT HIT");

        return;
    }

    // 正常揮動
    // 不再區分快揮、慢揮

    if (gyro >= swing_threshold)
    {
        if (state != SWING)
        {
            Serial.println("EVENT SWING");
        }

        state = SWING;

        swing_tick = now;
    }

    // 揮動停止後維持500ms

    else if (state == SWING &&
             now - swing_tick >= SWING_HOLD)
    {
        state = IDLE;
    }
}

// =================================
// LED 燈效
// =================================

void LED_Process(uint32_t now)
{
    switch (state)
    {
        case OFF:

            LED_Set(0);

            break;

        case IDLE:

            LED_Breath(now);

            break;

        case SWING:

            LED_Set(100);

            break;

        case HIT:

            uint32_t t = now - hit_tick;

            if (t < 600)
            {
                if ((t / 100) % 2 == 0)
                {
                    LED_Set(100);
                }
                else
                {
                    LED_Set(0);
                }
            }
            else
            {
                state = IDLE;
                LED_Breath(now);
            }

            break;
    }
}

// =================================
// UART 數值監測
// =================================

void Print_Status()
{
    Serial.print("GYRO: ");
    Serial.print(gyro, 1);

    Serial.print("  ACCEL: ");
    Serial.print(accel, 2);

    Serial.print("  DELTA: ");
    Serial.print(delta_accel, 2);

    Serial.print("  DROP: ");
    Serial.print(gyro_drop, 1);

    Serial.print("  MODE: ");

    switch (state)
    {
        case OFF:
            Serial.println("OFF");
            break;

        case IDLE:
            Serial.println("IDLE");
            break;

        case SWING:
            Serial.println("SWING");
            break;

        case HIT:
            Serial.println("HIT");
            break;
    }
}

// =================================
// 系統初始化
// =================================

void setup()
{
    Serial.begin(115200);

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // PWM 1000Hz、8bit

    ledcAttach(LED_PIN, 1000, 8);

    LED_Set(0);

    // I2C 初始化

    Wire.begin(SDA_PIN, SCL_PIN);

    Wire.setClock(400000);

    mpu_ok = mpu.begin(0x68, &Wire);

    if (mpu_ok)
    {
        Serial.println("MPU6050 OK");

        // 加速度量測範圍 ±8g

        mpu.setAccelerometerRange(
            MPU6050_RANGE_8_G
        );

        // 角速度量測範圍 ±1000 deg/s

        mpu.setGyroRange(
            MPU6050_RANGE_1000_DEG
        );

        // 濾波頻寬

        mpu.setFilterBandwidth(
            MPU6050_BAND_94_HZ
        );
    }
    else
    {
        Serial.println("MPU6050 ERROR");
    }

    Serial.println("SYSTEM READY");
}

// =================================
// 主程式
// =================================

void loop()
{
    uint32_t now = millis();

    Button_Process(now);

    // 每5ms讀取感測器

    if (saber_on &&
        mpu_ok &&
        now - last_sample >= SAMPLE_PERIOD)
    {
        last_sample = now;

        MPU_Read();

        Motion_Detect(now);
    }

    // 持續更新LED

    LED_Process(now);

    // 每200ms輸出監測數值

    if (now - last_report >= 200)
    {
        last_report = now;

        Print_Status();
    }
}