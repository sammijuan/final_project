#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <DFRobotDFPlayerMini.h>
#include <math.h>

// =====================================
// 腳位設定
// =====================================

#define SDA_PIN 21
#define SCL_PIN 22

#define DF_RX 16
#define DF_TX 17

#define BUTTON_PIN 27

// =====================================
// 建立物件
// =====================================

Adafruit_MPU6050 mpu;

HardwareSerial mp3Serial(2);
DFRobotDFPlayerMini player;

// =====================================
// 動作判斷參數
// =====================================

#define SWING_THRESHOLD 80.0
#define HIT_DELTA 2.5
#define HIT_GYRO_DROP 60.0
#define HARD_HIT 4.0

#define SWING_COOLDOWN 500
#define HIT_COOLDOWN 1000

// =====================================
// 音效長度（ms）
// =====================================

#define START_TIME 2400
#define SWING_TIME 550
#define HIT_TIME 650
#define OFF_TIME 1350

// =====================================
// 系統變數
// =====================================

bool powerOn = false;
bool lastButton = HIGH;
bool idlePlaying = false;
bool firstSample = true;

int volume = 15;

float accel = 0;
float gyro = 0;

float prevAccel = 0;
float prevGyro = 0;

float deltaAccel = 0;
float gyroDrop = 0;

unsigned long lastButtonTime = 0;
unsigned long lastSwingTime = 0;
unsigned long lastHitTime = 0;

unsigned long soundStart = 0;
unsigned long soundDuration = 0;

unsigned long lastSample = 0;
unsigned long lastPrint = 0;

// =====================================
// 播放指定音效
// =====================================

void Play_Sound(int track, unsigned long duration)
{
    player.disableLoop();
    player.playMp3Folder(track);

    soundStart = millis();
    soundDuration = duration;

    idlePlaying = false;
}

// =====================================
// 靜止音效循環
// =====================================

void Play_Idle()
{
    player.playMp3Folder(2);
    player.enableLoop();

    idlePlaying = true;

    Serial.println("IDLE SOUND");
}

// =====================================
// 按鍵控制
// =====================================

void Button_Process()
{
    bool button = digitalRead(BUTTON_PIN);

    if (lastButton == HIGH && button == LOW)
    {
        if (millis() - lastButtonTime >= 200)
        {
            lastButtonTime = millis();

            powerOn = !powerOn;

            if (powerOn)
            {
                Play_Sound(1, START_TIME);

                Serial.println("POWER ON");
            }
            else
            {
                Play_Sound(5, OFF_TIME);

                Serial.println("POWER OFF");
            }
        }
    }

    lastButton = button;
}

// =====================================
// MPU6050 資料讀取
// =====================================

void MPU_Read()
{
    sensors_event_t a, g, temp;

    mpu.getEvent(&a, &g, &temp);

    // 加速度：m/s² 轉換為 g

    accel = sqrtf(
        a.acceleration.x * a.acceleration.x +
        a.acceleration.y * a.acceleration.y +
        a.acceleration.z * a.acceleration.z
    ) / 9.80665;

    // 角速度：rad/s 轉換為 degree/s

    gyro = sqrtf(
        g.gyro.x * g.gyro.x +
        g.gyro.y * g.gyro.y +
        g.gyro.z * g.gyro.z
    ) * 180.0 / PI;

    if (firstSample)
    {
        prevAccel = accel;
        prevGyro = gyro;
        firstSample = false;
    }

    deltaAccel = fabsf(accel - prevAccel);

    gyroDrop = prevGyro - gyro;

    prevAccel = accel;
    prevGyro = gyro;
}

// =====================================
// 動作判斷
// =====================================

void Motion_Detect()
{
    if (!powerOn)
        return;

    unsigned long now = millis();

    // 音效播放期間暫停動作觸發

    if (!idlePlaying)
        return;

    // 撞擊判斷

    bool normalHit =
        deltaAccel >= HIT_DELTA &&
        gyroDrop >= HIT_GYRO_DROP;

    bool hardHit =
        deltaAccel >= HARD_HIT;

    if ((normalHit || hardHit) &&
        now - lastHitTime >= HIT_COOLDOWN)
    {
        lastHitTime = now;

        Play_Sound(4, HIT_TIME);

        Serial.println("HIT");

        return;
    }

    // 揮動判斷

    if (gyro >= SWING_THRESHOLD &&
        now - lastSwingTime >= SWING_COOLDOWN)
    {
        lastSwingTime = now;

        Play_Sound(3, SWING_TIME);

        Serial.println("SWING");
    }
}

// =====================================
// 音效狀態控制
// =====================================

void Sound_Process()
{
    if (!powerOn)
        return;

    if (!idlePlaying &&
        millis() - soundStart >= soundDuration)
    {
        Play_Idle();
    }
}

// =====================================
// UART 音量控制
// =====================================

void Volume_Process()
{
    if (Serial.available())
    {
        char cmd = Serial.read();

        if (cmd == '+')
        {
            volume = min(volume + 1, 30);

            player.volume(volume);

            Serial.print("Volume: ");
            Serial.println(volume);
        }

        else if (cmd == '-')
        {
            volume = max(volume - 1, 0);

            player.volume(volume);

            Serial.print("Volume: ");
            Serial.println(volume);
        }
    }
}

// =====================================
// 顯示感測器數值
// =====================================

void Print_Status()
{
    if (millis() - lastPrint >= 200)
    {
        lastPrint = millis();

        Serial.print("Accel: ");
        Serial.print(accel, 2);

        Serial.print(" g");

        Serial.print(" | Gyro: ");
        Serial.print(gyro, 1);

        Serial.print(" deg/s");

        Serial.print(" | Delta: ");
        Serial.print(deltaAccel, 2);

        Serial.print(" | Gyro Drop: ");
        Serial.println(gyroDrop, 1);
    }
}

// =====================================
// 初始化
// =====================================

void setup()
{
    Serial.begin(115200);

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // MPU6050 初始化

    Wire.begin(SDA_PIN, SCL_PIN);

    if (!mpu.begin())
    {
        Serial.println("MPU6050 ERROR");

        while (1)
        {
            delay(100);
        }
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);

    mpu.setGyroRange(MPU6050_RANGE_1000_DEG);

    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

    Serial.println("MPU6050 OK");

    // DFPlayer 初始化

    mp3Serial.begin(
        9600,
        SERIAL_8N1,
        DF_RX,
        DF_TX
    );

    delay(1500);

    if (!player.begin(mp3Serial))
    {
        Serial.println("DFPlayer ERROR");

        while (1)
        {
            delay(100);
        }
    }

    player.volume(volume);

    Serial.println("DFPlayer OK");

    Serial.println("SYSTEM READY");
}

// =====================================
// 主程式
// =====================================

void loop()
{
    Button_Process();

    Volume_Process();

    Sound_Process();

    if (millis() - lastSample >= 5)
    {
        lastSample = millis();

        MPU_Read();

        Motion_Detect();
    }

    Print_Status();
}