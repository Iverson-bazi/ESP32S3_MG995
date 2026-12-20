#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>


// 舵机信号接 GPIO15，避开已占用的 GPIO4~7 和 OLED 的 GPIO13/14。
#define SERVO_PIN 15
#define BUTTON_CW_PIN 4
#define BUTTON_CCW_PIN 5

constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;

enum class ControlAction : uint8_t
{
    Bluetooth,
    Clockwise,
    Counterclockwise
};

struct ControlCommand
{
    ControlAction action;
    char bluetoothCommand;
};

constexpr uint8_t CONTROL_QUEUE_LENGTH = 16;
QueueHandle_t controlQueue = nullptr;

struct ButtonState
{
    uint8_t pin;
    int lastReading = HIGH;
    int stableState = HIGH;
    uint32_t changedAt = 0;

    explicit ButtonState(uint8_t buttonPin) : pin(buttonPin) {}

    bool wasPressed(uint32_t now)
    {
        const int reading = digitalRead(pin);
        if (reading != lastReading)
        {
            lastReading = reading;
            changedAt = now;
        }

        if (reading != stableState && now - changedAt >= BUTTON_DEBOUNCE_MS)
        {
            stableState = reading;
            return stableState == LOW;
        }
        return false;
    }
};

void enqueueControlCommand(ControlCommand command)
{
    if (xQueueSend(controlQueue, &command, 0) != pdTRUE)
        Serial.println("[CONTROL] Queue full; command dropped");
}

void buttonTask(void *)
{
    ButtonState clockwise(BUTTON_CW_PIN);
    ButtonState counterclockwise(BUTTON_CCW_PIN);
    // 启动时已按住的按键先等待释放，保证上电初始显示为 90°。
    clockwise.lastReading = clockwise.stableState = digitalRead(clockwise.pin);
    counterclockwise.lastReading = counterclockwise.stableState = digitalRead(counterclockwise.pin);

    for (;;)
    {
        const uint32_t now = millis();
        if (clockwise.wasPressed(now))
            enqueueControlCommand({ControlAction::Clockwise, 0});
        if (counterclockwise.wasPressed(now))
            enqueueControlCommand({ControlAction::Counterclockwise, 0});
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ===== 舵机类型及 PWM =====
// 实机表现：1500us 停止，1167/1833us 连续旋转，因此当前采用连续旋转模式。
// 若以后更换为可定位的 180°舵机，改为 0，才使用下面的位置/脉宽对照表。
#define SERVO_CONTINUOUS_ROTATION 1

// 20ms 指完整的重复周期 T，不是高电平持续时间，也不是只发送一次。
// 频率 f = 1/T = 1/0.020s = 50Hz，每个周期包含高电平 t 和低电平 T-t。
#define PWM_CHANNEL 0
#define PWM_FREQ 50
#define PWM_RESOLUTION 14 // 每周期分为 2^14=16384 个计数，单步约 1.22us
#define PWM_PERIOD_US 20000

// 以下是提供图片中的【位置舵机】对照表，连续旋转模式不能用它确定位置！
// 角度       高电平 t        低电平 T-t       占空比 t/T
//   0°       500us          19500us           2.5%
//  45°      1000us          19000us           5.0%
//  90°      1500us          18500us           7.5%
// 135°      2000us          18000us          10.0%
// 180°      2500us          17500us          12.5%
#define PULSE_MIN_US 500
#define PULSE_MAX_US 2500

// 连续旋转模式：1500us 为已由实机验证的停止点；两侧脉宽用于方向/速度。
// 沿用已确认能旋转的 1833us、1167us。实物顺逆方向若相反，交换两项。
#define SERVO_STOP_PULSE_US 1500
#define SERVO_CW_PULSE_US 1833
#define SERVO_CCW_PULSE_US 1167

// 【实物初步校准】用户测得100ms约转5°，故30°先按100*30/5=600ms试跑。
// 这是按实测比例得到的初值，启动和负载并非完全线性，仍需分别复测微调。
// 保持供电、负载和方向脉宽不变，分别测顺/逆时针一次动作的实际转角。
// 可近似按：新时间 = 旧时间 * 30 / 实测角度，调整后再次测量。
// 运行越久转角通常越大；启动、惯性及负载会带来误差，无反馈无法精确定位。
#define SERVO_CW_MS_PER_30_DEG 600
#define SERVO_CCW_MS_PER_30_DEG 600

static_assert(PWM_FREQ * PWM_PERIOD_US == 1000000UL,
              "PWM frequency and period must describe the same waveform");
static_assert(PULSE_MIN_US > 0 && PULSE_MAX_US < PWM_PERIOD_US,
              "Servo high pulse must be shorter than the full PWM period");
static_assert(SERVO_CW_MS_PER_30_DEG > 0 && SERVO_CCW_MS_PER_30_DEG > 0,
              "Calibration times must be positive");

// 位置版：初始目标位置；连续旋转版：仅为上电时的逻辑参考，不会实际回零。
#define INITIAL_ANGLE 90
// 每次按键的角度步长；连续旋转模式中仅为估算步长。
#define OFFSET_ANGLE 30

// 连续旋转版累计显示0~360°，到端点后不再向外转动；没有跨端点回绕。
// 位置版仍限制到0~180°，避免把360°错误地代入位置脉宽对照表。
constexpr int SERVO_MIN_ANGLE = 0;
constexpr int SERVO_MAX_ANGLE = SERVO_CONTINUOUS_ROTATION ? 360 : 180;
static_assert(INITIAL_ANGLE >= SERVO_MIN_ANGLE && INITIAL_ANGLE <= SERVO_MAX_ANGLE,
              "Initial reference must be inside the angle range");

// HS13L03W2C01：128x64 SH1106，原理图 SCL=GPIO14、SDA=GPIO13。
#define OLED_SDA_PIN 13
#define OLED_SCL_PIN 14

// 地址探测已通过，但硬件 I2C 的 oled.begin() 在实机上挂起。
// 显示改用软件 I2C；其构造参数顺序是 rotation、SCL、SDA、reset。
U8G2_SH1106_128X64_NONAME_F_SW_I2C oled(
    U8G2_R0, OLED_SCL_PIN, OLED_SDA_PIN, U8X8_PIN_NONE);
bool oledReady = false;
// 主循环统一处理指令。连续旋转模式仅累计估算值，没有实际位置反馈。
std::atomic<int> currentAngle{INITIAL_ANGLE};

// 软件 I2C 使用保守的 5us 延时，不依赖硬件 Wire 时钟设置。
uint8_t oledGpioAndDelay(u8x8_t *display, uint8_t message,
                         uint8_t argument, void *data)
{
    if (message == U8X8_MSG_DELAY_I2C)
    {
        delayMicroseconds(5);
        return 1;
    }
    return u8x8_gpio_and_delay_arduino(display, message, argument, data);
}

void updateOledAngle()
{
    static int displayedAngle = -1;
    const int angle = currentAngle.load();
    if (!oledReady || angle == displayedAngle)
        return;

    char angleText[4];
    snprintf(angleText, sizeof(angleText), "%d", angle);

    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);
    if (SERVO_CONTINUOUS_ROTATION)
        oled.drawStr(19, 10, "EST.ANGLE 0-360"); // 估算角度及显示范围
    else
        oled.drawStr(28, 10, "TARGET ANGLE");
    oled.drawHLine(0, 14, 128);

    oled.setFont(u8g2_font_logisoso32_tn);
    const int textWidth = oled.getStrWidth(angleText);
    const int x = (128 - textWidth - 11) / 2;
    oled.drawStr(x, 53, angleText);
    oled.drawCircle(x + textWidth + 5, 25, 3); // 度数符号

    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(25, 63, "K1:+30 K2:-30");
    oled.sendBuffer();
    displayedAngle = angle;
}

void initOled()
{
    Serial.printf("[OLED] Starting I2C: SDA=%d, SCL=%d, clock=100000 Hz\n",
                  OLED_SDA_PIN, OLED_SCL_PIN);
    Serial.flush();
    if (!Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN, 100000))
    {
        Serial.println("[OLED] I2C initialization failed");
        return;
    }
    Wire.setTimeOut(50);
    Serial.printf("[OLED] I2C ready; idle levels: SDA=%d, SCL=%d (normally both 1)\n",
                  digitalRead(OLED_SDA_PIN), digitalRead(OLED_SCL_PIN));

    // 常见地址为 0x3C 或 0x3D；找不到屏幕时仍继续运行 BLE 和 PWM。
    uint8_t oledAddress = 0;
    for (uint8_t address : {0x3C, 0x3D})
    {
        Serial.printf("[OLED] Probing 0x%02X...\n", address);
        Serial.flush();
        Wire.beginTransmission(address);
        const uint8_t result = Wire.endTransmission();
        Serial.printf("[OLED] Probe 0x%02X result=%u (0=ACK, 2=NACK, 5=timeout)\n",
                      address, result);
        if (result == 0)
        {
            oledAddress = address;
            break;
        }
    }
    if (oledAddress == 0)
    {
        Serial.println("[OLED] Not found at 0x3C/0x3D; check 3V3, GND, SDA=13, SCL=14");
        return;
    }

    // 探测完成后释放硬件控制器，软件 I2C 才能接管相同的引脚。
    Serial.println("[OLED] Address confirmed; releasing hardware I2C...");
    Serial.flush();
    if (!Wire.end())
    {
        Serial.println("[OLED] Failed to release hardware I2C");
        return;
    }

    // U8g2 使用左移一位后的 I2C 地址。
    oled.setI2CAddress(oledAddress << 1);
    oled.getU8x8()->gpio_and_delay_cb = oledGpioAndDelay;
    Serial.println("[OLED] Initializing SH1106 over software I2C...");
    Serial.flush();
    // 分开初始化和唤醒；完整角度画面会覆盖屏幕，无需额外清屏传输。
    oled.initDisplay();
    Serial.println("[OLED] Display initialization returned; waking display...");
    Serial.flush();
    oled.setPowerSave(0);
    Serial.println("[OLED] Sending angle frame...");
    Serial.flush();
    oledReady = true;
    updateOledAngle();
    Serial.printf("[OLED] SH1106 software I2C init and frame send completed at 0x%02X\n", oledAddress);
}


// ===== BLE 配置 =====
// 使用标准 Nordic UART Service (NUS)，兼容大多数蓝牙调试助手 App
#define BLE_SERVICE_UUID        "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_RX_UUID        "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // 手机 -> ESP32（写）
#define BLE_CHAR_TX_UUID        "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP32 -> 手机（通知）

BLECharacteristic *pTxCharacteristic;
std::atomic<bool> deviceConnected{false};


// 线性换算：t(us) = 500 + angle * (2500-500) / 180。
// 对微秒值四舍五入；越界输入限制到 0~180°。
uint32_t servoAngleToPulseUs(int angle)
{
    if (angle < 0)
        angle = 0;
    if (angle > 180)
        angle = 180;

    return PULSE_MIN_US +
           (static_cast<uint32_t>(angle) * (PULSE_MAX_US - PULSE_MIN_US) + 90) / 180;
}

// LEDC 的计数周期为 2^分辨率，所以 duty = t/T * 16384。
// 加上半个分母实现四舍五入，减少整数截断导致的脉宽误差。
uint32_t servoPulseUsToDuty(uint32_t pulseUs)
{
    return (static_cast<uint64_t>(pulseUs) * (1UL << PWM_RESOLUTION) +
            PWM_PERIOD_US / 2) / PWM_PERIOD_US;
}

// 仅设置脉宽，不在输出转动信号后打印日志，以免串口阻塞延长转动时间。
uint32_t servoWritePulseUs(uint32_t pulseUs)
{
    if (pulseUs < PULSE_MIN_US)
        pulseUs = PULSE_MIN_US;
    if (pulseUs > PULSE_MAX_US)
        pulseUs = PULSE_MAX_US;
    const uint32_t duty = servoPulseUsToDuty(pulseUs);
    ledcWrite(PWM_CHANNEL, duty);
    return duty;
}

// 连续旋转舵机靠停止点脉宽停止，不是靠将显示角度改为90°或只发一个脉冲。
void servoStop()
{
    servoWritePulseUs(SERVO_STOP_PULSE_US);
}

// 连续旋转版：由估算角度差计算运行时间，动作结束后立即恢复停止信号。
// 本函数在主循环中顺序执行；按键扫描和 BLE 接收在独立任务中继续排队。
// 等待期间不刷 OLED、不打印日志，确保显示/串口耗时不会延长运行时间。
// 位置版：仍按图片转换为位置脉宽，交给舵机内部反馈完成定位。
void servoWriteAngle(int angle)
{
    if (angle < SERVO_MIN_ANGLE)
        angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE)
        angle = SERVO_MAX_ANGLE;

    if (!SERVO_CONTINUOUS_ROTATION)
    {
        const uint32_t pulseUs = servoAngleToPulseUs(angle);
        const uint32_t duty = servoWritePulseUs(pulseUs);
        currentAngle.store(angle);
        // LEDC 在下一个 PWM 周期更新，立即 ledcRead 可能还是上一次的值。
        delay(PWM_PERIOD_US / 1000 + 1);
        Serial.printf("[PWM] target=%d deg, high=%lu us, duty=%lu, applied=%lu, freq=%lu Hz\n",
                      angle, static_cast<unsigned long>(pulseUs), static_cast<unsigned long>(duty),
                      static_cast<unsigned long>(ledcRead(PWM_CHANNEL)),
                      static_cast<unsigned long>(ledcReadFreq(PWM_CHANNEL)));
        return;
    }

    const int delta = angle - currentAngle.load();
    if (delta == 0)
    {
        servoStop(); // 已达估算边界时不继续旋转
        return;
    }
    const bool clockwise = delta > 0;
    const uint32_t degrees = clockwise ? delta : -delta;
    const uint32_t msPerStep = clockwise ? SERVO_CW_MS_PER_30_DEG : SERVO_CCW_MS_PER_30_DEG;
    const uint32_t durationMs = (degrees * msPerStep + OFFSET_ANGLE / 2) / OFFSET_ANGLE;
    const uint32_t pulseUs = clockwise ? SERVO_CW_PULSE_US : SERVO_CCW_PULSE_US;

    Serial.printf("[SERVO MOVE] %s, estimated delta=%d deg, high=%lu us, run=%lu ms\n",
                  clockwise ? "CW" : "CCW", delta,
                  static_cast<unsigned long>(pulseUs), static_cast<unsigned long>(durationMs));
    servoWritePulseUs(pulseUs);
    delay(durationMs);
    servoStop(); // 关键修复：定时结束即输出1500us，避免持续旋转
    delay(PWM_PERIOD_US / 1000 + 1); // 等待停止占空比应用，并留出指令间隔
    currentAngle.store(angle);
    Serial.printf("[SERVO STOP] high=%u us, estimated angle=%d deg, applied duty=%lu\n",
                  SERVO_STOP_PULSE_US, angle, static_cast<unsigned long>(ledcRead(PWM_CHANNEL)));
}


// 处理蓝牙接收到的指令
void handleBluetoothCommand(char cmd)
{
    String reply;

    switch (cmd)
    {
        case '0':
            // 连续版定时运行到估算0°；位置版设置目标0°。
            servoWriteAngle(0);
            reply = SERVO_CONTINUOUS_ROTATION ? "[OK] 动作结束并停止，估算角度 0°" : "[OK] 目标角度已设为 0°";
            break;

        case '1':
            // 以初始位置(90°)为基准向左偏转30° -> 60°
            servoWriteAngle(INITIAL_ANGLE - OFFSET_ANGLE);
            reply = SERVO_CONTINUOUS_ROTATION ? "[OK] 动作结束并停止，估算角度 60°" : "[OK] 目标角度已设为 60°";
            break;

        case '2':
            // 以初始位置(90°)为基准向右偏转30° -> 120°
            servoWriteAngle(INITIAL_ANGLE + OFFSET_ANGLE);
            reply = SERVO_CONTINUOUS_ROTATION ? "[OK] 动作结束并停止，估算角度 120°" : "[OK] 目标角度已设为 120°";
            break;

        default:
            // 未知指令，提示用户
            reply = "[ERR] 未知指令，请发送 0 / 1 / 2";
            break;
    }

    // ===== 串口执行回复（双面验证）=====
    // 在串口监视器打印清晰的执行结果，方便调试验证
    Serial.println("========================================");
    Serial.print("[串口执行回复] 收到指令: ");
    Serial.println(cmd);
    Serial.print("[串口执行回复] 执行结果: ");
    Serial.println(reply);
    Serial.println("========================================");

    // ===== BLE 确认回复（回传给手机）=====
    // 通过 BLE 通知回传给手机（确认信息）
    if (deviceConnected && pTxCharacteristic != nullptr)
    {
        // 检查手机是否订阅了 TX 特征的 Notify 通知
        // 通过读取 CCCD 描述符（BLE2902）的值判断：
        //   0x0001 = 已订阅通知（Notify）
        //   0x0000 = 未订阅
        BLE2902 *cccd = (BLE2902 *)pTxCharacteristic->getDescriptorByUUID(BLEUUID((uint16_t)0x2902));
        uint16_t cccdValue = 0;
        if (cccd != nullptr)
        {
            // getValue() 返回指向值字节的指针，CCCD 是 2 字节（小端序）
            uint8_t *val = cccd->getValue();
            if (val != nullptr)
            {
                cccdValue = val[0] | (val[1] << 8);
            }
        }


        if (cccdValue & 0x0001)
        {
            // 手机已订阅通知，正常发送
            pTxCharacteristic->setValue(reply.c_str());
            pTxCharacteristic->notify();
            Serial.println("[BLE] 确认信息已通过 BLE 通知发送给手机");
        }
        else
        {
            // 手机未订阅通知，无法收到数据
            Serial.println("[BLE] 警告：手机未订阅 Notify 通知，手机端将收不到回复！");
            Serial.println("[BLE] 请在手机 App 中开启 TX 特征（6E400003）的'订阅通知/Notify'功能");
        }
    }
    else
    {
        Serial.println("[BLE] 手机未连接，无法发送 BLE 确认信息");
    }
}





// BLE 服务端回调（连接/断开）
class MyServerCallbacks : public BLEServerCallbacks
{
    void onConnect(BLEServer *pServer)
    {
        deviceConnected = true;
        Serial.println("BLE device connected");
    }

    void onDisconnect(BLEServer *pServer)
    {
        deviceConnected = false;
        Serial.println("BLE device disconnected");
        // 重新开始广播，方便再次连接
        BLEDevice::startAdvertising();
    }
};


// BLE 接收回调（手机发送数据）
class MyCallbacks : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *pCharacteristic)
    {
        std::string value = pCharacteristic->getValue();

        if (value.length() > 0)
        {
            // 取第一个字符作为指令
            char cmd = value[0];
            Serial.print("BLE received: ");
            Serial.println(cmd);
            // 与按键共用队列，避免两个任务同时改写 PWM 或覆盖增量角度。
            enqueueControlCommand({ControlAction::Bluetooth, cmd});
        }
    }
};


void setup()
{

    Serial.begin(115200);
    delay(500);
    Serial.println("ESP32 BLE Servo Control starting...");

    controlQueue = xQueueCreate(CONTROL_QUEUE_LENGTH, sizeof(ControlCommand));
    configASSERT(controlQueue != nullptr);
    // 按键另一端接 GND，松开为 HIGH、按下为 LOW。
    pinMode(BUTTON_CW_PIN, INPUT_PULLUP);
    pinMode(BUTTON_CCW_PIN, INPUT_PULLUP);

    // Arduino-ESP32 2.x 的 LEDC API：配置 50Hz、14位分辨率，并连接 GPIO15。
    // 连续版上电先停止，再显示屏幕和启动 BLE；不执行所谓“回90°”。
    const double configuredFrequency = ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    configASSERT(configuredFrequency > 0);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);
    Serial.printf("[PWM INIT] timer=%.2f Hz, resolution=%d bits; 20ms period, 0.5~2.5ms high pulse\n",
                  configuredFrequency, PWM_RESOLUTION);
    if (SERVO_CONTINUOUS_ROTATION)
    {
        servoStop();
        Serial.println("[SERVO] Continuous mode; stopped, logical reference=90 deg (not homed)");
        Serial.println("[SERVO] Calibrate CW/CCW_MS_PER_30_DEG; OLED shows ESTIMATED angle only");
    }
    else
    {
        servoWriteAngle(INITIAL_ANGLE);
    }
    initOled();

    // ===== 初始化 BLE =====
    BLEDevice::init("ESP32_Servo");  // 蓝牙设备名称

    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    // 创建 UART 服务
    BLEService *pService = pServer->createService(BLE_SERVICE_UUID);

    // 创建 RX 特征（手机写入）
    // 同时支持 WRITE（带响应）和 WRITE_NR（无响应），兼容更多蓝牙调试助手 App
    BLECharacteristic *pRxCharacteristic =
        pService->createCharacteristic(
            BLE_CHAR_RX_UUID,
            BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
        );
    pRxCharacteristic->setCallbacks(new MyCallbacks());


    // 创建 TX 特征（ESP32 通知手机）
    pTxCharacteristic =
        pService->createCharacteristic(
            BLE_CHAR_TX_UUID,
            BLECharacteristic::PROPERTY_NOTIFY
        );
    pTxCharacteristic->addDescriptor(new BLE2902());

    pService->start();

    // 开始广播
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.println("BLE advertising started, device name: ESP32_Servo");

    // 独立扫描按键，避免软件 I2C 刷屏期间漏掉短按。
    const BaseType_t taskCreated = xTaskCreate(
        buttonTask, "buttons", 2048, nullptr, 1, nullptr);
    configASSERT(taskCreated == pdPASS);
    Serial.printf("[KEY] K1=GPIO%d CW +30, K2=GPIO%d CCW -30; servo=GPIO%d\n",
                  BUTTON_CW_PIN, BUTTON_CCW_PIN, SERVO_PIN);


}



void loop()
{
    // PWM 和角度只在主循环中更新，保持按键、蓝牙与 OLED 使用同一个值。
    ControlCommand command;
    // 一轮只处理一条，动作完成并停止后及时刷新 OLED，再执行排队的下一条。
    if (xQueueReceive(controlQueue, &command, 0) == pdTRUE)
    {
        switch (command.action)
        {
            case ControlAction::Bluetooth:
                handleBluetoothCommand(command.bluetoothCommand);
                break;
            case ControlAction::Clockwise:
                servoWriteAngle(currentAngle.load() + OFFSET_ANGLE);
                Serial.printf("[KEY1] CW +30, target=%d deg\n", currentAngle.load());
                break;
            case ControlAction::Counterclockwise:
                servoWriteAngle(currentAngle.load() - OFFSET_ANGLE);
                Serial.printf("[KEY2] CCW -30, target=%d deg\n", currentAngle.load());
                break;
        }
    }

    // 首次上电未响应时每 3 秒重试，避免仅探测一次就永久黑屏。
    static uint32_t lastOledRetry = 0;
    if (!oledReady && millis() - lastOledRetry >= 3000)
    {
        lastOledRetry = millis();
        initOled();
    }

    // I2C 操作仅在主循环执行，不阻塞 BLE 写入回调；角度变化时才刷新。
    updateOledAngle();
    delay(10);
}
