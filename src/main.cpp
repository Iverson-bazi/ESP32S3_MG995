#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>


#define SERVO_PIN 5

#define PWM_CHANNEL 0
#define PWM_FREQ 50
#define PWM_RESOLUTION 14

// 舵机角度与脉宽对应关系（周期20ms = 20000us）：
//   0°   -> 0.5ms (500us)
//   45°  -> 1.0ms (1000us)
//   90°  -> 1.5ms (1500us)
//   135° -> 2.0ms (2000us)
//   180° -> 2.5ms (2500us)
#define PULSE_MIN_US 500   // 0° 对应脉宽
#define PULSE_MAX_US 2500  // 180° 对应脉宽
#define PWM_PERIOD_US 20000 // 20ms 周期

// 初始位置（舵机中位）
#define INITIAL_ANGLE 90
// 左右偏转角度
#define OFFSET_ANGLE 30


// ===== BLE 配置 =====
// 使用标准 Nordic UART Service (NUS)，兼容大多数蓝牙调试助手 App
#define BLE_SERVICE_UUID        "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_RX_UUID        "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // 手机 -> ESP32（写）
#define BLE_CHAR_TX_UUID        "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP32 -> 手机（通知）

BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;


// 舵机控制函数
void servoWriteAngle(int angle)
{

    if(angle < 0)
        angle = 0;

    if(angle > 180)
        angle = 180;


    // 根据角度线性映射脉宽（0°->500us, 180°->2500us）
    int pulse_us =
        map(angle, 0, 180, PULSE_MIN_US, PULSE_MAX_US);


    // 将脉宽转换为LEDC占空比
    uint32_t duty =
        pulse_us *
        ((1<<PWM_RESOLUTION)-1)
        /
        PWM_PERIOD_US;


    ledcWrite(
        PWM_CHANNEL,
        duty
    );


    // 每次PWM输出成功后，通过串口输出验证信息
    Serial.print("[PWM OK] Servo angle: ");
    Serial.print(angle);
    Serial.print(" deg, pulse: ");
    Serial.print(pulse_us);
    Serial.println(" us");
}


// 处理蓝牙接收到的指令
void handleBluetoothCommand(char cmd)
{
    String reply;

    switch (cmd)
    {
        case '0':
            // 舵机调整到 0° 位置
            servoWriteAngle(0);
            reply = "[OK] 已收到指令 0，舵机已转到 0° 位置";
            break;

        case '1':
            // 以初始位置(90°)为基准向左偏转30° -> 60°
            servoWriteAngle(INITIAL_ANGLE - OFFSET_ANGLE);
            reply = "[OK] 已收到指令 1，舵机已向左偏转 30°（当前 60°）";
            break;

        case '2':
            // 以初始位置(90°)为基准向右偏转30° -> 120°
            servoWriteAngle(INITIAL_ANGLE + OFFSET_ANGLE);
            reply = "[OK] 已收到指令 2，舵机已向右偏转 30°（当前 120°）";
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
            handleBluetoothCommand(cmd);
        }
    }
};


void setup()
{

    Serial.begin(115200);
    delay(500);
    Serial.println("ESP32 BLE Servo Control starting...");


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


    // ===== 初始化舵机 PWM =====
    // ESP32 Arduino Core 3.x
    ledcSetup(
        PWM_CHANNEL,
        PWM_FREQ,
        PWM_RESOLUTION
    );


    ledcAttachPin(
        SERVO_PIN,
        PWM_CHANNEL
    );


    // 上电后舵机回到初始位置（中位 90°）
    servoWriteAngle(INITIAL_ANGLE);


}



void loop()
{
    // BLE 数据接收由回调函数处理，这里无需额外逻辑
    delay(10);
}
