#include <Arduino.h>
#include <WiFi.h>
#include <BluetoothSerial.h>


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


// 蓝牙串口对象
BluetoothSerial SerialBT;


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
    switch (cmd)
    {
        case '0':
            // 舵机调整到 0° 位置
            servoWriteAngle(0);
            SerialBT.println("Servo -> 0 deg");
            break;

        case '1':
            // 以初始位置(90°)为基准向左偏转30° -> 60°
            servoWriteAngle(INITIAL_ANGLE - OFFSET_ANGLE);
            SerialBT.println("Servo -> left 30 deg (60 deg)");
            break;

        case '2':
            // 以初始位置(90°)为基准向右偏转30° -> 120°
            servoWriteAngle(INITIAL_ANGLE + OFFSET_ANGLE);
            SerialBT.println("Servo -> right 30 deg (120 deg)");
            break;

        default:
            // 未知指令，提示用户
            SerialBT.println("Unknown command. Send 0 / 1 / 2");
            break;
    }
}


void setup()
{

    Serial.begin(115200);

    // 初始化蓝牙串口（设备名：ESP32_Servo）
    SerialBT.begin("ESP32_Servo");
    Serial.println("Bluetooth started, device name: ESP32_Servo");


    // ESP32 Arduino Core 2.x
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
    // 检查蓝牙是否有数据
    if (SerialBT.available())
    {
        char cmd = SerialBT.read();
        handleBluetoothCommand(cmd);
    }

    // 小延时，避免占用过多CPU
    delay(10);
}
