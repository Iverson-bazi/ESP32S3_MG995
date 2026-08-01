#include <Arduino.h>
#include <WiFi.h>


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



void setup()
{

    Serial.begin(115200);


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


    servoWriteAngle(90);


}



void loop()
{
    // 每秒向左偏转10°
    servoWriteAngle(90 - 10);
    delay(1000);

    // 每秒向右偏转20°
    servoWriteAngle(90 + 20);
    delay(1000);
}
