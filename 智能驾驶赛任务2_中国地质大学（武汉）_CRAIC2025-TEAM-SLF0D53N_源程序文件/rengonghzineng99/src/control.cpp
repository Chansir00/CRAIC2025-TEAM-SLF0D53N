#include "control.h"
#include <atomic>
#include <cmath>   
#include <algorithm> 


#include <iostream>

#include "GPIO.h" 
#include "MotorController.h"
#include "global.h"

MotorController* motorController[2] = { nullptr, nullptr };
GPIO mortorEN(73);
float mortor_kp = 220;
float mortor_ki = 20;
float mortor_kd = 10;

//dian
GtimPwm LMotorPWM(89, 3, LS_GTIM_INVERSED, 10000,1300);
GtimPwm RMotorPWM(88, 2, LS_GTIM_INVERSED, 10000,1300);
HWGpio LMotoDir(12, GPIO_Mode_Out);
HWGpio RMotoDir(13, GPIO_Mode_Out);
HWGpio motorNsleep(73, GPIO_Mode_Out);
ENCODER encoderL(0, 75);
ENCODER encoderR(3, 72);
//duo
SetPWM ServoPWM(PWM1,2000000, 1600000, "inversed");

static double left_current_speed = 0.0;
static double right_current_speed = 0.0;
static double integral_error_left = 0.0;
static double integral_error_right = 0.0;
static double prev_error_left = 0.0;
static double prev_error_right = 0.0;

void ControlInit()
{
    // mortorEN.setDirection("out");
    // mortorEN.setValue(1);
    // const int pwmchip[2] = { 8, 8 };
    // const int pwmnum[2] = { 2, 1 };
    // const int gpioNum[2] = { 12, 13 };
    // const int encoder_pwmchip[2] = { 0, 3 };
    // const int encoder_gpioNum[2] = { 75, 72 };
    // const int encoder_dir[2] = { 1, -1 };
    // const unsigned int period_ns = 50000; // 20 kHz

    // for (int i = 0; i < 2; ++i) {
    //     motorController[i] = new MotorController(pwmchip[i], pwmnum[i], gpioNum[i], period_ns,
    //         mortor_kp, mortor_ki, mortor_kd, 0,
    //         encoder_pwmchip[i], encoder_gpioNum[i], encoder_dir[i]);
    // }
//bian
    //LS_PwmEncoder encoderL(0, 75);
    //LS_PwmEncoder encoderR(3, 72); 
// //dian
//     GtimPwm LMotorPWM(89, 3, LS_GTIM_INVERSED, 10000, 2000);
//     GtimPwm RMotorPWM(88, 2, LS_GTIM_INVERSED, 10000, 2000);
//     HWGpio LMotoDir(12, GPIO_Mode_Out);
//     HWGpio RMotoDir(13, GPIO_Mode_Out);
//     HWGpio motorNsleep(73, GPIO_Mode_Out);
// //duo
//     SetPWM ServoPWM(PWM1,2000000, 1500000, "inversed");
    motorNsleep.SetGpioValue(1);
    LMotoDir.SetGpioValue(1);
    RMotoDir.SetGpioValue(1);
    LMotorPWM.Enable();
    RMotorPWM.Enable();
    ServoPWM.Enable();
}

// void ControlMain()
// {
//     if (readFlag(start_file)) {
    
    

//      }
//     return;
// }


void ControlMain()
{
    // 仅当启动标志为真时执行控制
    if (readFlag(start_file)) {
        
        // 1. 读取目标速度（单位：RPS，从文件获取）
        double target_speed = ::target_speed;
        //double target_speed = speed;
        
        // 2. 读取当前速度（单位：RPS）
        left_current_speed = -encoderL.pulse_counter_update() ;
        right_current_speed = encoderR.pulse_counter_update() ;
        //std::cerr<<"left_current_speed:"<<left_current_speed<<"right_current_speed:"<<right_current_speed<<"target_speed"<<target_speed<<std::endl;
        
        // 3. 计算误差
        float error_left = target_speed - left_current_speed;
        float error_right = target_speed - right_current_speed;
        integral_error_left += error_left;
        integral_error_right += error_right;
        const double MAX_INTEGRAL = 100.0;
        integral_error_left = std::clamp(integral_error_left, -MAX_INTEGRAL, MAX_INTEGRAL);
        integral_error_right = std::clamp(integral_error_right, -MAX_INTEGRAL, MAX_INTEGRAL);
        
        // 4. PID控制计算（增量式PID）
        float OUTL = error_left * mortor_kp + integral_error_left * mortor_ki + (error_left - prev_error_left) * mortor_kd;
        float OUTR = error_right * mortor_kp + integral_error_right * mortor_ki + (error_right - prev_error_right) * mortor_kd;
        prev_error_left = error_left;
        prev_error_right = error_right;

        LMotoDir.SetGpioValue(OUTL > 0 ? 1 : 0); // 设置方向
        RMotoDir.SetGpioValue(OUTR > 0 ? 1 : 0); // 设置方向

        float outL = std::clamp(abs(OUTL), 0.0f, 0.50f*static_cast<float>(10000.0f));
        float outR = std::clamp(abs(OUTR), 0.0f, 0.50f*static_cast<float>(10000.0f));

        LMotorPWM.SetDutyCycle(static_cast<int>(outL));
        RMotorPWM.SetDutyCycle(static_cast<int>(outR));
        //std::cerr<<"outL:"<<outL<<
            //" outR:"<<outR<<std::endl;
    } else {
        // 当启动标志为假时，停止电机
        LMotorPWM.SetDutyCycle(0);
        RMotorPWM.SetDutyCycle(0);
        
        // 重置积分误差
        integral_error_left = 0.0;
        integral_error_right = 0.0;
        prev_error_left = 0.0;
        prev_error_right = 0.0;
    }
}

void setMotorSpeed(float speed)
{
    // 安全范围限制
    const float MAX_SPEED = 1000.0; // 最大速度 (RPS)
    double clamped_speed = std::clamp(speed, -MAX_SPEED, MAX_SPEED);
    target_speed = clamped_speed;
}


void ControlExit()
{
    // for (int i = 0; i < 2; ++i) {
    //     delete motorController[i];
    //     std::cout << "motor" << i << "deleted\n";
    // }
    // mortorEN.setValue(0);
    LMotorPWM.SetDutyCycle(0);
    RMotorPWM.SetDutyCycle(0);
    ServoPWM.SetDutyCycle(160000);
}
