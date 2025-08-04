#ifndef CONTROL_H
#define CONTROL_H

#include <unistd.h>
#include "A_GTIM_PWM.hpp"
#include "A_HW_GPIO.hpp"
#include "A_PWM.hpp"

void ControlInit();
void ControlMain();
void ControlExit();
void setMotorSpeed(float speed);

extern SetPWM ServoPWM;
extern GtimPwm LMotorPWM;
extern GtimPwm RMotorPWM;
extern HWGpio LMotoDir;
extern HWGpio RMotoDir;
extern HWGpio motorNsleep;

#endif