//
// Created by boyne on 2026/12/8.
//

#ifndef CHASSIS_MOTOR_H
#define CHASSIS_MOTOR_H

#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"

namespace Chassis_Motor
{
    extern Class_Motor_DJI_C620 Motor[4];

    void Init();
    void Calculate();
    void Alive_Check();
    void Send();
}

#endif