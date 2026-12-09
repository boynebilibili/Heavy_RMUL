//
// Created by boyne on 2026/12/9.
//

#ifndef CHASSISCLIMBINGMOTORCONTRAL_H
#define CHASSISCLIMBINGMOTORCONTRAL_H
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"

namespace Climb
{
    extern Class_Motor_DM_Normal Motor[2];

    void Init();

    void Enable();
    void Disable();

    void Set_Position(float angle, float max_omega);

    void Update();

    bool Is_Online();
    bool Is_In_Position();
}

#endif

