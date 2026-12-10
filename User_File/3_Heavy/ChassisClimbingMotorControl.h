//
// Created by boyne on 2026/12/9.
//

#ifndef CHASSISCLIMBINGMOTORCONTRAL_H
#define CHASSISCLIMBINGMOTORCONTRAL_H
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"

namespace Climb
{
    inline constexpr uint8_t Motor_0_ID = 0x03;
    inline constexpr uint8_t Motor_1_ID = 0x02;
    inline constexpr uint8_t Motor_0_Feedback_ID = 0x13;
    inline constexpr uint8_t Motor_1_Feedback_ID = 0x12;

    extern Class_Motor_DM_Normal Motor[2];

    void Init();

    void Enable();
    void Disable();

    void Set_Position(float left_angle, float right_angle, float max_omega);

    void Update();

    bool Is_Online();
    bool Is_Ready();
    bool Is_In_Position();
}

#endif

