//
// Created by boyne on 2026/12/10.
//

#ifndef GIMBALYAW_H
#define GIMBALYAW_H

#include "ChassisFSM.h"
#include "2_Device/Motor/Motor_Ktech/dvc_motor_ktech.h"

namespace GimbalYaw
{
    // MS9015 V3 节点编号，需与电机上位机设置一致。
    inline constexpr uint8_t Motor_ID = 0x01;

    extern Class_Motor_Ktech_MS9015 Motor;

    struct Diagnostics
    {
        Chassis_FSM::Chassis_Mode mode;
        float body_rate;
        float command;
        float heading_error;
        // 0 停止，1 电机反馈异常，2 陀螺仪无效，3 等待使能，
        // 4 手动，5 航向闭环，6 陀螺仪积分，7 发送失败。
        uint8_t status;
    };
    extern Diagnostics diagnostics;

    void Init();

    // 每 1 ms 调用，Normal 手动偏航，Spin 保持地面航向。
    void Update(Chassis_FSM::Chassis_Mode mode, int16_t stick);
}

#endif
