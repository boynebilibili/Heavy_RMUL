//
// Created by boyne on 2026/12/10.
//

#ifndef CHASSIS_POWERCONTROL_H
#define CHASSIS_POWERCONTROL_H

#include <cstdint>

namespace Power_Control
{
    inline constexpr float Base_Power_Limit_W = 50.0f;

    struct Supercap_Status
    {
        bool online = false;
        float available_discharge_power_w = 0.0f;
    };

    // 预留超电状态输入。当前预算固定为 Base_Power_Limit_W。
    float Get_Power_Budget(const Supercap_Status &supercap = {});

    struct Wheel_Command
    {
        int16_t command;
        // 以 C620 CAN 电流指令为自变量的功率模型系数。
        float quadratic;
        float linear;
        float constant;
    };

    struct Diagnostics
    {
        float requested_power_w = 0.0f;
        float limited_power_w = 0.0f;
        // 分配各轮功率预算时使用的比例，1.0 表示不限幅。
        float power_ratio = 1.0f;
    };

    Diagnostics Get_Diagnostics();

    void Reset_Diagnostics();

    // 以 W 为单位分配四轮功率预算，原地更新 CAN 电流指令。
    void Limit(Wheel_Command (&wheels)[4], float max_power_w);
}

#endif
