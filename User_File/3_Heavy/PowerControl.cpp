//
// Created by boyne on 2026/12/10.
//

#include "PowerControl.h"

#include <algorithm>
#include <cstdlib>

namespace Power_Control
{
    namespace
    {
        Diagnostics diagnostics;

        struct Wheel_Power
        {
            float requested;
            float minimum;
            int16_t minimum_command;
        };

        float Estimate_Power(const Wheel_Command &wheel, int16_t command)
        {
            const float current = command;
            const float power = (wheel.quadratic * current + wheel.linear) * current + wheel.constant;
            // 回馈功率不抵扣其他轮的功耗。
            return std::max(0.0f, power);
        }

        int16_t Find_Minimum_Command(const Wheel_Command &wheel)
        {
            const int16_t low = std::min<int16_t>(0, wheel.command);
            const int16_t high = std::max<int16_t>(0, wheel.command);
            if (wheel.quadratic <= 0.0f)
                return Estimate_Power(wheel, 0) < Estimate_Power(wheel, wheel.command) ? 0 : wheel.command;

            // 在原指令方向内找二次模型的最低点，并比较相邻整数指令。
            const float vertex = -wheel.linear / (2.0f * wheel.quadratic);
            const float bounded = std::clamp(vertex, static_cast<float>(low), static_cast<float>(high));
            const auto first = static_cast<int16_t>(bounded);
            if (bounded == first)
                return first;
            const auto second = static_cast<int16_t>(first + (bounded < 0.0f ? -1 : 1));
            return Estimate_Power(wheel, second) < Estimate_Power(wheel, first) ? second : first;
        }

        int16_t Command_For_Power(const Wheel_Command &wheel, const Wheel_Power &power, float target)
        {
            if (power.requested <= target)
                return wheel.command;

            // 从最低功耗点朝原指令搜索，以最终发出的整数指令评估功率。
            int16_t feasible = power.minimum_command;
            int16_t over_budget = wheel.command;
            while (std::abs(over_budget - feasible) > 1)
            {
                const auto middle = static_cast<int16_t>((feasible + over_budget) / 2);
                if (Estimate_Power(wheel, middle) <= target)
                    feasible = middle;
                else
                    over_budget = middle;
            }
            return feasible;
        }
    }

    float Get_Power_Budget(const Supercap_Status &)
    {
        return Base_Power_Limit_W;
    }

    Diagnostics Get_Diagnostics()
    {
        return diagnostics;
    }

    void Reset_Diagnostics()
    {
        diagnostics = {};
    }

    void Limit(Wheel_Command (&wheels)[4], float max_power_w)
    {
        Wheel_Power powers[4];
        float requested_total = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            powers[i].requested = Estimate_Power(wheels[i], wheels[i].command);
            requested_total += powers[i].requested;
        }
        if (requested_total <= max_power_w)
        {
            diagnostics = {requested_total, requested_total, 1.0f};
            return;
        }

        float minimum_total = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            auto &power = powers[i];
            power.minimum_command = Find_Minimum_Command(wheels[i]);
            power.minimum = Estimate_Power(wheels[i], power.minimum_command);
            if (power.minimum >= power.requested)
            {
                power.minimum_command = wheels[i].command;
                power.minimum = power.requested;
            }
            minimum_total += power.minimum;
        }

        float ratio = 0.0f;
        if (minimum_total < max_power_w)
        {
            // 同一比例缩减各轮功率。某轮触及功率下限时，由其余轮补足减量。
            float upper = 1.0f;
            for (int step = 0; step < 20; ++step)
            {
                const float middle = (ratio + upper) * 0.5f;
                float total = 0.0f;
                for (const auto &power : powers)
                    total += std::max(power.minimum, power.requested * middle);

                if (total <= max_power_w)
                    ratio = middle;
                else
                    upper = middle;
            }
        }

        // 若最小总功耗仍然超预算，各轮采用该方向下可达到的最低功耗。
        float limited_total = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            auto &wheel = wheels[i];
            const auto &power = powers[i];
            const float target = std::max(power.minimum, power.requested * ratio);
            wheel.command = Command_For_Power(wheel, power, target);
            limited_total += Estimate_Power(wheel, wheel.command);
        }
        diagnostics = {requested_total, limited_total, ratio};
    }
}
