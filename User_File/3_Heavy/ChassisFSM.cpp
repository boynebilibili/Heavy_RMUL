//
// Created by boyne on 2026/12/10.
//

#include "ChassisFSM.h"

#include "2_Device/Remote/dr16.h"

namespace Chassis_FSM
{
    namespace
    {
        constexpr int16_t arming_dead_zone = 10;
        constexpr uint8_t switch_up = 1;
        constexpr uint8_t switch_middle = 3;
        constexpr uint8_t switch_down = 2;

        Chassis_Mode mode = DISABLE;
        bool ready_to_arm = false;
    }

    void Reset()
    {
        mode = DISABLE;
        ready_to_arm = false;
    }

    Chassis_Mode Update(const DR16::Remote_Data &remote, bool remote_online)
    {
        if (!remote_online)
        {
            Reset();
            return mode;
        }

        // 左拨杆：上挡失能，中挡正常行驶，下挡小陀螺。
        const auto left_switch = remote.s[0];
        switch (left_switch)
        {
            case switch_up:
                Reset();
                ready_to_arm = true;
                return mode;

            case switch_middle:
            case switch_down:
                break;

            default:
                Reset();
                return mode;
        }

        const auto right_switch = remote.s[1];
        // 右上档暂未定义，左中时保持失能。
        if ((right_switch != switch_up && right_switch != switch_middle && right_switch != switch_down) ||
            (left_switch == switch_middle && right_switch == switch_up))
        {
            Reset();
            return mode;
        }

        if (mode == DISABLE)
        {
            if (!ready_to_arm)
                return mode;

            // 离开失能挡前，四个摇杆通道必须回中。
            for (int i = 0; i < 4; ++i)
            {
                if (remote.ch[i] < -arming_dead_zone ||
                    remote.ch[i] > arming_dead_zone)
                {
                    Reset();
                    return mode;
                }
            }
            ready_to_arm = false;
        }

        // 左下优先旋转，只有左中时才由右拨杆选择行驶或上台阶。
        if (left_switch == switch_down)
            mode = SPIN;
        else
            mode = right_switch == switch_middle ? CLIMB : NORMAL;
        return mode;
    }
}
