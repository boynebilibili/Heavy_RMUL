//
// Created by boyne on 2026/12/9.
//

#include "ChassisClimbingMotorControl.h"
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"
#include <cmath>

namespace Climb
{
    Class_Motor_DM_Normal Motor[2];

    bool Enabled = false;
    bool Ready = false;

    uint32_t Enable_Time = 0;

    void Init()
    {
        // 必须与达妙上位机的控制幅值一致
        constexpr float pmax = 12.5f;
        constexpr float vmax = 45.0f;
        constexpr float tmax = 54.0f;

        Motor[0].Init(
            &hfdcan2,
            0x12,
            0x02,
            Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA,
            pmax,
            vmax,
            tmax
        );

        Motor[1].Init(
            &hfdcan2,
            0x11,
            0x01,
            Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA,
            pmax,
            vmax,
            tmax
        );
    }

    bool Is_Online()
    {
        return
            Motor[0].Get_Status() == Motor_DM_Status_ENABLE &&
            Motor[1].Get_Status() == Motor_DM_Status_ENABLE;
    }

    void Enable()
    {
        if (Enabled || !Is_Online())
            return;

        for (auto &motor : Motor)
        {
            if (motor.Get_Control_Status() !=
                Motor_DM_Control_Status_DISABLE)
                return;
        }

        for (auto &motor : Motor)
        {
            // 使能前保持当前位置
            motor.Set_Control_Angle(motor.Get_Now_Angle());
            motor.Set_Control_Omega(0.2f);

            motor.CAN_Send_Enter();
        }

        Enabled = true;
        Ready = false;
        Enable_Time = HAL_GetTick();
    }

    void Disable()
    {
        Enabled = false;
        Ready = false;

        for (auto &motor : Motor)
        {
            motor.CAN_Send_Exit();
        }
    }

    void Set_Position(
        float left_angle,
        float right_angle,
        float max_omega)
    {
        if (!Ready)
            return;

        if (!std::isfinite(left_angle) ||
            !std::isfinite(right_angle) ||
            !std::isfinite(max_omega) ||
            max_omega <= 0.0f)
            return;

        Motor[0].Set_Control_Angle(left_angle);
        Motor[1].Set_Control_Angle(right_angle);

        for (auto &motor : Motor)
        {
            motor.Set_Control_Omega(max_omega);
        }
    }

    bool Is_In_Position()
    {
        if (!Ready || !Is_Online())
            return false;

        for (auto &motor : Motor)
        {
            if (motor.Get_Control_Status() !=
                Motor_DM_Control_Status_ENABLE)
                return false;

            if (std::fabs(
                motor.Get_Control_Angle() -
                motor.Get_Now_Angle()) > 0.02f)
                return false;

            if (std::fabs(motor.Get_Now_Omega()) > 0.1f)
                return false;
        }

        return true;
    }

    void Update()
    {
        static uint32_t count = 0;

        // 复用原库的100ms在线检测
        if (++count >= 100)
        {
            count = 0;

            for (auto &motor : Motor)
            {
                motor.TIM_100ms_Alive_PeriodElapsedCallback();
            }
        }

        if (!Enabled)
            return;

        if (!Is_Online())
        {
            Disable();
            return;
        }

        bool all_enabled = true;

        for (auto &motor : Motor)
        {
            auto status = motor.Get_Control_Status();

            if (status == Motor_DM_Control_Status_DISABLE)
            {
                all_enabled = false;
            }
            else if (status != Motor_DM_Control_Status_ENABLE)
            {
                Disable();
                return;
            }
        }

        if (!all_enabled)
        {
            if (Ready || HAL_GetTick() - Enable_Time >= 100)
                Disable();

            return;
        }

        Ready = true;

        // 直接复用原库的控制报文发送
        for (auto &motor : Motor)
        {
            motor.TIM_Send_PeriodElapsedCallback();
        }
    }
}