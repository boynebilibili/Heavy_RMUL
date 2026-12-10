#include "GimbalYaw.h"
#include "1_Middleware/Algorithm/Basic/alg_basic.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include <cmath>

namespace GimbalYaw
{
    Class_Motor_Ktech_MS9015 Motor;
    Diagnostics diagnostics{};

    namespace
    {
        constexpr float max_omega = 4.0f; // rad/s
        constexpr float heading_kp = 4.0f;
        // BMI088 固定在底盘，偏航轴直驱。电机正方向与机体 Z 轴反向时改为 -1。
        constexpr float yaw_sign = 1.0f;
        bool holding = false;
        float target_heading = 0.0f;
        bool running = false;

        void Stop(uint8_t status = 0)
        {
            holding = false;
            diagnostics = {diagnostics.mode, 0, 0, 0, status};
            if (running)
                running = Motor.CAN_Send_Stop() != HAL_OK;
        }
    }

    void Init()
    {
        Motor.Init(&hfdcan2, Motor_ID);
    }

    void Update(Chassis_FSM::Chassis_Mode mode, int16_t stick)
    {
        static uint8_t count = 0;
        count = count % 100 + 1;
        if (count % 50 == 2)
            Motor.CAN_Send_Status_1();
        if (count % 10 == 4)
            Motor.CAN_Send_Read_Multi_Turn_Angle();

        diagnostics.mode = mode;
        static bool exit_sent = false;
        if (mode == Chassis_FSM::DISABLE || mode == Chassis_FSM::CLIMB)
        {
            holding = false;
            diagnostics = {mode, 0, 0, 0, 0};
            if (!exit_sent && Motor.CAN_Send_Exit() == HAL_OK)
            {
                exit_sent = true;
                running = false;
            }
            return;
        }
        exit_sent = false;
        const bool spin = mode == Chassis_FSM::SPIN;
        const bool manual = stick < -10 || stick > 10;
        if (!spin)
            holding = false;
        if (!spin && !manual)
        {
            Stop();
            return;
        }
        if (count % 10 != 6)
            return;

        const auto feedback = Motor.Get_Feedback();
        const uint32_t now = HAL_GetTick();
        if (!feedback.Has_Status_1 || !feedback.Has_Multi_Turn_Angle ||
            now - feedback.Status_1_Tick >= 100 || now - feedback.Multi_Turn_Angle_Tick >= 100 ||
            feedback.Error_Flags)
        {
            Stop(1);
            return;
        }

        diagnostics = {mode, 0, 0, 0, 4};
        const auto input = Basic_Math_Constrain<int16_t>(stick, -660, 660);
        float omega = manual ? input * (max_omega / 660.0f) : 0.0f;
        if (spin)
        {
            static float body_yaw = 0.0f;
            static uint32_t last_tick = 0;
            static bool used_attitude = false;
            const bool attitude = BSP_BMI088.Has_Fresh_Attitude();
            const float body_rate = BSP_BMI088.Get_Original_Gyro()[2][0];
            if (!BSP_BMI088.Has_Fresh_Gyro() || !std::isfinite(body_rate))
            {
                Stop(2);
                return;
            }
            diagnostics.body_rate = body_rate;
            // 无 EKF 时以陀螺仪积分替代底盘航向。切换参考系时重新锁向。
            if (attitude != used_attitude || now - last_tick > 20U)
                holding = false;
            if (attitude)
                body_yaw = BSP_BMI088.Get_Euler_Angle()[0][0];
            else if (holding)
                body_yaw = std::remainder(body_yaw + body_rate * ((now - last_tick) * 0.001f), 6.283185307f);
            else
                body_yaw = 0.0f;
            last_tick = now;
            used_attitude = attitude;
            const float heading = body_yaw + yaw_sign * feedback.Multi_Turn_Angle;
            if (!std::isfinite(heading))
            {
                Stop(2);
                return;
            }
            // 横推时调节对地转速，松杆时锁定当下朝向。
            if (!holding)
                target_heading = heading;
            holding = !manual;
            if (holding)
            {
                const float error = std::remainder(target_heading - heading, 6.283185307f);
                diagnostics.heading_error = error;
                diagnostics.status = attitude ? 5 : 6;
                omega = yaw_sign * heading_kp * error;
            }
            omega -= yaw_sign * body_rate;
        }

        if (!feedback.Has_Motor_State || feedback.Motor_State == 0x10)
        {
            diagnostics.status = 3;
            if (Motor.CAN_Send_Enter() == HAL_OK)
                running = true;
            return;
        }
        omega = Basic_Math_Constrain<float>(omega, -max_omega, max_omega);
        if (Motor.CAN_Send_Omega(omega) == HAL_OK)
        {
            running = true;
            diagnostics.command = omega;
        }
        else
            diagnostics.status = 7;
    }
}
