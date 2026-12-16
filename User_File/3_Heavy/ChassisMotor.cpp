//
// Created by boyne on 2026/12/8.
//

#include "ChassisMotor.h"
#include "PowerControl.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
namespace Chassis_Motor {
    Class_Motor_DJI_C620 Motor[4];

    namespace
    {
        constexpr Enum_Motor_DJI_ID wheel_ids[4] =
        {
            Motor_DJI_ID_0x201,  // 左前
            Motor_DJI_ID_0x202,  // 右前
            Motor_DJI_ID_0x203,  // 左后
            Motor_DJI_ID_0x204   // 右后
        };
    }

    void Init() {
        for (int i = 0; i < 4; ++i)
        {
            auto &motor = Motor[i];
            motor.Init(&hfdcan1, wheel_ids[i]);
            // TODO: 这组 PID 参数由原电流环参数换算，待测。
            motor.PID_Omega.Init(
                1.2155f,       // Kp
                1.6117f,       // Ki
                0.004078f,     // Kd
                0.0f,          // Kf
                0.003662f,     // 积分输出限幅
                3.0f,          // 力矩输出限幅 Nm
                0.001f         // 控制周期 1ms
            );
        }
    }

    void Calculate()
    {
        Power_Control::Wheel_Command commands[4];
        for (int i = 0; i < 4; ++i)
        {
            auto &motor = Motor[i];
            auto &wheel = commands[i];
            wheel.command = motor.Calculate_Command();
            motor.Get_Command_Power_Coefficients(wheel.quadratic, wheel.linear, wheel.constant);
        }

        Power_Control::Limit(commands, Power_Control::Get_Power_Budget());

        for (int i = 0; i < 4; ++i)
        {
            Motor[i].Write_Command(commands[i].command);
        }
    }

    void Alive_Check()
    {
        for (auto &motor : Motor)
        {
            motor.TIM_100ms_Alive_PeriodElapsedCallback();
        }
    }

    void Send()
    {
        CAN_Transmit_Data(&hfdcan1, 0x200,
                          CAN1_0x200_Tx_Data, 8);
    }
}
