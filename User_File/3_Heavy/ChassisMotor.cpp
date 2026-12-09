//
// Created by boyne on 2026/12/8.
//

#include "ChassisMotor.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
namespace Chassis_Motor {
    Class_Motor_DJI_C620 Motor[4];

    void Init() {
        Motor[0].Init(&hfdcan1, Motor_DJI_ID_0x201);
        Motor[1].Init(&hfdcan1, Motor_DJI_ID_0x202);
        Motor[2].Init(&hfdcan1, Motor_DJI_ID_0x203);
        Motor[3].Init(&hfdcan1, Motor_DJI_ID_0x206);

        for (auto &motor : Motor)
        {   //TODO 这个pid参数是牢景代码控制电流换算过来的,待测
            motor.PID_Omega.Init(
                1.2155f,       // Kp
                1.6117f,       // Ki
                0.004078f,     // Kd
                0.0f,          // Kf
                0.003662f,     // 积分输出限幅
                0.5f,          // 力矩输出限幅 Nm
                0.001f         // 控制周期 1ms
            );
        }
    }

    void Calculate()
    {
        for (auto &motor : Motor)
        {
            motor.TIM_Calculate_PeriodElapsedCallback();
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