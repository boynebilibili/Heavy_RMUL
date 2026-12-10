//
// Created by boyne on 2026/12/9.
//

#include "ChassisControl.h"
#include "ChassisClimbingMotorControl.h"
#include "ChassisKinematics.h"
#include "ChassisMotor.h"
#include "2_Device/Remote/dr16.h"
#include <cstring>

namespace Chassis_Control
{
    // ==================== 底盘目标速度 ====================

    float Target_Vx = 0.0f;  // 前进速度 m/s
    float Target_Vy = 0.0f;  // 横移速度 m/s
    float Target_Wz = 0.0f;  // 自转速度 rad/s

    // ==================== 控制参数 ====================

    float Max_Vx = 0.5f;
    float Max_Vy = 0.5f;
    float Max_Wz = 1.0f;

    int16_t Dead_Zone = 10;

    // ==================== 遥控器映射 ====================

    float Remote_Map(int16_t ch, float max_value)
    {
        // 死区处理
        if (ch >= -Dead_Zone && ch <= Dead_Zone)
        {
            return 0.0f;
        }

        // 输入限幅
        if (ch > 660) ch = 660;
        if (ch < -660) ch = -660;

        // 归一化并映射
        return ch / 660.0f * max_value;
    }

    // ==================== 失能 ====================

    void Disable()
    {
        Target_Vx = 0.0f;
        Target_Vy = 0.0f;
        Target_Wz = 0.0f;

        for (auto &motor : Chassis_Motor::Motor)
        {
            motor.Set_Target_Omega(0.0f);

            motor.PID_Omega.Set_Integral_Error(0);
        }

        // 清除四个电机的电流指令
        memset(CAN1_0x200_Tx_Data, 0, 8);
    }

    namespace
    {
        void Apply_Drive(const DR16::Remote_Data &remote, float wz)
        {
            Target_Vx = Remote_Map(remote.ch[3], Max_Vx);
            Target_Vy = Remote_Map(remote.ch[2], Max_Vy);
            Target_Wz = wz;

            // 运动学的 x 对应横移，y 对应前进。
            float wheel_omega[4];
            Chassis_Kinematics::Inverse(Target_Vy, Target_Vx, Target_Wz, wheel_omega);
            wheel_omega[Chassis_Kinematics::LB] *= -1.0f;
            wheel_omega[Chassis_Kinematics::RF] *= -1.0f;


            for (int i = 0; i < 4; ++i)
            {
                Chassis_Motor::Motor[i].Set_Target_Omega(6.0 * wheel_omega[i]);
            }
            Chassis_Motor::Calculate();
        }
    }

    void Run_Normal(const DR16::Remote_Data &remote)
    {
        Apply_Drive(remote, 0.0f);
    }

    void Run_Spin(const DR16::Remote_Data &remote)
    {
        Apply_Drive(remote, Max_Wz);
    }
    void Run_Climb()
    {
        constexpr float left_angle = 0.9f;
        constexpr float right_angle = -0.9f;
        constexpr float max_omega = 1.0f;
        Climb::Set_Position(left_angle, right_angle, max_omega);
    }

}
