//
// Created by boyne on 2026/12/9.
//

#include "ChassisControl.h"
#include "ChassisClimbingMotorControl.h"
#include "ChassisKinematics.h"
#include "ChassisMotor.h"
#include "PowerControl.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "2_Device/Remote/dr16.h"
#include <algorithm>
#include <cmath>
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
        Power_Control::Reset_Diagnostics();
    }

    namespace
    {
        // 用后轮差速抑制横向滚动阻力引起的偏航。这里只反馈角速度，
        // 不估算摩擦力，也不锁定航向。实测偏航角速度为零时，补偿量为零。
        void Apply_Lateral_Yaw_Compensation(float (&wheel_omega)[4])
        {
            // 正 wz 时若陀螺仪 Z 轴读数为负，改为 -1，确保反馈方向正确。
            constexpr float gyro_yaw_sign = 1.0f;
            constexpr float yaw_rate_kp = 1.0f;          // 每 1 rad/s 偏航对应的单轮修正量（rad/s）
            constexpr float max_wheel_correction = 1.0f; // 单轮限幅（轮侧 rad/s，乘 6 之前）

            if (!BSP_BMI088.Has_Fresh_Gyro())
                return;
            const float yaw_rate = gyro_yaw_sign * BSP_BMI088.Get_Original_Gyro()[2][0];
            if (!std::isfinite(yaw_rate))
                return;

            // 正解中 wz 与 RB - LB 成正比。正偏航时增加 LB、减小 RB，
            // 使后轮差速抵消偏航，同时保持后轮平均目标转速不变。
            const float correction = std::clamp(yaw_rate_kp * yaw_rate,
                                                -max_wheel_correction, max_wheel_correction);
            wheel_omega[Chassis_Kinematics::LB] += correction;
            wheel_omega[Chassis_Kinematics::RB] -= correction;
        }

        // 运动学轮速到速度环目标的倍率，反馈换算时使用同一系数。
        constexpr float omega_scale = 6.0f;

        // 后轮交叉耦合调节平均轮速，偏航补偿调节左右轮速差。
        void Apply_Rear_Wheel_Coupling(float (&wheel_omega)[4])
        {
            constexpr float sync_kp = 0.5f;          // 按平均轮速误差的 50% 修正目标
            constexpr float max_correction = 0.5f;   // 单轮修正上限，轮侧 rad/s
            const auto &left = Chassis_Motor::Motor[Chassis_Kinematics::LB];
            const auto &right = Chassis_Motor::Motor[Chassis_Kinematics::RB];
            if (left.Get_Status() != Motor_DJI_Status_ENABLE ||
                right.Get_Status() != Motor_DJI_Status_ENABLE)
                return;

            // 左后电机方向相反。撤销下发时的反号和倍率，按轮侧方向求平均。
            const float actual_mean = (right.Get_Now_Omega() - left.Get_Now_Omega()) / (2.0f * omega_scale);
            if (!std::isfinite(actual_mean))
                return;

            // 纯横移时目标均值为零，即 LB + RB = 0。斜移时保留前进分量。
            // 两轮叠加相同修正，保持陀螺仪给出的目标轮速差。
            const float target_mean = 0.5f * (wheel_omega[Chassis_Kinematics::LB] +
                                              wheel_omega[Chassis_Kinematics::RB]);
            const float correction = std::clamp(sync_kp * (target_mean - actual_mean),
                                                -max_correction, max_correction);
            wheel_omega[Chassis_Kinematics::LB] += correction;
            wheel_omega[Chassis_Kinematics::RB] += correction;
        }

        void Apply_Drive(const DR16::Remote_Data &remote, float wz, bool compensate_lateral)
        {
            Target_Vx = Remote_Map(remote.ch[3], Max_Vx);
            Target_Vy = Remote_Map(remote.ch[2], Max_Vy);
            Target_Wz = wz;

            // 运动学的 x 对应横移，y 对应前进。
            float wheel_omega[4];
            Chassis_Kinematics::Inverse(Target_Vy, Target_Vx, Target_Wz, wheel_omega);

            // 普通行驶和上台阶时对横移（含斜移）纠偏，避免抵消主动自转。
            // 左后轮取反后，两台电机的偏航修正同号，均速修正异号。
            if (compensate_lateral && Target_Vy != 0.0f)
            {
                Apply_Lateral_Yaw_Compensation(wheel_omega);
                Apply_Rear_Wheel_Coupling(wheel_omega);
            }

            wheel_omega[Chassis_Kinematics::LB] *= -1.0f;
            wheel_omega[Chassis_Kinematics::RF] *= -1.0f;


            for (int i = 0; i < 4; ++i)
            {
                Chassis_Motor::Motor[i].Set_Target_Omega(omega_scale * wheel_omega[i]);
            }
            Chassis_Motor::Calculate();
        }
    }

    void Run_Normal(const DR16::Remote_Data &remote)
    {
        Apply_Drive(remote, 0.0f, true);
    }

    void Run_Spin(const DR16::Remote_Data &remote)
    {
        Apply_Drive(remote, Max_Wz, false);
    }

    void Run_Climb(bool extend)
    {
        const float angle = extend ? 0.8f : 0.0f;
        constexpr float max_omega = 1.0f;
        Climb::Set_Position(angle, -angle, max_omega);
    }

}
