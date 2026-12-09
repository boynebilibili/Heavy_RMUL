//
// Created by boyne on 2026/12/9.
//

#include "ChassisControl.h"
#include "ChassisMotor.h"
#include "2_Device/Remote/dr16.h"
#include <cstring>

namespace Chassis_Control
{
    // ==================== 底盘状态 ====================

    Chassis_Mode Mode = DISABLE;

    bool Ready = false;

    // ==================== 底盘目标速度 ====================

    float Target_Vx = 0.0f;  // 前进速度 m/s
    float Target_Vy = 0.0f;  // 横移速度 m/s
    float Target_Wz = 0.0f;  // 自转速度 rad/s

    // ==================== 控制参数 ====================

    float Max_Vx = 0.5f;
    float Max_Vy = 0.5f;
    float Max_Wz = 1.0f;

    int16_t Dead_Zone = 10;

    // 单电机测试参数（后续删除）
    uint8_t Test_Motor_ID = 2;
    float Test_Max_Omega = 2.0f;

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
        Mode = DISABLE;
        Ready = false;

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

    // ==================== 初始化 ====================

    void Init()
    {
        Disable();
    }

    // ==================== 主控制任务 ====================

    void Update()
    {
        DR16::Remote_Data remote = {};

        // 每周期先清除电机输出
        memset(CAN1_0x200_Tx_Data, 0, 8);

        // 遥控器掉线保护
        if (!DR16::Get_Data(remote))
        {
            Disable();
            return;
        }

        // 测试电机编号及在线检查
        if (Test_Motor_ID >= 4 ||
            Chassis_Motor::Motor[Test_Motor_ID].Get_Status()
            != Motor_DJI_Status_ENABLE)
        {
            Disable();
            return;
        }

        // ==================== 模式选择 ====================

        switch (remote.s[0])
        {
            // 下挡：失能，并允许后续重新使能
            case 2:
            {
                Disable();
                Ready = true;
                return;
            }

            // 中挡：正常行驶模式
            case 3:
            {
                if (Mode != NORMAL)
                {
                    // 必须经过下挡才能重新使能
                    if (!Ready)
                    {
                        Disable();
                        return;
                    }

                    // 使能前检查四个摇杆是否回中
                    for (int i = 0; i < 4; i++)
                    {
                        if (remote.ch[i] < -Dead_Zone ||
                            remote.ch[i] > Dead_Zone)
                        {
                            Disable();
                            return;
                        }
                    }

                    Mode = NORMAL;
                    Ready = false;
                }

                break;
            }

            // 上挡：预留上台阶模式
            case 1:
            {
                // TODO: Chassis_Climb
                // 尚未实现，暂时禁止电机输出
                Disable();
                return;
            }

            default:
            {
                Disable();
                return;
            }
        }

        // ==================== 正常行驶 ====================

        if (Mode == NORMAL)
        {
            // 遥控器映射为底盘目标速度
            Target_Vx = Remote_Map(remote.ch[1], Max_Vx);
            Target_Vy = Remote_Map(remote.ch[0], Max_Vy);
            Target_Wz = Remote_Map(remote.ch[2], Max_Wz);

            // ==========================================
            // TODO: ChassisKinematics 运动学解算
            // ==========================================


            // ==========================================
            // 临时单电机遥控测试
            // 完成运动学解算后删除下面这部分
            // ==========================================

            float target_omega =
                Remote_Map(remote.ch[1], Test_Max_Omega);

            Chassis_Motor::Motor[Test_Motor_ID]
                .Set_Target_Omega(target_omega);

            Chassis_Motor::Motor[Test_Motor_ID]
                .TIM_Calculate_PeriodElapsedCallback();
        }
    }
}