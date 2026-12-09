//
// Created by boyne on 2026/12/9.
//
#include "ChassisKinematics.h"
#include "1_Middleware/Algorithm/Matrix/alg_matrix.h"

namespace Chassis_Kinematics
{
    // ==================== 机械参数 ====================

    float L = 0.36f;
    float W = 0.36f;
    float R = 0.075f;

    // ==================== 运动学逆解 ====================

    void Inverse(float vx, float vy, float wz,
                 float omega[4])
    {
        float a = W / 2.0f;
        float b = L / 2.0f;

        // 雅可比矩阵
        float J_Data[12] =
        {
            1.0f, 1.0f, -(a + b),
           -1.0f, 1.0f,  (a + b),
            0.0f, 1.0f, -a,
            0.0f, 1.0f,  a
       };

        Class_Matrix_f32<4, 3> J(J_Data);

        // 底盘速度列向量
        float V_Data[3] = {vx, vy, wz};

        Class_Matrix_f32<3, 1> V(V_Data);

        // 计算四个车轮目标角速度
        Class_Matrix_f32<4, 1> Omega = (J * V) / R;

        // 输出解算结果
        for (int i = 0; i < 4; i++)
        {
            omega[i] = Omega[i][0];
        }
    }

    // ==================== 运动学正解 ====================

    void Forward(const float omega[4],
                 float &vx, float &vy, float &wz)
    {
        float a = W / 2.0f;
        float b = L / 2.0f;

        // 自转角速度
        wz = R * (omega[RB] - omega[LB])
             / (2.0f * a);

        // 横移速度
        vx = R * (omega[LF] - omega[RF])
             / 2.0f + (a + b) * wz;

        // 前进速度
        vy = R * (omega[LF] + omega[RF]
                  + omega[LB] + omega[RB]) / 4.0f;
    }
}