//
// Created by boyne on 2026/12/9.
//
#ifndef CHASSISKINEMATICS_H
#define CHASSISKINEMATICS_H

namespace Chassis_Kinematics
{
    // 车轮位置编号
    enum Wheel_ID
    {
        LF = 0,
        RF = 1,
        LB = 2,
        RB = 3
    };

    // 底盘机械参数
    extern float L;
    extern float W;
    extern float R;

    // 运动学逆解
    void Inverse(float vx, float vy, float wz,
                 float omega[4]);

    // 运动学正解
    void Forward(const float omega[4],
                 float &vx, float &vy, float &wz);
}

#endif