//
// Created by boyne on 2026/12/9.
//

#ifndef CHASSISCONTROL_H
#define CHASSISCONTROL_H

namespace DR16
{
    struct Remote_Data;
}

namespace Chassis_Control
{
    extern float Target_Vx;
    extern float Target_Vy;
    extern float Target_Wz;

    void Run_Normal(const DR16::Remote_Data &remote);
    void Run_Spin(const DR16::Remote_Data &remote);
    void Run_Climb(bool extend);
    void Disable();
}

#endif
