//
// Created by boyne on 2026/12/9.
//

#ifndef CHASSISCONTROL_H
#define CHASSISCONTROL_H

namespace Chassis_Control
{
    enum Chassis_Mode
    {
        DISABLE,
        NORMAL,
        CLIMB
    };

    extern Chassis_Mode Mode;

    extern float Target_Vx;
    extern float Target_Vy;
    extern float Target_Wz;

    void Init();

    void Update();

    void Disable();
}

#endif