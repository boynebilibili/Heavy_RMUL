//
// Created by boyne on 2026/12/10.
//

#ifndef CHASSISFSM_H
#define CHASSISFSM_H

namespace DR16
{
    struct Remote_Data;
}

namespace Chassis_FSM
{
    enum Chassis_Mode
    {
        DISABLE,
        NORMAL,
        SPIN,
        CLIMB
    };

    void Reset();
    Chassis_Mode Update(const DR16::Remote_Data &remote, bool remote_online);
}

#endif
