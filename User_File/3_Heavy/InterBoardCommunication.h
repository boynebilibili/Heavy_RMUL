//
// Created by boyne on 2026/12/10.
//

#ifndef INTERBOARDCOMMUNICATION_H
#define INTERBOARDCOMMUNICATION_H

#include "ChassisFSM.h"

namespace InterBoardCommunication
{
    // UART7，115200 8N1。帧：A5 5A 状态 CRC8。
    // 状态编号：0 失能，1 正常行驶，2 小陀螺，3 上台阶。
    // CRC8 仅覆盖状态字节，poly=0x07，init=0，xorout=0，不反射。
    // 从同一个任务每 20 ms 调用一次。忙或启动发送失败时返回 false。
    bool Send_Chassis_Mode(Chassis_FSM::Chassis_Mode mode);
}

#endif
