#ifndef DR16_H
#define DR16_H

#include <stdint.h>

namespace DR16
{
    // 遥控器数据结构体
    struct Remote_Data
    {
        // 四个摇杆及扩展通道
        int16_t ch[5];

        // s[0] 左拨杆（第 6 字节高两位），s[1] 右拨杆（位 5:4）
        uint8_t s[2];

        // 鼠标
        int16_t mouse_x;
        int16_t mouse_y;
        int16_t mouse_z;

        uint8_t mouse_l;
        uint8_t mouse_r;

        // 键盘
        uint16_t key;
    };

    // 遥控器解析结果
    extern volatile Remote_Data Data;

    // 调试变量
    extern volatile uint32_t Rx_Count;
    extern volatile uint32_t Error_Count;
    extern volatile uint16_t Last_Length;

    // 最近一次合法数据的接收时间
    extern volatile uint32_t Last_Rx_Tick;

    // 在线状态
    extern volatile bool Online;

    // 初始化
    void Init();

    // 串口接收回调
    void Rx_Callback(uint8_t *Buffer, uint16_t Length);

    // 在线检测
    void Alive_Check();

    // 安全获取完整数据快照
    bool Get_Data(Remote_Data &out);
}

#endif