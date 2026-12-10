//
// Created by boyne on 2026/12/8.
//

#include "dr16.h"
#include "1_Middleware/Driver/UART/drv_uart.h"

namespace DR16
{
    volatile Remote_Data Data = {};

    volatile uint32_t Rx_Count = 0;
    volatile uint32_t Error_Count = 0;
    volatile uint16_t Last_Length = 0;

    volatile uint32_t Last_Rx_Tick = 0;

    volatile bool Online = false;

    // 是否曾经收到过合法数据
    static volatile bool Has_Valid_Frame = false;


    // ========================================
    // 初始化
    // ========================================

    void Init()
    {
        UART_Init(&huart5, Rx_Callback);
    }


    // ========================================
    // 遥控器数据解析
    // ========================================

    void Rx_Callback(uint8_t *Buffer, uint16_t Length)
    {
        Last_Length = Length;

        // 判断是否为完整的18字节数据帧
        if (Buffer == nullptr || Length != 18)
        {
            Error_Count++;
            return;
        }

        // 临时变量
        Remote_Data temp = {};

        // -----------------------------
        // 摇杆通道解析
        // -----------------------------

        temp.ch[0] =
            (Buffer[0] |
             Buffer[1] << 8) & 0x07FF;

        temp.ch[1] =
            (Buffer[1] >> 3 |
             Buffer[2] << 5) & 0x07FF;

        temp.ch[2] =
            (Buffer[2] >> 6 |
             Buffer[3] << 2 |
             Buffer[4] << 10) & 0x07FF;

        temp.ch[3] =
            (Buffer[4] >> 1 |
             Buffer[5] << 7) & 0x07FF;

        // 扩展通道
        temp.ch[4] =
            (int16_t)(Buffer[16] |
                      Buffer[17] << 8);

        // 减去中值
        for (int i = 0; i < 5; i++)
        {
            temp.ch[i] -= 1024;
        }

        // -----------------------------
        // 拨杆解析
        // -----------------------------

        // 左拨杆
        temp.s[0] = (Buffer[5] >> 6) & 0x03;

        // 右拨杆
        temp.s[1] = (Buffer[5] >> 4) & 0x03;

        // -----------------------------
        // 鼠标解析
        // -----------------------------

        temp.mouse_x =
            (int16_t)(Buffer[6] |
                      Buffer[7] << 8);

        temp.mouse_y =
            (int16_t)(Buffer[8] |
                      Buffer[9] << 8);

        temp.mouse_z =
            (int16_t)(Buffer[10] |
                      Buffer[11] << 8);

        temp.mouse_l = Buffer[12];
        temp.mouse_r = Buffer[13];

        // -----------------------------
        // 键盘解析
        // -----------------------------

        temp.key =
            Buffer[14] | Buffer[15] << 8;

        // -----------------------------
        // 数据合法性检查
        // -----------------------------

        for (int i = 0; i < 4; i++)
        {
            if (temp.ch[i] < -700 ||
                temp.ch[i] > 700)
            {
                Error_Count++;
                return;
            }
        }

        if (temp.s[0] == 0 ||
            temp.s[1] == 0)
        {
            Error_Count++;
            return;
        }

        // -----------------------------
        // 更新遥控器数据
        // -----------------------------

        for (int i = 0; i < 5; i++)
        {
            Data.ch[i] = temp.ch[i];
        }

        Data.s[0] = temp.s[0];
        Data.s[1] = temp.s[1];

        Data.mouse_x = temp.mouse_x;
        Data.mouse_y = temp.mouse_y;
        Data.mouse_z = temp.mouse_z;

        Data.mouse_l = temp.mouse_l;
        Data.mouse_r = temp.mouse_r;

        Data.key = temp.key;

        // 更新时间及计数
        Last_Rx_Tick = HAL_GetTick();

        Rx_Count++;

        Has_Valid_Frame = true;
        Online = true;
    }


    // ========================================
    // 在线检测
    // ========================================

    void Alive_Check()
    {
        uint32_t primask = __get_PRIMASK();

        __disable_irq();

        Online =
            Has_Valid_Frame &&
            (uint32_t)(HAL_GetTick() -
                       Last_Rx_Tick) < 100U;

        __set_PRIMASK(primask);
    }


    // ========================================
    // 获取完整数据
    // ========================================

    bool Get_Data(Remote_Data &out)
    {
        uint32_t primask = __get_PRIMASK();

        __disable_irq();

        bool valid =
            Has_Valid_Frame &&
            (uint32_t)(HAL_GetTick() -
                       Last_Rx_Tick) < 100U;

        if (valid)
        {
            for (int i = 0; i < 5; i++)
            {
                out.ch[i] = Data.ch[i];
            }

            out.s[0] = Data.s[0];
            out.s[1] = Data.s[1];

            out.mouse_x = Data.mouse_x;
            out.mouse_y = Data.mouse_y;
            out.mouse_z = Data.mouse_z;

            out.mouse_l = Data.mouse_l;
            out.mouse_r = Data.mouse_r;

            out.key = Data.key;
        }
        else
        {
            out = {};
        }

        __set_PRIMASK(primask);

        return valid;
    }
}