//
// Created by boyne on 2026/12/10.
//

#include "InterBoardCommunication.h"

#include "1_Middleware/Driver/UART/drv_uart.h"
#include "usart.h"

namespace InterBoardCommunication
{
    namespace
    {
        // DMA 持有此缓冲区，直到 UART 发送完成。
        uint8_t tx_frame[] = {0xa5, 0x5a, 0, 0};

        uint8_t Calculate_Crc8(uint8_t crc)
        {
            for (unsigned bit = 0; bit < 8; ++bit)
            {
                const bool high_bit = (crc & 0x80U) != 0;
                crc = static_cast<uint8_t>(crc << 1);
                if (high_bit)
                    crc ^= 0x07U;
            }
            return crc;
        }
    }

    bool Send_Chassis_Mode(Chassis_FSM::Chassis_Mode mode)
    {
        if (huart7.gState != HAL_UART_STATE_READY)
            return false;

        uint8_t state;
        switch (mode)
        {
            case Chassis_FSM::DISABLE: state = 0; break;
            case Chassis_FSM::NORMAL: state = 1; break;
            case Chassis_FSM::SPIN: state = 2; break;
            case Chassis_FSM::CLIMB: state = 3; break;
            default: return false;
        }

        tx_frame[2] = state;
        tx_frame[3] = Calculate_Crc8(state);
        return UART_Transmit_Data(&huart7, tx_frame, sizeof(tx_frame)) == HAL_OK;
    }
}
