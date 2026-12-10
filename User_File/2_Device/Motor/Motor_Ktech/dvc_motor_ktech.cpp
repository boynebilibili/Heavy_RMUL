/**
 * @file dvc_motor_ktech.cpp
 * @brief 瓴控 MS9015 V3 电机配置与操作
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_motor_ktech.h"
#include "1_Middleware/Algorithm/Basic/alg_basic.h"
#include <cmath>
#include <cstring>
#include <limits>

/* Private types and functions -----------------------------------------------*/

namespace
{
// 瓴控 CAN 协议 V2.35 / V2.36
// https://www.scribd.com/document/826568712
// https://github.com/han-xudong/pyLKMotor/blob/main/docs/can_protocol.pdf
enum Enum_Motor_Ktech_Command : uint8_t
{
    Motor_Ktech_Command_EXIT = 0x80,
    Motor_Ktech_Command_STOP = 0x81,
    Motor_Ktech_Command_ENTER = 0x88,
    Motor_Ktech_Command_READ_MULTI_TURN_ANGLE = 0x92,
    Motor_Ktech_Command_READ_SINGLE_TURN_ANGLE = 0x94,
    Motor_Ktech_Command_STATUS_1 = 0x9A,
    Motor_Ktech_Command_CLEAR_ERROR = 0x9B,
    Motor_Ktech_Command_STATUS_2 = 0x9C,
    Motor_Ktech_Command_OPEN_LOOP = 0xA0,
    Motor_Ktech_Command_OMEGA = 0xA2,
    Motor_Ktech_Command_ANGLE = 0xA4,
};

constexpr uint16_t CAN_Tx_Base_ID = 0x140;
constexpr uint16_t CAN_Rx_Base_ID = 0x180;
constexpr uint32_t Online_Timeout_Ms = 100;
constexpr int16_t Open_Loop_Max = 850;

template <unsigned Length>
uint32_t Read_Unsigned_LE(const uint8_t *data)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < Length; ++i)
    {
        value |= static_cast<uint32_t>(data[i]) << (8 * i);
    }
    return value;
}

template <unsigned Length>
int64_t Read_Signed_LE(const uint8_t *data)
{
    // 从最高字节带符号展开，兼容 0x92 的七字节角度。
    int64_t value = data[Length - 1];
    if (value >= 0x80)
    {
        value -= 0x100;
    }
    for (unsigned i = Length - 1; i > 0; --i)
    {
        value = value * 256 + data[i - 1];
    }
    return value;
}

bool Is_Finite(float value)
{
    // Release 的 -Ofast 会省略浮点有限值检查，直接检查 IEEE 754 指数位。
    static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == sizeof(uint32_t));
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

bool Encode_Angle_Or_Omega(float value, int32_t &encoded)
{
    if (!Is_Finite(value))
    {
        return false;
    }
    const double scaled = std::round(static_cast<double>(value) * 100.0 / BASIC_MATH_DEG_TO_RAD);
    if (scaled < std::numeric_limits<int32_t>::min() || scaled > std::numeric_limits<int32_t>::max())
    {
        return false;
    }
    encoded = static_cast<int32_t>(scaled);
    return true;
}
}

/* Function prototypes -------------------------------------------------------*/

bool Class_Motor_Ktech_MS9015::Init(FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    if (hcan == nullptr || id < 1 || id > 32)
    {
        return false;
    }

    CAN_Handler = hcan;
    CAN_Tx_ID = CAN_Tx_Base_ID + id;
    CAN_Rx_ID = CAN_Rx_Base_ID + id;
    Rx_Data = {};
    Last_Rx_Tick = 0;
    Has_Valid_Frame = false;
    return true;
}

Struct_Motor_Ktech_Rx_Data Class_Motor_Ktech_MS9015::Get_Feedback() const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const auto feedback = Rx_Data;
    __set_PRIMASK(primask);
    return feedback;
}

bool Class_Motor_Ktech_MS9015::Is_Online() const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool online = Has_Valid_Frame && (HAL_GetTick() - Last_Rx_Tick < Online_Timeout_Ms);
    __set_PRIMASK(primask);
    return online;
}

void Class_Motor_Ktech_MS9015::CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &header, const uint8_t *data)
{
    // V2.35 使用命令 ID 回复，V2.36 使用独立的回复 ID。
    const bool legacy_reply = header.Identifier == CAN_Tx_ID;
    if (CAN_Handler == nullptr || data == nullptr || (!legacy_reply && header.Identifier != CAN_Rx_ID) ||
        header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    const uint32_t now = HAL_GetTick();
    switch (data[0])
    {
    case Motor_Ktech_Command_STATUS_1:
    case Motor_Ktech_Command_CLEAR_ERROR:
        Rx_Data.Temperature = Read_Signed_LE<1>(data + 1);
        if (legacy_reply)
        {
            Rx_Data.Voltage = Read_Unsigned_LE<2>(data + 3) * 0.1f;
            Rx_Data.Bus_Current = 0.0f;
        }
        else
        {
            Rx_Data.Voltage = Read_Signed_LE<2>(data + 2) * 0.01f;
            Rx_Data.Bus_Current = Read_Signed_LE<2>(data + 4) * 0.01f;
            Rx_Data.Motor_State = data[6];
            Rx_Data.Has_Motor_State = true;
        }
        Rx_Data.Error_Flags = data[7];
        Rx_Data.Status_1_Tick = now;
        Rx_Data.Has_Status_1 = true;
        break;

    case Motor_Ktech_Command_STATUS_2:
    case Motor_Ktech_Command_OPEN_LOOP:
    case Motor_Ktech_Command_OMEGA:
    case Motor_Ktech_Command_ANGLE:
        Rx_Data.Temperature = Read_Signed_LE<1>(data + 1);
        Rx_Data.Power_Raw = Read_Signed_LE<2>(data + 2);
        Rx_Data.Omega = Read_Signed_LE<2>(data + 4) * BASIC_MATH_DEG_TO_RAD;
        Rx_Data.Encoder_Raw = Read_Unsigned_LE<2>(data + 6);
        Rx_Data.Has_Status_2 = true;
        break;

    case Motor_Ktech_Command_READ_MULTI_TURN_ANGLE:
        Rx_Data.Multi_Turn_Angle = Read_Signed_LE<7>(data + 1) * (0.01f * BASIC_MATH_DEG_TO_RAD);
        Rx_Data.Multi_Turn_Angle_Tick = now;
        Rx_Data.Has_Multi_Turn_Angle = true;
        break;

    case Motor_Ktech_Command_READ_SINGLE_TURN_ANGLE:
        Rx_Data.Single_Turn_Angle = Read_Unsigned_LE<4>(data + 4) * (0.01f * BASIC_MATH_DEG_TO_RAD);
        Rx_Data.Has_Single_Turn_Angle = true;
        break;

    case Motor_Ktech_Command_ENTER:
    case Motor_Ktech_Command_EXIT:
        Rx_Data.Motor_State = data[0] == Motor_Ktech_Command_ENTER ? 0x00 : 0x10;
        Rx_Data.Has_Motor_State = true;
        break;

    case Motor_Ktech_Command_STOP:
        break;

    default:
        return;
    }

    Rx_Data.Last_CAN_Rx_ID = header.Identifier;
    Last_Rx_Tick = now;
    Has_Valid_Frame = true;
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Enter() const
{
    return Send_Command(Motor_Ktech_Command_ENTER);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Exit() const
{
    return Send_Command(Motor_Ktech_Command_EXIT);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Stop() const
{
    return Send_Command(Motor_Ktech_Command_STOP);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Clear_Error() const
{
    return Send_Command(Motor_Ktech_Command_CLEAR_ERROR);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Status_1() const
{
    return Send_Command(Motor_Ktech_Command_STATUS_1);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Status_2() const
{
    return Send_Command(Motor_Ktech_Command_STATUS_2);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Read_Multi_Turn_Angle() const
{
    return Send_Command(Motor_Ktech_Command_READ_MULTI_TURN_ANGLE);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Read_Single_Turn_Angle() const
{
    return Send_Command(Motor_Ktech_Command_READ_SINGLE_TURN_ANGLE);
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Open_Loop(int16_t power) const
{
    if (power < -Open_Loop_Max || power > Open_Loop_Max)
    {
        return HAL_ERROR;
    }
    return Send_Command(Motor_Ktech_Command_OPEN_LOOP, 0, static_cast<uint16_t>(power));
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Omega(float omega) const
{
    int32_t speed;
    if (!Encode_Angle_Or_Omega(omega, speed))
    {
        return HAL_ERROR;
    }
    // iqControl 字段适用于带转矩电流环的系列，MS 速度环此处填 0。
    return Send_Command(Motor_Ktech_Command_OMEGA, 0, static_cast<uint32_t>(speed));
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::CAN_Send_Angle(float angle, float max_omega) const
{
    if (!Is_Finite(max_omega))
    {
        return HAL_ERROR;
    }
    int32_t position;
    const double speed_limit = std::floor(static_cast<double>(max_omega) / BASIC_MATH_DEG_TO_RAD);
    if (speed_limit < 1 || speed_limit > std::numeric_limits<uint16_t>::max() ||
        !Encode_Angle_Or_Omega(angle, position))
    {
        return HAL_ERROR;
    }
    return Send_Command(Motor_Ktech_Command_ANGLE, static_cast<uint16_t>(speed_limit),
                        static_cast<uint32_t>(position));
}

HAL_StatusTypeDef Class_Motor_Ktech_MS9015::Send_Command(uint8_t command, uint16_t data_2, uint32_t data_4) const
{
    if (CAN_Handler == nullptr)
    {
        return HAL_ERROR;
    }

    uint8_t data[8] = {
        command, 0,
        static_cast<uint8_t>(data_2), static_cast<uint8_t>(data_2 >> 8),
        static_cast<uint8_t>(data_4), static_cast<uint8_t>(data_4 >> 8),
        static_cast<uint8_t>(data_4 >> 16), static_cast<uint8_t>(data_4 >> 24),
    };
    return static_cast<HAL_StatusTypeDef>(CAN_Transmit_Data(CAN_Handler, CAN_Tx_ID, data, sizeof(data)));
}
