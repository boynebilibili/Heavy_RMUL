/**
 * @file dvc_motor_ktech.h
 * @brief 瓴控 MS9015 V3 电机配置与操作
 */

#ifndef DVC_MOTOR_KTECH_H
#define DVC_MOTOR_KTECH_H

/* Includes ------------------------------------------------------------------*/

#include "1_Middleware/Driver/CAN/drv_can.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief MS9015 V3 电机反馈。Has_* 表示初始化后至少收到过一次对应应答
 */
struct Struct_Motor_Ktech_Rx_Data
{
    // 状态 1
    float Voltage;                  // V
    float Bus_Current;              // A，仅 V2.36 状态 1 提供
    uint8_t Motor_State;            // 0x00 开启，0x10 关闭
    uint8_t Error_Flags;

    // 状态 2
    float Omega;                    // rad/s
    int16_t Power_Raw;              // MS 系列输出功率原始值，-1000 ~ 1000
    uint16_t Encoder_Raw;           // CAN 回传的编码器字段

    int8_t Temperature;             // ℃，状态 1 和状态 2 均更新
    float Multi_Turn_Angle;          // rad，0x92 应答更新
    float Single_Turn_Angle;         // rad，0x94 应答更新

    uint32_t Status_1_Tick;
    uint32_t Multi_Turn_Angle_Tick;
    uint16_t Last_CAN_Rx_ID;

    bool Has_Status_1;
    bool Has_Motor_State;
    bool Has_Status_2;
    bool Has_Multi_Turn_Angle;
    bool Has_Single_Turn_Angle;
};

/**
 * @brief MS9015 V3 经典 CAN 单电机驱动
 *
 * CAN_Send_* 立即向发送队列写入一帧，返回 HAL 入队状态。
 * 周期控制或查询由上层调度，CAN 接收回调需由所绑定的总线转发。
 */
class Class_Motor_Ktech_MS9015
{
public:
    // 在开始调度和转发回调前调用，ID 为电机节点编号 1 ~ 32。
    bool Init(FDCAN_HandleTypeDef *hcan, uint8_t id);

    inline uint16_t Get_CAN_Rx_ID() const; // V2.36 应答 ID，V2.35 与发送 ID 相同
    Struct_Motor_Ktech_Rx_Data Get_Feedback() const;

    // 最近 100 ms 内收到有效应答即为在线。
    bool Is_Online() const;

    void CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &header, const uint8_t *data);

    HAL_StatusTypeDef CAN_Send_Enter() const;
    HAL_StatusTypeDef CAN_Send_Exit() const;
    HAL_StatusTypeDef CAN_Send_Stop() const;
    HAL_StatusTypeDef CAN_Send_Clear_Error() const;

    HAL_StatusTypeDef CAN_Send_Status_1() const;
    HAL_StatusTypeDef CAN_Send_Status_2() const;
    HAL_StatusTypeDef CAN_Send_Read_Multi_Turn_Angle() const;
    HAL_StatusTypeDef CAN_Send_Read_Single_Turn_Angle() const;

    // 开环控制量 -850 ~ 850。
    HAL_StatusTypeDef CAN_Send_Open_Loop(int16_t power) const;
    // 目标角速度，rad/s。
    HAL_StatusTypeDef CAN_Send_Omega(float omega) const;
    // 多圈目标角度，rad。限速用 rad/s，协议可表示的最小限速为 1°/s。
    HAL_StatusTypeDef CAN_Send_Angle(float angle, float max_omega) const;

protected:
    FDCAN_HandleTypeDef *CAN_Handler = nullptr;
    uint16_t CAN_Tx_ID = 0;
    uint16_t CAN_Rx_ID = 0;

    Struct_Motor_Ktech_Rx_Data Rx_Data{};
    uint32_t Last_Rx_Tick = 0;
    bool Has_Valid_Frame = false;

    HAL_StatusTypeDef Send_Command(uint8_t command, uint16_t data_2 = 0, uint32_t data_4 = 0) const;
};

/* Function prototypes -------------------------------------------------------*/

inline uint16_t Class_Motor_Ktech_MS9015::Get_CAN_Rx_ID() const
{
    return CAN_Rx_ID;
}

#endif
