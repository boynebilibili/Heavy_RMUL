//
// Created by boyne on 2026/12/8.
//

#include "Debug.h"
#include "2_Device/Plotter/Vofa/dvc_vofa.h"
#include "2_Device/Remote/dr16.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "3_Heavy/ChassisClimbingMotorControl.h"
#include "3_Heavy/GimbalYaw.h"
#include "3_Heavy/PowerControl.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

namespace Debug
{
    Class_Vofa_USB Vofa;

    constexpr int channel_count = 20;
    float Data[channel_count] = {};

    void Init()
    {
        USB_Init(nullptr);

        Vofa.Init();

        Vofa.Set_Data(
            channel_count,
            &Data[0],
            &Data[1],
            &Data[2],
            &Data[3],
            &Data[4],
            &Data[5],
            &Data[6],
            &Data[7],
            &Data[8],//imu
            &Data[9],//dm电机角度
            &Data[10],//dm电机角度
            &Data[11], // MS9015 V3 电机角度
            &Data[12], &Data[13], &Data[14], &Data[15], &Data[16],
            &Data[17], &Data[18], &Data[19]
        );
    }

    void Send()
    {
        // USB连接状态检查
        if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED ||
            hUsbDeviceHS.pClassData == nullptr)
        {
            return;
        }

        // 检查上一次发送是否完成
        auto *hcdc =
            static_cast<USBD_CDC_HandleTypeDef *>(
                hUsbDeviceHS.pClassData
            );

        if (hcdc->TxState != 0)
        {
            return;
        }

        DR16::Remote_Data remote = {};

        bool online = DR16::Get_Data(remote);

        // 摇杆
        Data[0] = static_cast<float>(remote.ch[0]);
        Data[1] = static_cast<float>(remote.ch[1]);
        Data[2] = static_cast<float>(remote.ch[2]);
        Data[3] = static_cast<float>(remote.ch[3]);

        // 拨杆
        Data[4] = static_cast<float>(remote.s[0]);
        Data[5] = static_cast<float>(remote.s[1]);

        // 在线状态和接收计数
        Data[6] = online ? 1.0f : 0.0f;
        Data[7] = static_cast<float>(DR16::Rx_Count);

        // ==================== BMI088 ====================

        // Yaw航向角，单位rad
        Data[8] = BSP_BMI088.Get_Euler_Angle()[0][0];

        // DM8009P 当前角度
        Data[9]  = Climb::Motor[0].Get_Now_Angle();
        Data[10] = Climb::Motor[1].Get_Now_Angle();

        // MS9015 V3 实测多圈角度，单位 rad
        Data[11] = GimbalYaw::Motor.Get_Feedback().Multi_Turn_Angle;
        const auto &yaw = GimbalYaw::diagnostics;
        Data[12] = static_cast<float>(yaw.mode);
        Data[13] = yaw.body_rate;
        Data[14] = yaw.command;
        Data[15] = yaw.heading_error;
        Data[16] = static_cast<float>(yaw.status);

        const auto power = Power_Control::Get_Diagnostics();
        Data[17] = power.requested_power_w;
        Data[18] = power.limited_power_w;
        Data[19] = power.power_ratio;
        Vofa.TIM_1ms_Write_PeriodElapsedCallback();
    }
}
