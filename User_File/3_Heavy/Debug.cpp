//
// Created by boyne on 2026/12/8.
//

#include "Debug.h"
#include "2_Device/Plotter/Vofa/dvc_vofa.h"
#include "2_Device/Remote/dr16.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "3_Heavy/ChassisClimbingMotorControl.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

namespace Debug
{
    Class_Vofa_USB Vofa;

    float Data[11] = {};

    void Init()
    {
        USB_Init(nullptr);

        Vofa.Init();

        Vofa.Set_Data(
            11,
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
            &Data[10]//dm电机角度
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
        Vofa.TIM_1ms_Write_PeriodElapsedCallback();
    }
}