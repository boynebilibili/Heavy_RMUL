/**
 * @file tsk_config_and_callback.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 临时任务调度测试用函数, 后续用来存放个人定义的回调函数以及若干任务
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-01-17 1.1 调试到机器人层
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_config_and_callback.h"

#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "2_Device/Plotter/Vofa/dvc_vofa.h"
#include "2_Device/BSP/W25Q64JV/bsp_w25q64jv.h"
#include "2_Device/BSP/WS2812/bsp_ws2812.h"
#include "2_Device/BSP/Buzzer/bsp_buzzer.h"
#include "2_Device/BSP/Power/bsp_power.h"
#include "2_Device/BSP/Key/bsp_key.h"
#include "1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h"
#include "1_Middleware/Algorithm/Matrix/alg_matrix.h"
#include "1_Middleware/Driver/WDG/drv_wdg.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"

#include "3_Heavy/ChassisMotor.h"
#include "3_Heavy/ChassisControl.h"
#include "3_Heavy/ChassisFSM.h"
#include "2_Device/Remote/dr16.h"
#include "3_Heavy/Debug.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "3_Heavy/ChassisClimbingMotorControl.h"
#include "3_Heavy/GimbalYaw.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
bool init_finished = false;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/
void CAN1_Callback(FDCAN_RxHeaderTypeDef &Header,
                   uint8_t *Buffer)
{
    if (Header.IdType == FDCAN_STANDARD_ID &&
        Header.RxFrameType == FDCAN_DATA_FRAME &&
        Header.DataLength == FDCAN_DLC_BYTES_8 &&
        Header.Identifier >= 0x201 &&
        Header.Identifier <= 0x204)
    {
        Chassis_Motor::Motor[Header.Identifier - 0x201]
            .CAN_RxCpltCallback();
    }
}
void CAN2_Callback(FDCAN_RxHeaderTypeDef &Header,
                   uint8_t *Buffer)
{
    if (Header.IdType == FDCAN_STANDARD_ID &&
        Header.RxFrameType == FDCAN_DATA_FRAME &&
        Header.DataLength == FDCAN_DLC_BYTES_8)
    {
        switch (Header.Identifier)
        {
            case Climb::Motor_0_Feedback_ID:
                if ((Buffer[0] & 0x0F) == Climb::Motor_0_ID)
                    Climb::Motor[0].CAN_RxCpltCallback();
                break;

            case Climb::Motor_1_Feedback_ID:
                if ((Buffer[0] & 0x0F) == Climb::Motor_1_ID)
                    Climb::Motor[1].CAN_RxCpltCallback();
                break;

            default:
                GimbalYaw::Motor.CAN_RxCpltCallback(Header, Buffer);
                break;
        }
    }
}
void SPI2_Callback(uint8_t *Tx_Buffer,
                   uint8_t *Rx_Buffer,
                   uint16_t Tx_Length,
                   uint16_t Rx_Length)
{
    if (
        (SPI2_Manage_Object.Activate_GPIOx ==
         BMI088_ACCEL__SPI_CS_GPIO_Port &&
         SPI2_Manage_Object.Activate_GPIO_Pin ==
         BMI088_ACCEL__SPI_CS_Pin)
        ||
        (SPI2_Manage_Object.Activate_GPIOx ==
         BMI088_GYRO__SPI_CS_GPIO_Port &&
         SPI2_Manage_Object.Activate_GPIO_Pin ==
         BMI088_GYRO__SPI_CS_Pin)
    )
    {
        BSP_BMI088.SPI_RxCpltCallback();
    }
}
/**
 * @brief 每3600s调用一次
 *
 */
void Task3600s_Callback()
{
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
}

/**
 * @brief 每1s调用一次
 *
 */
void Task1s_Callback()
{

}

/**
 * @brief 每1ms调用一次
 *
 */
void Task1ms_Callback()
{
    static uint16_t count = 0;
    static auto previous_mode = Chassis_FSM::DISABLE;
    count++;

    DR16::Alive_Check();
    DR16::Remote_Data remote = {};
    const bool remote_online = DR16::Get_Data(remote);
    const auto mode = Chassis_FSM::Update(remote, remote_online);

    // 后腿使能后，普通行驶和小陀螺都持续保持零位。
    if (mode == Chassis_FSM::NORMAL || mode == Chassis_FSM::SPIN)
        Chassis_Control::Run_Climb(false);

    switch (mode)
    {
        case Chassis_FSM::NORMAL:
            Chassis_Control::Run_Normal(remote);
            break;
        case Chassis_FSM::SPIN:
            Chassis_Control::Run_Spin(remote);
            break;
        case Chassis_FSM::CLIMB:
            Chassis_Control::Run_Normal(remote);
            // 仅入挡时使能，故障退出后不在同一挡位自动重试。
            if (previous_mode != mode)
                Climb::Enable();
            Chassis_Control::Run_Climb(true);
            break;
        default:
            Climb::Disable();
            Chassis_Control::Disable();
            break;
    }
    previous_mode = mode;
    Chassis_Motor::Send();
    Climb::Update();
    GimbalYaw::Update(mode, remote.ch[0]);

    // 100 ms 在线检测窗口内查询两次，闭环运行时已有控制帧回传。
    if (!Climb::Is_Ready() && count % 50 == 0)
    {
        uint8_t data1[8] = {
            Climb::Motor_0_ID, 0x00, 0xCC, 0, 0, 0, 0, 0
        };

        uint8_t data2[8] = {
            Climb::Motor_1_ID, 0x00, 0xCC, 0, 0, 0, 0, 0
        };

        CAN_Transmit_Data(&hfdcan2, 0x7FF, data1, 8);
        CAN_Transmit_Data(&hfdcan2, 0x7FF, data2, 8);
    }

    // 每10ms发送VOFA数据
    if (count % 10 == 0)
    {
        Debug::Send();
    }

    if (count >= 100)
    {
        count = 0;
        // 每 100 ms 更新电机在线状态，供后轮交叉耦合判断反馈是否可用。
        Chassis_Motor::Alive_Check();
    }

    // 看门狗
    TIM_1ms_IWDG_PeriodElapsedCallback();
}

// volatile bool DM_Test_Enable = true;
// volatile float DM_Test_Angle = 70.0f;
//
// void Task1ms_Callback()
// {
//     static uint16_t count = 0;
//     static bool last_enable = false;
//
//     // 引用已有电机对象，不会创建新对象
//     auto &motor = Climb::Motor[0];
//
//     // 每100ms检测电机在线状态
//     if (++count >= 100)
//     {
//         count = 0;
//         motor.TIM_100ms_Alive_PeriodElapsedCallback();
//     }
//
//     // 使能上升沿
//     if (DM_Test_Enable && !last_enable)
//     {
//         DM_Test_Angle = motor.Get_Now_Angle();
//
//         motor.Set_Control_Angle(motor.Get_Now_Angle());
//         motor.Set_Control_Omega(0.2f);
//         motor.CAN_Send_Enter();
//     }
//
//     // 失能下降沿
//     if (!DM_Test_Enable && last_enable)
//     {
//         motor.CAN_Send_Exit();
//     }
//
//     // 位置速度控制
//     if (DM_Test_Enable &&
//         motor.Get_Status() == Motor_DM_Status_ENABLE &&
//         motor.Get_Control_Status() == Motor_DM_Control_Status_ENABLE)
//     {
//         motor.Set_Control_Angle(
//             static_cast<float>(DM_Test_Angle)
//         );
//
//         motor.Set_Control_Omega(0.2f);
//         motor.TIM_Send_PeriodElapsedCallback();
//     }
//
//     last_enable = DM_Test_Enable;
//
//     // 禁止底盘电机输出
//     memset(CAN1_0x200_Tx_Data, 0, 8);
//     Chassis_Motor::Send();
//
//     // 看门狗
//     TIM_1ms_IWDG_PeriodElapsedCallback();
// }
// void Task1ms_Callback()
// {
//     static uint16_t count = 0;
//
//     count++;
//     static uint16_t count_imu = 0;
//
//     if (++count_imu >= 128)
//     {
//         count_imu = 0;
//
//         BSP_BMI088.TIM_128ms_Calculate_PeriodElapsedCallback();
//     }
//     // 每1ms检测遥控器状态
//     DR16::Alive_Check();
//
//     // 每10ms发送VOFA调试数据
//     if (count % 10 == 0)
//     {
//         Debug::Send();
//     }
//
//     // 每100ms检测电机在线状态
//     if (count >= 100)
//     {
//         count = 0;
//
//         Chassis_Motor::Alive_Check();
//     }
//
//     // 调试遥控器期间禁止电机输出
//     memset(CAN1_0x200_Tx_Data, 0, 8);
//
//     Chassis_Motor::Send();
//
//     // 看门狗
//     TIM_1ms_IWDG_PeriodElapsedCallback();
// }
/**
 * @brief 每125us调用一次
 *
 */
void Task125us_Callback()
{
    BSP_BMI088.TIM_125us_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 每10us调用一次
 *
 */
void Task10us_Callback()
{
    BSP_BMI088.TIM_10us_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    SYS_Timestamp.Init(&htim5);

    // 定时器中断初始化
    HAL_TIM_Base_Start_IT(&htim4);
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_TIM_Base_Start_IT(&htim7);
    HAL_TIM_Base_Start_IT(&htim8);

    Chassis_FSM::Reset();
    Chassis_Motor::Init();
    Chassis_Control::Disable();
    Climb::Init();
    GimbalYaw::Init();
    CAN_Init(&hfdcan1, CAN1_Callback);
    CAN_Init(&hfdcan2, CAN2_Callback);
    SPI_Init(&hspi2, SPI2_Callback);
    DR16::Init();
    BSP_BMI088.Init();
    Debug::Init();
    // 标记初始化完成
    init_finished = true;
}

/**
 * @brief 前台循环任务
 *
 */
void Task_Loop()
{

}

/**
 * @brief GPIO中断回调函数
 *
 * @param GPIO_Pin 中断引脚
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (!init_finished)
    {
        return;
    }

    if (GPIO_Pin == BMI088_ACCEL__INTERRUPT_Pin ||
        GPIO_Pin == BMI088_GYRO__INTERRUPT_Pin)
    {
        BSP_BMI088.EXTI_Flag_Callback(GPIO_Pin);
    }
}
/**
 * @brief 定时器中断回调函数
 *
 * @param htim
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!init_finished)
    {
        return;
    }

    // 选择回调函数
    if (htim->Instance == TIM4)
    {
        Task10us_Callback();
    }
    else if (htim->Instance == TIM5)
    {
        Task3600s_Callback();
    }
    else if (htim->Instance == TIM6)
    {
        Task1s_Callback();
    }
    else if (htim->Instance == TIM7)
    {
        Task1ms_Callback();
    }
    else if (htim->Instance == TIM8)
    {
        Task125us_Callback();
    }
}


/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
