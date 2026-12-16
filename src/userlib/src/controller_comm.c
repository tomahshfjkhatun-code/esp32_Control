/**
 * @file    controller_comm.c
 * @brief   控制器通信数据处理实现文件
 * @author  控制盒项目组
 * @version 1.0
 * @date    2025-10-05
 * 
 * @details 本文件实现了控制器通信数据的管理功能
 *          提供全局控制器数据的存取接口，用于数据共享
 */

#include "../inc/controller_comm.h"

#include <string.h>

/**
 * @brief 控制器数据全局实例
 * @note  存储所有控制器的状态数据，包括输入设备状态和电池信息
 *        此实例被所有需要访问控制器数据的模块共享
 */
ControllerData controller_data;

/**
 * @brief  获取控制器数据的只读指针
 * @return 指向控制器数据的常量指针
 * @note   用于读取当前控制器状态数据，保证数据不会被修改
 */
const ControllerData *get_controller_data(void)
{
    return &controller_data;
}

/**
 * @brief  获取控制器数据的可写指针
 * @return 指向控制器数据的可变指针
 * @note   用于更新控制器状态数据
 *         volatile 用于显式读写，不提供任务间同步。
 */
volatile ControllerData *set_controller_data(void)
{
    return &controller_data;
}

/**
 * @brief  初始化控制器数据结构体
 * @note   将所有控制器数据设置为默认值（零值）
 *         包括摇杆、开关、旋钮等所有输入设备的中位状态
 *         确保系统启动时所有设备状态已知且安全
 */
void controller_data_init(void)
{
    memset(&controller_data, 0, sizeof(ControllerData));

    /* 初始化摇杆数据为中位 */
    for (uint8_t i = 0; i < ROCKER_NUM; i++) {
        controller_data.rocker[i].x_axis = 0.0f;
        controller_data.rocker[i].y_axis = 0.0f;
        controller_data.rocker[i].z_axis = 0.0f;
    }

    /* 初始化开关状态为0（默认位置） */
    for (uint8_t i = 0; i < SWITCHE_NUM; i++) {
        controller_data.on_off[i] = 0.0f;
    }

    /* 初始化电池信息 */
    controller_data.battery.battery_soc = 0;    /* 电量0% */
    controller_data.battery.battery_volt = 0.0f; /* 电压0V */
}
