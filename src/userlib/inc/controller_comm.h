#ifndef USERLIB_INC_CONTROLLER_COMM_H_
#define USERLIB_INC_CONTROLLER_COMM_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 设备数量定义
 * @note  定义了各类控制设备的数量，用于数组大小分配
 */
#define PUSHROD_NUM      0x02 // 设备推杆总数量(暂无使用)
#define SWITCHE_NUM      0x0A // 设备开关总数量
#define ENC_KNOB_NUM     0x04 // 设备编码旋钮总数量
#define POT_KNOB_NUM     0x01 // 设备电位器旋钮总数量
#define PUSH_RUDDER_NUM  0x02 // 推舵总数量(暂无使用)
#define ROCKER_NUM       0x02 // 摇杆总数量
 
/**
 * @brief 霍尔摇杆数据
 * @note  三轴数据，表示摇杆在X、Y、Z三个方向的位置
 *        数值范围：-10000~10000，0表示中位
*/
typedef struct
{
    float x_axis;  /* X轴位置 */
    float y_axis;  /* Y轴位置 */
    float z_axis;  /* Z轴位置/旋转 */
} Rocker;


/**
 * @brief 控制器数据结构体
 * @note  数据范围（-10000~10000）精确到小数点后一位
 *        包含了所有输入设备的状态数据和电池信息
 */
typedef struct {
    
    Rocker rocker[ROCKER_NUM]; // 霍尔摇杆
    /**
     * @brief 开关状态数据
     * @note  0-5：两档开关1、6：三档旋钮开关、7：三档拨键开关
     *        通常为离散值，表示不同开关位置
     */
    float on_off[SWITCHE_NUM]; // 开关状态

    /**
     * @brief 电池信息
     * @note  包含电池电量百分比和电压值
     */
    struct {
        uint8_t battery_soc;     /* 电池电量百分比，范围0-100 */
        float battery_volt;      /* 电池电压，单位V */
    }battery;
}ControllerData;

/**
 * @brief  获取控制器数据的只读指针
 * @return 指向控制器数据的常量指针
 * @note   用于读取当前控制器状态数据，不可修改
 */
const ControllerData *get_controller_data(void);

/**
 * @brief  获取控制器数据的可写指针
 * @return 指向控制器数据的可变指针
 * @note   用于更新控制器状态数据
 */
volatile ControllerData *set_controller_data(void);

/**
 * @brief  初始化控制器数据结构体
 * @note   将所有控制器数据设置为默认值（零值）
 *         包括摇杆、开关、旋钮等所有输入设备的中位状态
 */
void controller_data_init(void);

#ifdef __cplusplus
}
#endif

#endif /* USERLIB_INC_CONTROLLER_COMM_H_ */
