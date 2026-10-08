#include "hal_flash.h"

/*
Flash存放结构:
FLASH_TEST_ADDR: angle_kp angle_ki angle_kd
FLASH_TEST_ADDR + 3 * sizeof(uint32_t ): speed_l_kp speed_l_ki speed_l_kd
FLASH_TEST_ADDR + 6 * sizeof(uint32_t ): speed_r_kp speed_r_ki speed_r_kd
FLASH_TEST_ADDR + 9 * sizeof(uint32_t ): speed_b_kp speed_b_ki speed_b_kd
FLASH_TEST_ADDR + 12 * sizeof(uint32_t ): max_speed
*/

/**
 * @brief 初始化 HAL Flash 模块
 *
 * 调用底层 Flash 初始化函数，配置 Flash 控制器的基本工作状态。
 *
 * @param 无
 * @return 无
 */
void hal_flash_init(void)
{
    Cy_FlashInit(false);
}

/**
 * @brief 将 PID 参数和运动状态数据写入 Flash
 *
 * 该函数将角度 PID、速度 PID（左、右、后）以及最大速度参数写入到 Flash 存储器中。
 * 写入过程包括扇区擦除、擦除验证和数据写入三个步骤。
 *
 * @param 无
 * @return int8 写入结果：1-成功；0-擦除失败
 */
uint8 hal_write_data_to_flash(void)
{
    // 1. 擦除扇区
    Cy_FlashSectorErase(FLASH_TEST_ADDR, CY_FLASH_DRIVER_BLOCKING);
    while (!Cy_Is_SROM_API_Completed())
        ;

    // 2. 检查是否擦除成功
    if (!Cy_WorkFlashBlankCheck(FLASH_TEST_ADDR, CY_FLASH_DRIVER_BLOCKING))
    {
        return 0; // 擦除失败
    }

    // 存放进入flash的数据
    uint32 write_data[14] = {
        (uint32)(angle_pid_value.kp * 100 + PID_OFFSET),
        (uint32)(angle_pid_value.ki * 100 + PID_OFFSET),
        (uint32)(angle_pid_value.kd * 100 + PID_OFFSET),
        (uint32)(speed_pid_l_value.kp * 100 + PID_OFFSET),
        (uint32)(speed_pid_l_value.ki * 100 + PID_OFFSET),
        (uint32)(speed_pid_l_value.kd * 100 + PID_OFFSET),
        (uint32)(speed_pid_r_value.kp * 100 + PID_OFFSET),
        (uint32)(speed_pid_r_value.ki * 100 + PID_OFFSET),
        (uint32)(speed_pid_r_value.kd * 100 + PID_OFFSET),
        (uint32)(speed_pid_b_value.kp * 100 + PID_OFFSET),
        (uint32)(speed_pid_b_value.ki * 100 + PID_OFFSET),
        (uint32)(speed_pid_b_value.kd * 100 + PID_OFFSET),
        (uint32)motion_state.max_speed,
        FLASH_MAGIC_KEY
    };
    for (uint8 i = 0; i < 14; i++)
    {
        Cy_FlashWriteWork(FLASH_TEST_ADDR + (i * 4), &write_data[i], CY_FLASH_DRIVER_BLOCKING);
        while (!Cy_Is_SROM_API_Completed())
            ;
    }
    return 1;
}

/**
 * @brief 从 Flash 中读取 PID 参数和运动状态数据
 *
 * 该函数从指定的 Flash 地址读取存储的 PID 控制参数和最大速度值，
 * 并将读取的数据赋值给对应的全局变量。读取的数据包括：
 * - 角度环 PID 参数 (kp, ki, kd)
 * - 左轮速度环 PID 参数 (kp, ki, kd)
 * - 右轮速度环 PID 参数 (kp, ki, kd)
 * - 后轮速度环 PID 参数 (kp, ki, kd)
 * - 最大速度限制值
 *
 * @note 所有 PID 参数在 Flash 中以整数形式存储 (实际值 * 100),
 *       读取时需要除以 100.00 转换为浮点型
 * @note 读取前需要先使能 Work Flash 映射并清理缓存
 */
void hal_read_data_from_flash(void)
{
    uint32_t* flash_ptr = (uint32_t*)FLASH_TEST_ADDR;

    // 使能 Work Flash 映射
    Cy_Flashc_SetWorkMap(CY_FLASH_MAPPING_A);
    __DSB(); // 确保映射完成
    __ISB(); // 指令同步
    // 清理缓存,读取数据
    SCB_InvalidateDCache_by_Addr(flash_ptr, 14 * sizeof(uint32_t));
    // for (int i = 0; i < 14; i++)
    //     printf("%.2f ", ((flash_ptr[i]) * 1.00 / 100) - 5);
    angle_pid_value.kp = (float)(((flash_ptr[0]) * 1.00 / 100) - 5);
    angle_pid_value.ki = (float)((flash_ptr[1] * 1.00 / 100) - 5);
    angle_pid_value.kd = (float)((flash_ptr[2] * 1.00 / 100) - 5);
    speed_pid_l_value.kp = (float)((flash_ptr[3] * 1.00 / 100) - 5);
    speed_pid_l_value.ki = (float)((flash_ptr[4] * 1.00 / 100) - 5);
    speed_pid_l_value.kd = (float)((flash_ptr[5] * 1.00 / 100) - 5);
    speed_pid_r_value.kp = (float)((flash_ptr[6] * 1.00 / 100) - 5);
    speed_pid_r_value.ki = (float)((flash_ptr[7] * 1.00 / 100) - 5);
    speed_pid_r_value.kd = (float)((flash_ptr[8] * 1.00 / 100) - 5);
    speed_pid_b_value.kp = (float)((flash_ptr[9] * 1.00 / 100) - 5);
    speed_pid_b_value.ki = (float)((flash_ptr[10] * 1.00 / 100) - 5);
    speed_pid_b_value.kd = (float)((flash_ptr[11] * 1.00 / 100) - 5);
    motion_state.max_speed = (float)flash_ptr[12];
};

void hal_read_flag_from_flash(void)
{
    uint32_t* flash_ptr = (uint32_t*)FLASH_TEST_ADDR;

    // 使能 Work Flash 映射
    Cy_Flashc_SetWorkMap(CY_FLASH_MAPPING_A);
    __DSB(); // 确保映射完成
    __ISB(); // 指令同步
    // 清理缓存,读取数据
    SCB_InvalidateDCache_by_Addr(flash_ptr, 14 * sizeof(uint32_t));

    if (flash_ptr[13] == FLASH_MAGIC_KEY)
    {
        g_sys_status.flash_read_flag = 1;
    }
    else
    {
        g_sys_status.flash_read_flag = 0;
    }
}
