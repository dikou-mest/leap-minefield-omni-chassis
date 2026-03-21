/* 编码器封装实现，调用 zf_driver_encoder */
#include "hal_encoder.h"

// L -- CH20  R -- CH58  B -- 27
void hal_encoder_init(void)
{
    encoder_quad_init(ENCODER_L_INDEX, TC_CH20_ENCODER_CH1_P08_1, TC_CH20_ENCODER_CH2_P08_2);
    encoder_quad_init(ENCODER_R_INDEX, TC_CH58_ENCODER_CH1_P17_3, TC_CH58_ENCODER_CH2_P17_4);
    encoder_quad_init(ENCODER_B_INDEX, TC_CH27_ENCODER_CH1_P19_2, TC_CH27_ENCODER_CH2_P19_3);
}

/**
 * @brief 获取左编码器的计数值,并自动清除计数器
 *
 *
 * @return int16 返回左编码器的当前计数值，类型为有符号16位整数
 */
int16 hal_encoder_get_count_left(void)
{
    int16 L_count = encoder_get_count(ENCODER_L_INDEX);
    encoder_clear_count(ENCODER_L_INDEX);
    return L_count;
}

/**
 * @brief 获取右编码器的计数值,并自动清除计数器
 *
 *
 * @return int16 返回右编码器的当前计数值，类型为有符号16位整数
 */
int16 hal_encoder_get_count_right(void)
{
    int16 R_count = encoder_get_count(ENCODER_R_INDEX);
    encoder_clear_count(ENCODER_R_INDEX);
    return R_count;
}

/**
 * @brief 获取后编码器的计数值,并自动清除计数器
 *
 *
 * @return int16 返回后编码器的当前计数值，类型为有符号16位整数
 */
int16 hal_encoder_get_count_back(void)
{
    int16 B_count = encoder_get_count(ENCODER_B_INDEX);
    encoder_clear_count(ENCODER_B_INDEX);
    return B_count;
}

// 清除所有编码器计数值
void hal_encoder_clear_all(void)
{
    encoder_clear_count(ENCODER_L_INDEX);
    encoder_clear_count(ENCODER_R_INDEX);
    encoder_clear_count(ENCODER_B_INDEX);
}
