#ifndef __MW_ATTITUDE_H__
#define __MW_ATTITUDE_H__

#include "common_typedef.h"

int8 IMU_Init(void);

// Ïû³ıÍÓÂİÒÇÁãÆ¯
float IMU_Check(void);

float attitude_update_quat_yaw_integrate_optimized(sensor_imu_t *imu, float *z_omega, float dt);

// ¿¨¶ûÂüÏà¹Øº¯Êı
void kalman_gyro_init(kalman_gyro_t *kalman, float q, float r);
float kalman_gyro_filter(kalman_gyro_t *kalman, float gyro_z, float dt);
float kalman_gyro_get_bias(kalman_gyro_t *kalman);


#endif
