#ifndef DEBUG_H
#define DEBUG_H

#include "common_typedef.h"
#include "hal_adc.h"
#include "hal_ble.h"
#include "hal_can.h"
#include "hal_display.h"
#include "hal_encoder.h"
#include "hal_gpio.h"
#include "hal_motor.h"
#include "hal_flash.h"
#include "mw_attitude.h"
#include "mw_interrupt.h"
#include "mw_kinematics.h"
#include "mw_motion.h"
#include "mw_pid.h"

typedef enum
{
    TEST_UART,
    TEST_LED,
    TEST_KEY,
    TEST_BUZZER,
    TEST_ADC,
    TEST_BLE,
    TEST_ENCODER,
    TEST_MOTOR,
    B_TEST_RATE_PID,
    R_TEST_RATE_PID,
    L_TEST_RATE_PID,
    TEST_IMU,
    TEST_KINEMATICS,
    TEST_ANGLE_PID,
    TEST_OVERALL_PID,
    TEST_KALMAN_GYRO,
    TEST_CAN,
    TEST_DISPLAY,
    TEST_FLASH
} test_type;

void cyt4bb7_test(test_type type);

#endif