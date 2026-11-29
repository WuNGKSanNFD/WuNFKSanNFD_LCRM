/**
 * @file    robotTask.h
 * @brief   任务层：汇总各模块头文件，声明初始化入口（任务体在 robotTask.c）
 */

#ifndef __ROBOTTASK_H
#define __ROBOTTASK_H

#include "cmsis_os2.h"
#include "Serial.h"
#include "math.h"
#include "remote.h"
#include "deamon.h"
#include "BMI088.h"
#include "IMU.h"
#include "bsp_usb.h"
#include "vision.h"
#include "buzzer.h"

#include "chassis.h"
#include "gimbal.h"
#include "shoot.h"
#include "cmd.h"

/** @brief 各模块初始化，main() 中调度器启动前调用一次 */
void robot_init(void);

#endif
