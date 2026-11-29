#ifndef __BSP_PWM_H
#define __BSP_PWM_H

#include "tim.h"
#include <stdlib.h>
#include <string.h>

/*******************宏***********************/
//pwm通道数量
#define PWM_CNT   4

/*******************结构体*******************/

/**
 * @brief pwm回调函数
 */
typedef void (*pwm_moduleCallback_f)(); 


/**
 * @brief pwm注册实例
 */
typedef struct
{
  uint8_t id;
  TIM_HandleTypeDef *htim;
  uint32_t Channel;
  pwm_moduleCallback_f pwm_moduleCallback;
}pwm_config_s;


/*********************外部调用函数*************************/

/**
 * @brief pwm初始化
 * @param instance    注册实例结构体
 */
void pwm_init(pwm_config_s *instance);

/**
 * @brief pwm修改占空比
 * @param id      pwm实例id号
 * @param percent 占空比（0~1，1 表示 100%）
 */
void pwm_dutyCycle(uint8_t id,float percent);

/**
 * @brief pwm修改重装值
 * @param id  pwm实例id号
 * @param arr 新的 ARR（PWM 周期），单位：定时器计数
 */
void pwm_setARR(uint8_t id,uint16_t arr);

#endif
