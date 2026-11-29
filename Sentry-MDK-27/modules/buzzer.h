/**
 * @file    buzzer.h
 * @brief   蜂鸣器：TIM4_CH3(PB8) PWM 输出 + 100ms 节拍的非阻塞鸣叫
 */

#ifndef __BUZZUER_H
#define __BUZZUER_H

#include "main.h"
#include "bsp_pwm.h"

/*******************************结构体********************************/
/** @brief 鸣叫任务参数（CNT 组 × 每组 time 个 100ms 拍） */
typedef struct
{
  uint8_t CNT; //蜂鸣组数（整段序列重复次数）
  uint8_t oneTime;//单次时长，单位 100ms
  uint8_t prs;//分频：组内响铃疏密，0=持续鸣叫
}buzzer_task_s;
/*******************************外部调用********************************/
/** @brief 初始化 TIM4_CH3 并注册 PWM 实例 */
void buzzer_init(void);

/** @brief 打开蜂鸣器（50% 占空比） */
void buzzer_enable(void);

/** @brief 关闭蜂鸣器 */
void buzzer_disable(void);

/**
 * @brief 设置音高
 * @param freq TIM4 的 ARR 重装值（f≈988235/(freq+1)），不是 Hz
 */
void buzzer_freq(uint16_t freq);

/**
 * @brief 下发一次鸣叫任务，由 buzzer_work 播放
 * @param task 鸣叫参数：CNT 组 × 每组 time 个 100ms 拍、prs 分频
 */
void buzzer_setWork(buzzer_task_s task);

/** @brief 周期任务（100ms）：推进鸣叫状态机 */
void buzzer_work(void);

#endif
