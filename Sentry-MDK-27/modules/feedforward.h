#ifndef __FEEDFORWARD_H
#define __FEEDFORWARD_H

#include "main.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"


/**************************宏*************************/
#define FEEDFORWARD_CNT   4 //前馈示例数量

/************************结构体***********************/
typedef enum
{
  feedforward_mode_gravity,
  
}feedforward_mode_e;

typedef struct
{
  float horizon_torque;//水平力矩
}feedforward_gravity_s;


typedef struct
{
  feedforward_mode_e mode;
  feedforward_gravity_s gravity_config;
}feedforward_config_s;



/*************************外部调用*************************/
uint8_t feedforward_init(feedforward_config_s *config);

float feedforward_gravity_calc(uint8_t id, float angle);


#endif
