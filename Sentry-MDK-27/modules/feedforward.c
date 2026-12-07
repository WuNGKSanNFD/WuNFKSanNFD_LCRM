#include "feedforward.h"

/*******************************私有变量及其函数*********************************/
typedef struct
{
  feedforward_mode_e mode;
  feedforward_gravity_s gravity_config;
}feedforward_instance_s;

feedforward_instance_s *feedforward[FEEDFORWARD_CNT] = {NULL};
static uint8_t idx = 0;

/*******************************外部调用*********************************/
uint8_t feedforward_init(feedforward_config_s *config)
{
  feedforward[idx] = malloc(sizeof(feedforward_instance_s));
  memset(feedforward[idx], 0, sizeof(feedforward_instance_s));
  
  feedforward[idx]->mode = config->mode;
  feedforward[idx]->gravity_config = config->gravity_config;
  
  idx++;
  
  return idx-1;
}

//重力补偿(角度为弧度制)
float feedforward_gravity_calc(uint8_t id, float angle)
{
  //检查
  if(id >= idx)
    return 0;
  
  if(feedforward[id]->mode != feedforward_mode_gravity)
    return 0;
  
  float output = feedforward[id]->gravity_config.horizon_torque * cosf(angle);
  
  return output;
}




