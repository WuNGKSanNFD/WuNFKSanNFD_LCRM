#ifndef __MESSAGE_CENTER_H
#define __MESSAGE_CENTER_H

#include "DJI_motor.h"
#include "DM_motor.h"
#include "remote.h"
#include "IMU.h"
#include "vision.h"

/**********************结构体**********************/
typedef enum
{
  MC_chassisMotor_1,
  MC_chassisMotor_2,
  MC_chassisMotor_3,
  MC_chassisMotor_4,
  MC_gimbalMotor_yaw,
  MC_gimbalMotor_smallPitch,
  MC_gimbalMotor_bigPitch,
  MC_shootMotor_fric_l,
  MC_shootMotor_fric_r,
  MC_shootMotor_dial,
  MC_IMU,
  MC_remote,
  MC_vision,
}MC_dataType_e;


/*******************************外部调用******************************/

void* MC_getData(MC_dataType_e type);

#endif
