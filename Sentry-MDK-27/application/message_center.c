#include "message_center.h"

/* 统一数据出口：按类型返回对应模块的反馈快照指针
 * 电机类 -> DJI_motor_rxData_s* / DM_motor_rxData_s*
 * MC_IMU -> IMU_data_s*，MC_remote -> remote_data_s*，MC_vision -> vision_rx_s*
 * 各分支用独立 static 缓冲，指针在下一次同类型调用前有效
 */
void* MC_getData(MC_dataType_e type)
{
  switch(type)
  {
    /* 底盘 M3508：CAN1，ID 1~4 */
    case MC_chassisMotor_1:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x01, &hcan1};
      DJI_motor_getData(motorID, &data);
      return &data;                             //左上
    }
    
    case MC_chassisMotor_2:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x02, &hcan1};
      DJI_motor_getData(motorID, &data);
      return &data;                             //左下
    }
    
    case MC_chassisMotor_3:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x03, &hcan1};
      DJI_motor_getData(motorID, &data);
      return &data;                             //右下
    }
    
    case MC_chassisMotor_4:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x04, &hcan1};
      DJI_motor_getData(motorID, &data);
      return &data;                             //右上
    }
    
    /* 云台 DM 电机：yaw 在 CAN1，pitch 在 CAN2 */
    case MC_gimbalMotor_yaw:
    {
      static DM_motor_rxData_s data;
      DM_motor_getData(0x01, &data);
      return &data;                             //yaw
    }
    
    case MC_gimbalMotor_smallPitch:
    {
      static DM_motor_rxData_s data;
      DM_motor_getData(0x03, &data);
      return &data;                             //small pitch
    }
    
    case MC_gimbalMotor_bigPitch:
    {
      static DM_motor_rxData_s data;
      DM_motor_getData(0x02, &data);
      return &data;                             //big pitch
    }
    
    /* 发射机构：摩擦轮 M3508×2 + 拨盘 M2006，均在 CAN2 */
    case MC_shootMotor_fric_l:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x03, &hcan2};
      DJI_motor_getData(motorID, &data);
      return &data;                             //左摩擦轮
    }
    
    case MC_shootMotor_fric_r:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M3508, 0x04, &hcan2};
      DJI_motor_getData(motorID, &data);
      return &data;                             //右摩擦轮
    }
    
    case MC_shootMotor_dial:
    {
      static DJI_motor_rxData_s data;
      DJI_motor_motorID_s motorID = {DJI_M2006, 0x02, &hcan2};
      DJI_motor_getData(motorID, &data);
      return &data;                             //拨盘
    }
    
    case MC_IMU:
    {
      static IMU_data_s data;
      data = IMU_getData();
      return &data;                             //姿态
    }
    
    case MC_remote:
    {
      static remote_data_s data;
      if(remote_getData(&data) != remote_ok)
        return NULL;
      return &data;                             //遥控
    }
    
    case MC_vision:
    {
      static vision_rx_s data;
      data = vision_getData();
      return &data;                             //视觉
    }
    
    default:
      return NULL;                              //未定义类型
  }
}
