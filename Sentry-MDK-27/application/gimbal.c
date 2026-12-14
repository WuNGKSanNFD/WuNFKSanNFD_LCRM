#include "gimbal.h"
#include "message_center.h"

/**********************************私有函数及其变量***********************************/
typedef struct
{
  uint8_t workStatus;
  DM_motor_config_s yaw_motor;
  DM_motor_config_s big_pitch_motor;
  DM_motor_config_s small_pitch_motor;
  
  //前馈
  uint8_t smallPitch_ff_id;
  feedforward_config_s smallPitch_ff;
  
  gimbal_data_s data;
}gimbal_instance_s;
gimbal_instance_s *gimbal = NULL;

float gimbal_smallPitch_feedforward(void)
{
//  
//  IMU_data_s IMU_data = IMU_getData();
//  float angle = IMU_data.filter_roll * GIMBAL_DEG_TO_RAD;
//  
  float output = feedforward_gravity_calc(gimbal->smallPitch_ff_id, -gimbal->data.smallPitch_angle);

//  static float last_angle = 0;
//  float output = -0.0f * (gimbal->data.smallPitch_angle - last_angle);
//  last_angle = gimbal->data.smallPitch_angle;
  return output;
}

/***********************************外部调用*************************************/
/**
 * @brief 初始化三轴 DM 电机（MIT 模式 + 位置环）并注册，结束后处于失能态
 * @note  三轴 ID/MST_ID 需按实际接线区分，当前均为 0x05/0x01
 */
void gimbal_init(void)
{
  gimbal = (gimbal_instance_s *)malloc(sizeof(gimbal_instance_s));
  memset(gimbal,0,sizeof(gimbal_instance_s));
  
  
  gimbal->yaw_motor = (DM_motor_config_s)
  {
    .motor_type   = DM_J4310,
    .ID           = 0x01,
    .MST_ID       = 0x11,
    .control_mode = DM_PID,
    .pidMode      = DM_motor_pidPosition, //闭环模式：位置环（目标/反馈均为 rad）
    .hcan         = &hcan1,
    .PMAX         = 3.1415926f,
    .VMAX         = 30.0f,
    .TMAX         = 10.0f,
    .feedback_alpha= 0.0f,
    
    //速度环：小陀螺用
    .pid_speed = {
      .kp     = 1.1f,
      .ki     = 0.005f,
      .kd     = 0.0f,
      .max_i  = 0.1f,      //积分限幅
      .maxout = 8.0f,     //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_normal,
      .feedforward_f = NULL,
    },
    
    //位置环：底盘反扭/跟随用
    .pid_position = {
      .kp     = 14.0f,
      .ki     = 0.00f,
      .kd     = 80.0f,
      .max_i  = 0.0f,      //积分限幅
      .maxout = 10.0f,    //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_normal,
      .feedforward_f = NULL,
    },
  };
  
  gimbal->big_pitch_motor = (DM_motor_config_s)
  {
    .motor_type   = DM_J4310,
    .ID           = 0x02,
    .MST_ID       = 0x12,
    .control_mode = DM_PVM,
    .pidMode      = DM_motor_pidPosition, //闭环模式：位置环（目标/反馈均为 rad）
    .hcan         = &hcan2,
    .PMAX         = 3.1415926f,
    .VMAX         = 30.0f,
    .TMAX         = 10.0f,
    .feedback_alpha= 0.8f,
    
    //速度环：小陀螺用
    .pid_speed = {
      .kp     = 1.1f,
      .ki     = 0.01f,
      .kd     = 0,
      .max_i  = 2.0f,      //积分限幅
      .maxout = 10.0f,     //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_normal,
      .feedforward_f = NULL,
    },
    
    //位置环：底盘反扭/跟随用
    .pid_position = {
      .kp     = 7.0f,
      .ki     = 0,
      .kd     = 0,
      .max_i  = 2.0f,      //积分限幅
      .maxout = 5.0f,    //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_i_separation,
      .feedforward_f = NULL,
    },
  };
  
  //小pitch前馈补偿
  gimbal->smallPitch_ff = (feedforward_config_s)
  {
    .mode = feedforward_mode_gravity,
    .gravity_config = 
    {
      .horizon_torque = -0.30057f,
    }
  };
  
  //小pitch电机PID参数
  gimbal->small_pitch_motor = (DM_motor_config_s)
  {
    .motor_type   = DM_J4310,
    .ID           = 0x03,
    .MST_ID       = 0x013,
    .control_mode = DM_PID,
    .pidMode      = DM_motor_pidPosition, //闭环模式：位置环（目标/反馈均为 rad）
    .hcan         = &hcan2,
    .PMAX         = 3.1415926f,
    .VMAX         = 30.0f,
    .TMAX         = 10.0f,
    .feedback_alpha= 0.5f,
    
    //速度环：小陀螺用
    .pid_speed = {
      .kp     = 1.1f,//1.1
      .ki     = 0.01f,//0.01
      .kd     = 0,
      .max_i  = 0.1f,      //积分限幅
      .maxout = 10.0f,     //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_normal,
      .feedforward_f = NULL,
    },
    
    //位置环：底盘反扭/跟随用
    .pid_position = {
      .kp     = 30.0f,
      .ki     = 0,
      .kd     = 0,
      .max_i  = 0.0f,      //积分限幅
      .maxout = 12.0f,    //输出限幅
      .dead   = 0,         //死区
      .pid_mode = pid_mode_normal,
      .feedforward_f = gimbal_smallPitch_feedforward,
    },
  };
  
  gimbal->smallPitch_ff_id = feedforward_init(&gimbal->smallPitch_ff);
  DM_motor_init(&gimbal->yaw_motor);
  DM_motor_init(&gimbal->big_pitch_motor);
  DM_motor_init(&gimbal->small_pitch_motor);
  
  gimbal_disable();
}

/** @brief 使能三轴电机（未检查 DM_motor_enable 返回值） */
void gimbal_enable(void)
{
  DM_motor_enable(gimbal->yaw_motor.ID);
  DM_motor_enable(gimbal->big_pitch_motor.ID);
  DM_motor_enable(gimbal->small_pitch_motor.ID);
  gimbal->workStatus = 1;
}

/** @brief 失能三轴电机 */
void gimbal_disable(void)
{
  DM_motor_disable(gimbal->yaw_motor.ID);
  DM_motor_disable(gimbal->big_pitch_motor.ID);
  DM_motor_disable(gimbal->small_pitch_motor.ID);
  
  gimbal->workStatus = 0;
}

/**
 * @brief 云台周期任务：读 cmd 与 IMU，维护使能状态并刷新三轴目标/反馈
 * @note  失能请求时先回零位、到位后才真正失能；IMU 角度为 deg，需换算成 rad
 */
gimbal_status_e gimbal_work(void)
{
  //获取云台信息
  cmd_gimbalCMD_s cmd = cmd_gimbalGetCMD();
  
  //获取电机信息
  DM_motor_rxData_s yaw_data = *(DM_motor_rxData_s*)MC_getData(MC_gimbalMotor_yaw); 
  DM_motor_rxData_s bigPitch_data = *(DM_motor_rxData_s*)MC_getData(MC_gimbalMotor_bigPitch); 
  DM_motor_rxData_s smallPitch_data = *(DM_motor_rxData_s*)MC_getData(MC_gimbalMotor_smallPitch); 
  
  //IMU数据
  IMU_data_s IMU_data = *(IMU_data_s*)MC_getData(MC_IMU);
  
  static uint8_t last_workStatus = 0;   //上一周期使能状态，用于使能沿检测
  if((cmd.workFlag & 0x01) == 0)
  {
    //清空数据
    memset(&gimbal->data, 0, sizeof(gimbal_data_s));
    
    //失能前先回零位（低趴），三轴都进入判定范围才真正失能
    if(gimbal->workStatus == 1)
    {
      //small pitch：用 IMU 姿态闭环，目标 0 rad
      DM_motor_setFeedbcak(gimbal->small_pitch_motor.ID, IMU_data.filter_roll * GIMBAL_DEG_TO_RAD, smallPitch_data.speed);
      DM_Motor_setPidConfig(gimbal->small_pitch_motor.ID, 0, 0);
      
      
      if(fabsf(yaw_data.position) >= GIMBAL_DISABLE_RANGE * GIMBAL_DEG_TO_RAD)
      {
        //yaw：反馈切回编码器（rad），目标 0
        DM_motor_setFeedbcak(gimbal->yaw_motor.ID, yaw_data.position, -IMU_data.gyro_z * GIMBAL_RPM_TO_RAD);
        DM_Motor_setPidConfig(gimbal->yaw_motor.ID, 0, 0);
      }
      //big pitch：目标 0 rad
      else if(fabsf(bigPitch_data.position) >= GIMBAL_DISABLE_RANGE * GIMBAL_DEG_TO_RAD)
      {
//          DM_Motor_setPidConfig(gimbal->big_pitch_motor.ID, 0, 0);
        //位置速度模式(目标位置，最大速度)
          DM_motor_setPVMconfig(gimbal->big_pitch_motor.ID, 0, 3);
      }
      else
      {
        gimbal_disable();
      }
    }
    return gimbal_error;
  }
  //使能云台
  else if((cmd.workFlag & 0x01) == 0x01 && last_workStatus == 0)
  {
    gimbal_enable();
  }
  
  //抬头低头
  if((cmd.workFlag & 0x02) == 0x02)
  {
    gimbal->data.bigPitch_angle = GIMBAL_ENABLE_BIGPITCH_ANGLE;
    
  }
  else
  {
    gimbal->data.bigPitch_angle = 3.0f * GIMBAL_DEG_TO_RAD;
  }
  
  //传参（cmd 为 deg，统一换算成 rad）
  gimbal->data.smallPitch_angle = -cmd.pitch * GIMBAL_DEG_TO_RAD;
  gimbal->data.yaw_angle = -cmd.small_yaw * GIMBAL_DEG_TO_RAD;
  
  //设置反馈：位置用 IMU 姿态角（deg→rad），速度仍用编码器 rad/s
 
  DM_motor_setFeedbcak(gimbal->yaw_motor.ID, -IMU_data.filter_yaw * GIMBAL_DEG_TO_RAD, -IMU_data.gyro_z * GIMBAL_RPM_TO_RAD);
  DM_motor_setFeedbcak(gimbal->small_pitch_motor.ID, IMU_data.filter_roll  * GIMBAL_DEG_TO_RAD, smallPitch_data.speed);
  
  //更新三轴目标（rad）
  DM_Motor_setPidConfig(gimbal->yaw_motor.ID, gimbal->data.yaw_angle, 0);
  DM_motor_setPVMconfig(gimbal->big_pitch_motor.ID, gimbal->data.bigPitch_angle, 3);
//  DM_Motor_setPidConfig(gimbal->big_pitch_motor.ID, gimbal->data.bigPitch_angle, 0);
  DM_Motor_setPidConfig(gimbal->small_pitch_motor.ID, gimbal->data.smallPitch_angle, 0);
  
  last_workStatus = gimbal->workStatus;   //记录状态，供下一周期使能沿判断
  return gimbal_ok;
}

/** @brief 读云台使能状态：1=使能，0=失能 */
uint8_t gimbal_getStatus(void)
{
  return gimbal->workStatus;
}
