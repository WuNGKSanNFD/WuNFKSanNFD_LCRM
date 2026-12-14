#include "vision.h"

/*******************************私有变量及函数**********************************/
typedef struct
{
  uint8_t SOF;
  uint8_t workFlag;
  vision_rx_s rx_data;
  
  serial_config_s serial;
}vision_instance_s;
vision_instance_s *vision_instance = NULL;

#ifdef VISION_USING_USB
static void vision_usbCallback(uint8_t *data,uint32_t len)
{
  static protocol_frame_s protocol_rx;
  
  //长度校验: 帧头 9 字节 + data_len, data_len 不得超出协议上限
  if(data == NULL || len < 9)
    return;
  uint16_t frame_len = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
  if(frame_len > PROTOCOL_MAX_DATA_LEN || (uint32_t)frame_len + 9U > len)
    return;
  
  //解包并判断检验是否正确
  if(protocol_array_to_struct(data, &protocol_rx) == protocol_ok)
  {
    //判断帧头是否正确
    if(protocol_rx.header.SOF == vision_instance->SOF)
    {
      //喂狗
      deamon_WDOG(deamon_module_VISION);
      
      vision_instance->rx_data.cmd_id = protocol_rx.cmd_id;
      memcpy(&vision_instance->rx_data.forward, protocol_rx.data, 4);
      memcpy(&vision_instance->rx_data.turn, protocol_rx.data+4, 4);
      memcpy(&vision_instance->rx_data.rotate, protocol_rx.data+8, 4);
      memcpy(&vision_instance->rx_data.yaw, protocol_rx.data+12, 4);
      memcpy(&vision_instance->rx_data.pitch, protocol_rx.data+16, 4);
      
      vision_instance->workFlag = 1;
    }
    else
      return;
      
  }
  else
    return;
}
#else
uint8_t data[40];
static void vision_serialCallback(void)
{
  static protocol_frame_s protocol_rx;
  
  Serial_getRxdata(vision_instance->serial.huart, data);
  
  //长度校验: 帧头 9 字节 + data_len, data_len 不得超出协议上限
  if(vision_instance->serial.rx_DLC < 9)
    return;
  uint16_t frame_len = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
  if(frame_len > PROTOCOL_MAX_DATA_LEN || (uint32_t)frame_len + 9U > vision_instance->serial.rx_DLC)
    return;
  
  //解包并判断检验是否正确
  if(protocol_array_to_struct(data, &protocol_rx) == protocol_ok)
  {
    //判断帧头是否正确
    if(protocol_rx.header.SOF == vision_instance->SOF)
    {
      //喂狗
      deamon_WDOG(deamon_module_VISION);
      
      vision_instance->rx_data.cmd_id = protocol_rx.cmd_id;
      memcpy(&vision_instance->rx_data.forward, protocol_rx.data, 4);
      memcpy(&vision_instance->rx_data.turn, protocol_rx.data+4, 4);
      memcpy(&vision_instance->rx_data.rotate, protocol_rx.data+8, 4);
      memcpy(&vision_instance->rx_data.yaw, protocol_rx.data+12, 4);
      memcpy(&vision_instance->rx_data.pitch, protocol_rx.data+16, 4);
      
      vision_instance->workFlag = 1;
    }
    else
      return;
      
  }
  else
    return;
}
#endif


//离线处理
static void vision_deamonCallback(void *id)
{
  vision_instance->workFlag = 1;
}

/*******************************外部调用**********************************/
//初始化
void vision_init(void)
{
  vision_instance = (vision_instance_s*)malloc(sizeof(vision_instance_s));
  if(vision_instance == NULL)
    return;
  
  memset(vision_instance,0,sizeof(vision_instance_s));
  
  vision_instance->SOF = 0x11;
  vision_instance->workFlag = 1;
  
#ifdef VISION_USING_USB
  //初始化usb
  usb_init(vision_usbCallback);
#else
  //初始化串口
  vision_instance->serial.mode = serial_mode_T_R;
  vision_instance->serial.huart = &huart1;
  vision_instance->serial.rx_DLC = 30;
  vision_instance->serial.moduleCallback = vision_serialCallback;
  Serial_init(&vision_instance->serial);
  
  //注册只完成赋值, 必须显式启动一次接收
  Serial_receive(&huart1);
#endif
  
  //注册线程守护
  deamon_config_s deamon;
  deamon.id               = deamon_module_VISION;
  deamon.owner_id         = NULL;
  deamon.reload_count     = 100;
  deamon.deamon_callback  = vision_deamonCallback;
  deamon_init(&deamon);
}

//开启视觉通信
void vision_start(void)
{
  if(vision_instance == NULL)
    return;
  
  vision_instance->workFlag = 1;
#ifdef VISION_USING_USB
  usb_start();
#endif
}

//停止通信
void vision_stop(void)
{
  if(vision_instance == NULL)
    return;
  
  vision_instance->workFlag = 0;
#ifdef VISION_USING_USB
  usb_stop();
#endif
}

//发送数据

vision_status_e vision_sendData(vision_tx_s tx_struct)
{
  if(vision_instance == NULL || vision_instance->workFlag != 1)
    return vision_error;
  
  protocol_frame_s protocol_strcut;
  protocol_strcut.header.SOF = vision_instance->SOF;
  protocol_strcut.header.data_len = 12;
  protocol_strcut.header.seq = 0x00;
  protocol_strcut.cmd_id = tx_struct.cmd_id;
  
  memcpy(protocol_strcut.data,&tx_struct.yaw,4);
  memcpy(protocol_strcut.data+4,&tx_struct.pitch,4);
  memcpy(protocol_strcut.data+8,&tx_struct.free_data,4);
  
  static uint8_t tx_array[22];
  static uint16_t len;
  protocol_struct_to_array(&protocol_strcut, tx_array, &len);
  
#ifdef VISION_USING_USB  
  //usb通信
  if(usb_sendData(tx_array, len)==usb_ok)
    return vision_ok;
  else
    return vision_error;
#else
  Serial_sendData(vision_instance->serial.huart, tx_array, len);
  return vision_ok;
#endif
  
}

//数据接口
vision_rx_s vision_getData(void)
{
  vision_rx_s none;
  
  if(vision_instance == NULL)
  {
    memset(&none,0,sizeof(vision_rx_s));
    return none;
  }
  
  vision_instance->rx_data.state = vision_instance->workFlag;
  return vision_instance->rx_data;
}
