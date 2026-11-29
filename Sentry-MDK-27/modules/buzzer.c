#include "buzzer.h"

/*******************************私有函数及其变量********************************/
typedef struct
{
  pwm_config_s pwm;
  uint16_t ARR;
  uint8_t workFlag;
  buzzer_task_s task;
}buzzer_instance_s;

buzzer_instance_s *buzzer = NULL;

/*******************************外部调用********************************/
//初始化
void buzzer_init(void)
{
  buzzer = (buzzer_instance_s *)malloc(sizeof(buzzer_instance_s));
  memset(buzzer,0,sizeof(buzzer_instance_s));
  
  buzzer->pwm.htim = &htim4;
  buzzer->pwm.Channel = TIM_CHANNEL_3;
  buzzer->pwm.id = 1;
  buzzer->pwm.pwm_moduleCallback = NULL;
  pwm_init(&buzzer->pwm);
  
  buzzer->ARR = 2500;
  buzzer_disable();
}

//使能蜂鸣器
void buzzer_enable(void)
{
  pwm_dutyCycle(buzzer->pwm.id, 0.8f);
}

//失能蜂鸣器
void buzzer_disable(void)
{
  pwm_dutyCycle(buzzer->pwm.id, 0.0f);
}

//修改音高
void buzzer_freq(uint16_t freq)
{
  pwm_setARR(buzzer->pwm.id, freq);
}

//任务设置
void buzzer_setWork(buzzer_task_s task)
{
  buzzer->task = task;
}


//任务运行
void buzzer_work(void)
{
  static buzzer_task_s nowTask;
  //记录单次已蜂鸣次数
  static uint8_t oneCNT;
  static uint8_t time;
  if(buzzer->workFlag == 0)
  {
    nowTask = buzzer->task;
    oneCNT = 0;
    buzzer->workFlag = 1;
    memset(&buzzer->task, 0,sizeof(buzzer_task_s));
  }
  if(buzzer->workFlag == 1)
  {
    //判断是否达到蜂鸣次数
    if(nowTask.CNT != 0)
    {
      //分频为0，单次持续蜂鸣
      if(nowTask.prs == 0)
      {
        buzzer_enable();
        time = nowTask.oneTime;
        oneCNT ++;
      }
      //间隔式蜂鸣
      else
      {
        time = nowTask.oneTime * nowTask.prs * 2;
        if(oneCNT < time)
        {
          //判断当前该蜂鸣还是不蜂鸣
          if(oneCNT % (nowTask.oneTime * 2) < nowTask.oneTime)
          {
            buzzer_enable();
          }
          else
          {
            buzzer_disable();
          }
          oneCNT ++;
        }
      }
      
      //判断单次蜂鸣是否结束
      if(oneCNT >= time)
      {
        //单次蜂鸣结束，减小CNT
        if(oneCNT <= time+10)
        {
          oneCNT ++;
        }
        else
        {
          nowTask.CNT --;
          oneCNT = 0;
        } 
      }
    }
    else
    {
      buzzer->workFlag = 0;
      buzzer_disable();
      memset(&nowTask, 0,sizeof(buzzer_task_s));
    }
  }
}

