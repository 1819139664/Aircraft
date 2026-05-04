#include "motor_task.h"

#include "feed_forward.h"
#include "dji_motor.h"
#include "rmd_motor.h"
#include "dm_motor.h"
#include "lk_motor.h"

void MotorControlTask(void)
{
	static uint8_t cnt = 0;  	//�趨��ͬ���������Ƶ��
	FeedForwardControl();
	DJIMotorControl();
	 if(cnt%5==0) //500hz
	 {
//		DMMotorControl();
     LKMotorControl();
	 }
	
	cnt++;
}

