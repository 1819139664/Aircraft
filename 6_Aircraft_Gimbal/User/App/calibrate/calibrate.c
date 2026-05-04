#include "calibrate.h"
#include "message_center.h"
#include "robot_def.h"
//#include "bsp_flash.h"
#include "bsp_dwt.h"
#include "stdlib.h"
#include "buzzer.h"
#include "tim.h"
#include "bsp_flash.h"
#include <string.h>
#include "dji_motor.h"
#include "dm_motor.h"

#define CALI_DATA_SIZE sizeof(cali_data_t)  // 校准数据总字节数
#define CALI_DATA_WORD_CNT ((CALI_DATA_SIZE + 3) / 4)  // 向上取整为32位字数量
static Subscriber_t *gimbal_cali_sub;	// 云台反馈信息订阅者
Gimbal_Upload_Data_s gimbal_cali_data; 	// 从云台获取的反馈信息

static cali_data_t cali_data_save;	//云台校准数据
GimbalCalibrationStep calistep=GIMBAL_CALI_END_STEP; //校准步骤
cail_mods state = CAIL_OFF;
extern Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
extern Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息
extern  DMMotorInstance *pitch_motor;
extern DJIMotorInstance *yaw_motor;

extern Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息

static void GimbalCalibrateControl(void);
uint8_t set_cali=0;
BuzzzerInstance *buzzer_cali;
uint32_t temp_buf[sizeof(cali_data_t)/4];
uint32_t debug_temp_buf[sizeof(cali_data_t)/4];
					uint32_t write_buf[sizeof(cali_data_t) / 4];
										uint32_t debug_buf[sizeof(cali_data_t) / 4];
cali_data_t *CalibrateInit(void)
{
	gimbal_cali_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
//	memset(&cali_data_save,0,sizeof(cali_data_t));

	
	Buzzer_config_s buzzer_config = {
		.alarm_level = ALARM_LEVEL_MEDIUM,
		.loudness = 0.5,
		.octave = OCTAVE_5,
	};
	buzzer_cali=BuzzerRegister(&buzzer_config);	//蜂鸣器关闭
	AlarmSetStatus(buzzer_cali,ALARM_OFF);
	
	memset(&cali_data_save,0,sizeof(cali_data_save));	

flash_read(CALIBRATE_DATA_ADDR, temp_buf, sizeof(cali_data_t)/4);
memcpy(&cali_data_save, temp_buf, sizeof(cali_data_t));
	
	if(cali_data_save.cali_status != 1)//若无校准数据则先校准
	{
		cali_data_save.max_pitch = MAX_PITCH_ALTERNATE;
		cali_data_save.min_pitch = MIN_PITCH_ALTERNATE;
		cali_data_save.zero_pitch = ZERO_PITCH_ALTERNATE;
		cali_data_save.zero_yaw =	ZERO_YAW_ALTERNATE;
		return &cali_data_save;
	}
	else
		return &cali_data_save;//有数据则返回数据
}
//// 强制初始化CAN（无论之前状态如何）
//static void ForceCANInit(void) {
//    // 禁用CAN外设
//    if (hcan1.Instance->MSR & CAN_MSR_INAK) {
//        hcan1.Instance->MCR &= ~CAN_MCR_INRQ;
//        while (hcan1.Instance->MSR & CAN_MSR_INAK);  // 等待退出初始化模式
//    }
//    
//    // 重新配置CAN
//    MX_CAN1_Init();
//    HAL_CAN_Start(&hcan1);
//}


static void CailbrateOffControl(RC_ctrl_t *cail_rc_data)
{
	static uint32_t cali_cmd_time;
	static float calibrating_time;
//	 set_cali=0;
	if(cail_rc_data[TEMP].rc.rocker_l_ > RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_l1 < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r_ < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r1 < -RC_CALI_VALUE_HOLE)//下内八开启校准
	{
		if(!cali_cmd_time)
			DWT_GetDeltaT(&cali_cmd_time);
		calibrating_time += DWT_GetDeltaT(&cali_cmd_time);
	}
	else
	{
		cali_cmd_time = 0;
		calibrating_time = 0;
	}
	if(calibrating_time > 2)
	{
		state = CAIL_READY;		
		
	}
}

static void CalibrateReadyControl(RC_ctrl_t *cail_rc_data)
{
	static uint32_t cali_cmd_time;
	static float calibrating_time;
 		AlarmSetStatus(buzzer_cali,ALARM_ON);
	
	if(cail_rc_data[TEMP].rc.rocker_l_ < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_l1 > RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r_ > RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r1 > RC_CALI_VALUE_HOLE)//上外八校准云台
	{
		if(!cali_cmd_time)
			DWT_GetDeltaT(&cali_cmd_time);
		calibrating_time += DWT_GetDeltaT(&cali_cmd_time);
		if(calibrating_time > 2)//持续时间大于2s
		{	
			state = CAIL_GIMBAL;
		}
	}
	else if(cail_rc_data[TEMP].rc.rocker_l_ < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_l1 < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r_ > RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r1 < -RC_CALI_VALUE_HOLE)//下外八校准IMU
	{
		if(!cali_cmd_time)
			DWT_GetDeltaT(&cali_cmd_time);
		calibrating_time += DWT_GetDeltaT(&cali_cmd_time);
		if(calibrating_time > 2)//持续时间大于2s
		{
			state = CAIL_IMU;
		}
	}
	    else if(cail_rc_data[TEMP].rc.rocker_l_ < -RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_l1 > RC_CALI_VALUE_HOLE  && cail_rc_data[TEMP].rc.rocker_r_ > RC_CALI_VALUE_HOLE && cail_rc_data[TEMP].rc.rocker_r1 < -RC_CALI_VALUE_HOLE)//下外八校准IMU
    {
        if(!cali_cmd_time)
            DWT_GetDeltaT(&cali_cmd_time);
        calibrating_time += DWT_GetDeltaT(&cali_cmd_time);
        if(calibrating_time > 2)//持续时间大于2s
        {
            state = TRAN_ADJUST; // 新增：进入tran_mode状态
        }
    }
	else
	{
 		AlarmSetStatus(buzzer_cali,ALARM_OFF);
		cali_cmd_time = 0;
		calibrating_time = 0;

	}
	
}

//float debugif;
//float debugelse;
//static void GimbalCalibrateControl(void)
//{
//    static float max_pitch_temp = 0, min_pitch_temp = 0;
//    // 新增yaw轴最大最小值临时变量
//    static float max_yaw_temp = 0, min_yaw_temp = 0;
//    static float cali_time = 0; // 校准持续时间
//    static uint32_t cali_start_time; // 校准开始标志
//    calistep = GIMBAL_CALI_START_STEP;
//    AlarmSetOctave(buzzer_cali,OCTAVE_4);
//	
//    SubGetMessage(gimbal_cali_sub, &gimbal_cali_data);

//    // 若校准开始标志为0，说明校准还未开始计时，进行初始化操作
//    if (cali_start_time == 0)
//    {
//        // 使用提供的DWT_GetDeltaT函数记录校准开始时间
//        DWT_GetDeltaT(&cali_start_time);
//        cali_time = 0; 
//        // 初始化所有临时变量为当前角度
//        max_pitch_temp = min_pitch_temp = gimbal_cali_data.gimbal_imu_data.Pitch ;
//        max_yaw_temp = min_yaw_temp = gimbal_cali_data.gimbal_imu_data.Yaw ;
//    }
//    else
//    {
//        // 计算从开始到现在经过的时间，并累加到校准持续时间中
//        cali_time += DWT_GetDeltaT(&cali_start_time); 
//    }

//    // 在校准时间小于10秒的情况下，更新pitch和yaw的最大最小值
//    if (cali_time < 30) 
//    {
//			debugif++;
//        // 更新pitch轴最大最小值
//        if (max_pitch_temp < gimbal_cali_data.gimbal_imu_data.Pitch ) 
//        {
//            max_pitch_temp = gimbal_cali_data.gimbal_imu_data.Pitch;
//        }
//        if (min_pitch_temp > gimbal_cali_data.gimbal_imu_data.Pitch) 
//        {
//            min_pitch_temp = gimbal_cali_data.gimbal_imu_data.Pitch;
//        }

//        // 新增：更新yaw轴最大最小值（与pitch逻辑一致）
//        if (max_yaw_temp < gimbal_cali_data.gimbal_imu_data.Yaw ) 
//        {
//            max_yaw_temp = gimbal_cali_data.gimbal_imu_data.Yaw;
//        }
//        if (min_yaw_temp > gimbal_cali_data.gimbal_imu_data.Yaw ) 
//        {
//            min_yaw_temp = gimbal_cali_data.gimbal_imu_data.Yaw;
//        }
//    }
//    else
//    {
//			debugelse++;
//        // 校准时间达到10秒，记录pitch轴数据
//        cali_data_save.max_pitch = max_pitch_temp;
//        cali_data_save.min_pitch = min_pitch_temp;
//        cali_data_save.zero_pitch = (max_pitch_temp + min_pitch_temp) / 2;

//        // 记录yaw数据
//        cali_data_save.max_yaw = max_yaw_temp;       // 新增：保存yaw最大值
//        cali_data_save.min_yaw = min_yaw_temp;       // 新增：保存yaw最小值
//        cali_data_save.zero_yaw = (max_yaw_temp + min_yaw_temp) / 2;  // 基于范围计算零位

//        cali_data_save.cali_status = 1;
//			
//        //恢复Flash存储逻辑（根据实际需求启用）
//         flash_erase_address(CALIBRATE_DATA_ADDR,1);
////			        flash_read(CALIBRATE_DATA_ADDR, debug_buf, sizeof(cali_data_t)/4);
//					memcpy(write_buf, &cali_data_save, sizeof(cali_data_t));
////         flash_write_single_address(CALIBRATE_DATA_ADDR, (uint32_t *)&cali_data_save, sizeof(cali_data_t)/4); 
//			    flash_write_single_address(CALIBRATE_DATA_ADDR, write_buf, sizeof(cali_data_t)/4);
////				memset(&temp_buf,0,sizeof(temp_buf));	
////        flash_read(CALIBRATE_DATA_ADDR, debug_temp_buf, sizeof(cali_data_t)/4);

//        // 关闭蜂鸣器
//        AlarmSetStatus(buzzer_cali,ALARM_OFF);
//        state = CAIL_OFF;
//        calistep = GIMBAL_CALI_END_STEP;
//    }
//}

static void GimbalCalibrateControl(void)
{
	if(pitch_motor) pitch_motor->motor_settings.angle_rad_format_flag = FORMAT_DISABLE;
  if(yaw_motor) yaw_motor->motor_settings.angle_rad_format_flag = FORMAT_DISABLE;
	static float max_pitch_temp = 0,min_pitch_temp = 0;
	static float max_yaw_temp = 0, min_yaw_temp = 0;
	static float cali_time = 0;//校准持续时间
	static uint32_t cali_start_time;//校准开始时间戳
	
  AlarmSetOctave(buzzer_cali,OCTAVE_4);
	SubGetMessage(gimbal_cali_sub,&gimbal_cali_data);
	if(cali_time == 0)
	{
		DWT_GetDeltaT(&cali_start_time);

		
	}
	if(!max_pitch_temp && !min_pitch_temp)	//赋初始值
	{
		max_pitch_temp = gimbal_cali_data.pitch_ecd_angle;
		min_pitch_temp = gimbal_cali_data.pitch_ecd_angle;
	}
	if(!max_yaw_temp && !min_yaw_temp)	//赋初始值
	{
		max_yaw_temp = gimbal_cali_data.yaw_motor_single_round_angle;
		min_yaw_temp = gimbal_cali_data.yaw_motor_single_round_angle;
	}
	if(cali_time < 10)//校准10s
	{
		cali_time += DWT_GetDeltaT(&cali_start_time);
		if(max_pitch_temp < gimbal_cali_data.pitch_ecd_angle)	//记录最大pitch角度
		{
			max_pitch_temp = gimbal_cali_data.pitch_ecd_angle;
		}
		if(min_pitch_temp > gimbal_cali_data.pitch_ecd_angle)	//记录最小pitch角度
		{
			 min_pitch_temp = gimbal_cali_data.pitch_ecd_angle;
		}
		if (max_yaw_temp < gimbal_cali_data.yaw_motor_single_round_angle ) 
        {
            max_yaw_temp = gimbal_cali_data.yaw_motor_single_round_angle;
        }
        if (min_yaw_temp > gimbal_cali_data.yaw_motor_single_round_angle ) 
        {
            min_yaw_temp = gimbal_cali_data.yaw_motor_single_round_angle;
        }
	}
	else
	{
		cali_data_save.max_pitch = max_pitch_temp;
		cali_data_save.min_pitch = min_pitch_temp;
		cali_data_save.zero_pitch = (max_pitch_temp + min_pitch_temp) / 2;
		cali_data_save.max_yaw = max_yaw_temp ;
		cali_data_save.min_yaw = min_yaw_temp ;
		cali_data_save.zero_yaw = (max_yaw_temp + min_yaw_temp) / 2;
		cali_data_save.cali_status = 1;
		
		 memset(write_buf, 0, sizeof(write_buf));  // 清空写入缓冲区
     memcpy(write_buf, &cali_data_save, CALI_DATA_SIZE);  // 按字节拷贝完整数据
     flash_erase_address(CALIBRATE_DATA_ADDR, CALI_DATA_WORD_CNT);  // 按实际需要的扇区数擦除
     flash_write_single_address(CALIBRATE_DATA_ADDR, write_buf, CALI_DATA_WORD_CNT);  // 写入完整数据

    AlarmSetStatus(buzzer_cali,ALARM_OFF);
		
		state = CAIL_OFF;
		if(pitch_motor) pitch_motor->motor_settings.angle_rad_format_flag = FORMAT_ENABLE;
    if(yaw_motor) yaw_motor->motor_settings.angle_rad_format_flag = FORMAT_ENABLE;
	}
}

void CalibrateTask(RC_ctrl_t *cail_rc_data)
{	
	switch(state)
	{
		case CAIL_OFF:
			CailbrateOffControl(cail_rc_data);
			break;
		case CAIL_READY:
			CalibrateReadyControl(cail_rc_data);
			break;
		case CAIL_GIMBAL:
			GimbalCalibrateControl();
			break;
		default:
			break;
	}
	
}

