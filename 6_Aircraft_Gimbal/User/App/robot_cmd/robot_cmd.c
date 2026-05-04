// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "calibrate.h"
#include "vision.h"
// module
#include "message_center.h"
#include "remote_control.h"
#include "INS_task.h"
#include "dji_motor.h"
#include "user_lib.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#include "core_cm4.h"

#include "rm_referee.h"
#include "referee_UI.h"
#include "referee_task.h"
// 私有宏,自动将编码器转换成角度值
//#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
//#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360
//#define USE_VISION_FIRE_CONTROL

#define YAW_ALIGN_ANGLE 0
#define PTICH_HORIZON_ANGLE 0

RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
INS_t *ins_data;
cali_data_t *calibrate_data;


 Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
 Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Subscriber_t *vision_feed_sub;         // 视觉反馈信息订阅者
Vision_Upload_Data_s vision_fetch_data; // 从视觉获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

referee_info_t* referee_data; 

//static int16_t LimitRemoteRCValue(int16_t rc_channel_value)
//{
//    // 1. 检查遥控器值是否超过阈值
//    if (abs(rc_channel_value) > RC_CHANNEL_MAX_THRESHOLD)
//    {
//        
//            return 0; // 置0
//    }
//    // 正常情况返回原始值
//    return rc_channel_value;
//}





//static float YawLimit(float add)
//{
//	if(gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
//	{
//		if(gimbal_fetch_data.yaw_motor_single_round_angle <= calibrate_data->max_yaw && gimbal_fetch_data.yaw_motor_single_round_angle >= calibrate_data->min_yaw)
//		{
//			return add;
//		}
//		else if(add * (gimbal_fetch_data.yaw_motor_single_round_angle  - calibrate_data->max_yaw ) < 0 || add * (gimbal_fetch_data.yaw_motor_single_round_angle - calibrate_data->min_yaw ) < 0)
//		{
//			return add;
//		}
//	}
//	return 0;
//}



/**
 * @brief ???????????
 * @param bmi088: BMI088????????(????????)
 * @param gimbal_cmd: ?????????(???Yaw?Pitch??)
 * @note 1. X??????? ? Yaw?????(????K_YAW_GYRO???)
 *       2. Y??????? ? ???
 *       3. Z??????? ? Pitch???(????K_PITCH_GYRO???)
 */
//#define K_YAW_GYRO  0.001f   // Yaw????????(????????)
//#define K_PITCH_GYRO 0.001f  // Pitch????????(????????)

//void Gyro_Assist_Gimbal_Control(IMU_Data_t *bmi088, Gimbal_Ctrl_Cmd_s *gimbal_cmd)
//{
//    if (bmi088 == NULL || gimbal_cmd == NULL)
//        return;  // ?????

//    // 1. X??????? ? Yaw???????(????:?Yaw = -K_YAW_GYRO * ?GyroX)
//    gimbal_cmd->yaw = RadFormat(gimbal_cmd->yaw - K_YAW_GYRO * bmi088->Gyro[0]);

//    // 2. Y??????? ? ???
//    // (???,????)

//    // 3. Z??????? ? Pitch?????(????:?Pitch = K_PITCH_GYRO * ?GyroZ)
//    float pitch_add = K_PITCH_GYRO * bmi088->Gyro[2];
//    gimbal_cmd->pitch = RadFormat(gimbal_cmd->pitch + PitchLimit(pitch_add));  // ????Pitch????
//}




/**
  * @brief  补偿值限幅函数（防止补偿过度导致云台超量程）
  * @param  val: 原始补偿值
  * @param  min_val: 最小限幅值
  * @param  max_val: 最大限幅值
  * @retval 限幅后的补偿值
  */
//static float Compensate_Limit(float val, float min_val, float max_val)
//{
//    if (val > max_val) return max_val;
//    else if (val < min_val) return min_val;
//    else return val;
//}

///**
//  * @brief  Roll横滚角补偿Yaw/Pitch核心函数（满足Roll左偏→Yaw右偏需求）
//  * @param  raw_yaw: 原始云台Yaw指令指针（rad）
//  * @param  raw_pitch: 原始云台Pitch指令指针（rad）
//  * @param  ins_data: INS姿态数据指针（包含解算后的Roll/Pitch/Yaw角）
//  * @note   坐标系规范：Roll左偏为负、右偏为正；Yaw右偏为正、左偏为负
//  *         核心逻辑：Roll左偏（负）→ Yaw正向补偿（右偏）；Roll横滚→Pitch反向补偿（防失稳）
//  */

//void Gyro_Roll_Compensate_YawPitch(float *raw_yaw, float *raw_pitch, const INS_t *ins_data)
//{
//    // 空指针校验（兼容工程原有代码规范，防止程序崩溃）
//    if (raw_yaw == NULL || raw_pitch == NULL || ins_data == NULL)
//        return;
//    
//    float roll_angle = ins_data->Roll;  // 获取解算后的Roll横滚角（rad）
//    float yaw_comp, pitch_comp;         // 补偿值缓存
//    
//    // 1. Roll对Yaw补偿（核心：Roll左偏→Yaw右偏）
//    // 公式：Yaw补偿值 = Roll角 × 补偿系数 → Roll左偏（负）→ Yaw正向补偿（右偏）
//    yaw_comp = Compensate_Limit(roll_angle * ROLL2YAW_COMP_K, -YAW_COMP_LIMIT, YAW_COMP_LIMIT);
//    *raw_yaw = RadFormat(*raw_yaw + yaw_comp);  // 弧度归一化（复用工程原有函数）
//    
//    // 2. Roll对Pitch补偿（反向补偿，防止云台横滚时俯仰失稳）
//    // 公式：Pitch补偿值 = -Roll角 × 补偿系数 → Roll左偏（负）→ Pitch正向补偿，保持平衡
//    pitch_comp = Compensate_Limit(-roll_angle * ROLL2PITCH_COMP_K, -PITCH_COMP_LIMIT, PITCH_COMP_LIMIT);
//    *raw_pitch = RadFormat(*raw_pitch + pitch_comp);  // 弧度归一化
//}




static float PitchLimit(float add)
{
	if(gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
	{
		if(gimbal_fetch_data.pitch_ecd_angle <= calibrate_data->max_pitch && gimbal_fetch_data.pitch_ecd_angle >= calibrate_data->min_pitch)
		{
			return add;
		}
		else if(add * (gimbal_fetch_data.pitch_ecd_angle - calibrate_data->max_pitch) < 0 || add * (gimbal_fetch_data.pitch_ecd_angle - calibrate_data->min_pitch) < 0)
		{
			return add;
		}
	}
	return 0;
}




static float YawLimit(float add)
{
if(gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
{
	if(gimbal_fetch_data.yaw_motor_single_round_angle <= calibrate_data->max_yaw && gimbal_fetch_data.yaw_motor_single_round_angle >= calibrate_data->min_yaw)
	{
		return add;
	}
	else if(add * (gimbal_fetch_data.yaw_motor_single_round_angle - calibrate_data->max_yaw) < 0 || add * (gimbal_fetch_data.yaw_motor_single_round_angle - calibrate_data->min_yaw) < 0)
	{
		return add;
	}
}
return 0;
}


//static float PitchLimit(float add)
//{
//    // 无力模式直接返回0
//    if(gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE)
//    {
//        return 0;
//    }

//    float current_pitch = gimbal_fetch_data.pitch_ecd_angle;
//    float max_p = calibrate_data->min_pitch;
//    float min_p = calibrate_data->max_pitch;

//    // 1. 角度在正常范围内：返回原始指令
//    if (current_pitch >= min_p && current_pitch <= max_p)
//    {
//        return add;
//    }

//   
//    if (current_pitch > max_p)
//    {
//        return (add < 0) ? add : 0; // add<0=数据抬头=实际低头，抵消过限
//    }

//    
//    if (current_pitch < min_p)
//    {
//        return (add > 0) ? add : 0; // add>0=数据低头=实际抬头，抵消过限
//    }

//    // 兜底返回0
//    return 0;
//}


void VisionControlSet(void)
{
	if(vision_fetch_data.vision_state == NO_TARGET)
	{
		return;
	}
	else
	{
//		gimbal_cmd_send.pitch = vision_fetch_data.aim_pitch;
		gimbal_cmd_send.pitch += PitchLimit(0.000004f * (float)rc_data[TEMP].rc.rocker_r1);
 
		gimbal_cmd_send.yaw = vision_fetch_data.aim_yaw;
		   //  gimbal_cmd_send.yaw += YawLimit(-0.000001f * (float)rc_data[TEMP].rc.rocker_r_);

#ifdef USE_VISION_FIRE_CONTROL
		if(vision_fetch_data.fire_advice == SHOOT_STOP)
			shoot_cmd_send.shoot_mode = SHOOT_STOP;
#endif
	}
}




//static void RemoteControlSet(void)
//{
//    // 新增：获取处理后的遥控器通道值
//    int16_t rc_rocker_l_ = LimitRemoteRCValue(rc_data[TEMP].rc.rocker_l_);
//    int16_t rc_rocker_l1 = LimitRemoteRCValue(rc_data[TEMP].rc.rocker_l1);

//    // ==================== 右侧开关：控制云台模式 ====================
//    // 右侧开关上：底盘跟随云台
//    if (switch_is_up(rc_data[TEMP].rc.switch_right))
//    {
//        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
//        robot_state = ROBOT_READY;
//    }
//    // 右侧开关中：底盘和云台分离
//     if (switch_is_mid(rc_data[TEMP].rc.switch_right))
//    {
//        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
//        robot_state = ROBOT_READY;
//    }
//    // 右侧开关下：无力模式（全系统断电）
//    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
//    {
//        robot_state = ROBOT_STOP;
//        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
//    }

//    // ==================== 左侧开关：控制发射机构 ====================
//    // 左侧开关中：摩擦轮开 + 连发模式
//    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
//    {
//        shoot_cmd_send.friction_mode = FRICTION_ON;
//        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
//        shoot_cmd_send.shoot_mode = SHOOT_ON;
//        shoot_cmd_send.bullet_speed = SMALL_AMU_18;  // 默认弹速
//    }
//    // 右侧开关上：摩擦轮开 + 单发模式
//    if (switch_is_up(rc_data[TEMP].rc.switch_right))
//    {
//        shoot_cmd_send.friction_mode = FRICTION_ON;
//        shoot_cmd_send.load_mode = LOAD_1_BULLET;
//        shoot_cmd_send.shoot_mode = SHOOT_ON;
//        shoot_cmd_send.bullet_speed = TEST;  // 默认弹速
//    }
//    // 左侧开关下：摩擦轮关 + 拨弹盘停
//    else if (switch_is_down(rc_data[TEMP].rc.switch_left))
//    {
//        shoot_cmd_send.friction_mode = FRICTION_OFF;
//        shoot_cmd_send.load_mode = LOAD_STOP;
//        shoot_cmd_send.shoot_mode = SHOOT_OFF;
//    }

//		if(switch_is_down(rc_data[TEMP].rc.switch_left) && switch_is_down(rc_data[TEMP].rc.switch_right))	//俩侧开关拨下,检测校准条件
//	{
//		CalibrateTask(rc_data);
//	}
//	
//    // ==================== 拨轮控制弹速（可选） ====================
//    // 使用左侧拨轮调节弹速（只有在摩擦轮开启时才生效）
//    if (shoot_cmd_send.friction_mode == FRICTION_ON)
//    {
//        // 拨轮值范围：-660 ~ 660，映射到不同的弹速档位
//        int16_t dial_value = rc_data[TEMP].rc.dial;
//        
//        if (dial_value > 200)
//        {
//            shoot_cmd_send.bullet_speed = BULLET_SPEED_HIGH;  // 高速
//        }
//        else if (dial_value < -200)
//        {
//            shoot_cmd_send.bullet_speed = BULLET_SPEED_LOW;   // 低速
//        }
//        else
//        {
//            shoot_cmd_send.bullet_speed = BULLET_SPEED_MID;   // 中速
//        }
//    }

//    // ==================== 拨弹反转功能（独立控制） ====================
//    // 当右侧开关处于无力模式时，禁止拨弹反转
//    if (robot_state != ROBOT_STOP)
//    {
//        // 可以通过键盘或特定按键组合实现反转
//        // 这里保留原有逻辑：右侧开关上+特定条件
//        if (switch_is_up(rc_data[TEMP].rc.switch_right) && 
//            switch_is_up(rc_data[TEMP].rc.switch_left))
//        {
//            shoot_cmd_send.load_mode = LOAD_REVERSE;
//        }
//    }

//    // ==================== 云台控制 ====================
//    // 只有不在无力模式时，才响应云台控制
//    if (robot_state != ROBOT_STOP)
//    {
//        // 俯仰控制
//        gimbal_cmd_send.pitch += PitchLimit(0.000001f * (float)rc_data[TEMP].rc.rocker_r1);
//						  gimbal_cmd_send.yaw = RadFormat(gimbal_cmd_send.yaw  - 0.000001f * (float)rc_data[TEMP].rc.rocker_r_);

//        // 偏航控制
//			  gimbal_cmd_send.yaw = RadFormat(gimbal_cmd_send.yaw  - 0.000001f * (float)rc_data[TEMP].rc.rocker_r_);

//       // gimbal_cmd_send.yaw += YawLimit(-0.000001f * (float)rc_data[TEMP].rc.rocker_r_);
//    }

//    // ==================== 视觉模式切换 ====================
//    // 左侧开关下 + 键盘特定按键（或单独按键）开启视觉模式
//    // 这里保持原有逻辑
//    	if (switch_is_down(rc_data[TEMP].rc.switch_left)) 				// 左侧开关状态为[下],视觉模式
//    {
//		VisionControlSet();
//    }
//		
//		 shoot_cmd_send.shoot_rate = 3;
//}




static void RemoteControlSet(void)
{
//	// 云台参数,确定云台控制数据
//	gimbal_cmd_send.pitch -= PitchLimit(0.0005f * (float)rc_data[TEMP].rc.rocker_l1);
//	gimbal_cmd_send.yaw = theta_format(gimbal_cmd_send.yaw - 0.0005f * (float)rc_data[TEMP].rc.rocker_l_);

/*==============================无力检测==============================*/
	if (switch_is_down(rc_data[TEMP].rc.switch_right)) 				// 右侧开关状态[下],无力
	{
		robot_state = ROBOT_STOP;                                          
	}
    else
	{
        robot_state = ROBOT_READY;
	}
/*==============================右拨杆==============================*/
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) 				// 右侧开关状态[上]
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) 			// 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
/*==============================左拨杆==============================*/
	if (switch_is_down(rc_data[TEMP].rc.switch_left)) 				// 左侧开关状态为[下],视觉模式
    {
		VisionControlSet();
    }
/*==============================校准检测==============================*/
	if(switch_is_down(rc_data[TEMP].rc.switch_left) && switch_is_down(rc_data[TEMP].rc.switch_right))	//俩侧开关拨下,检测校准条件
	{
		CalibrateTask(rc_data);
	}
/*==============================发射检测==============================*/
    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100 || rc_data[TEMP].rc.dial > 100) // 向上(下)超过100,打开摩擦轮
	{
        shoot_cmd_send.friction_mode = FRICTION_ON;
	}
    else
	{
        shoot_cmd_send.friction_mode = FRICTION_OFF;
	}
	  if (robot_state != ROBOT_STOP)
    {
        // 俯仰控制
        gimbal_cmd_send.pitch += PitchLimit(-0.000001f * (float)rc_data[TEMP].rc.rocker_r1);
						  gimbal_cmd_send.yaw = RadFormat(gimbal_cmd_send.yaw  - 0.000001f * (float)rc_data[TEMP].rc.rocker_r_);

//        // 偏航控制
//			  gimbal_cmd_send.yaw = RadFormat(gimbal_cmd_send.yaw  - 0.000001f * (float)rc_data[TEMP].rc.rocker_r_);

       // gimbal_cmd_send.yaw += YawLimit(-0.000001f * (float)rc_data[TEMP].rc.rocker_r_);
    }
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
	{
		shoot_cmd_send.bullet_speed = TEST;
        shoot_cmd_send.load_mode = LOAD_REVERSE;
	}
	else if(rc_data[TEMP].rc.dial > 500)
	{
		shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
	}
    else
	{
        shoot_cmd_send.load_mode = LOAD_STOP;
	}
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 0.6;
}







float pitch_angle;

float get_pitch_angle(void) {

	
	
	
	  pitch_angle = ins_data->Pitch; // 负号是方向校准，根据实际测试结果决定是否保留
    
    // 3. 角度范围归一化：限制在[-π, π]，避免sin(theta)计算异常
    pitch_angle = RadFormat(pitch_angle);
    
    return pitch_angle;
	
}




/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet(void)
{
	
	rc_data[TEMP].mouse.x *= -1;
	rc_data[TEMP].mouse.y *= -1;
    gimbal_cmd_send.yaw = RadFormat(gimbal_cmd_send.yaw + (float)rc_data[TEMP].mouse.x / 10000); // 系数待测
    gimbal_cmd_send.pitch += PitchLimit((float)rc_data[TEMP].mouse.y / 10000);
    
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
		case 0:
			shoot_cmd_send.bullet_speed = TEST;
			break;
		case 1:
			shoot_cmd_send.bullet_speed = TEST;
			break;
		default:
			shoot_cmd_send.bullet_speed = TEST;
			break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 2) // E键设置发射模式
    {
		case 0:
			shoot_cmd_send.load_mode = LOAD_1_BULLET;
			break;
		default:
			shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
			break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
		case 0:
			shoot_cmd_send.friction_mode = FRICTION_OFF;
			break;
		default:
			shoot_cmd_send.friction_mode = FRICTION_ON;
			break;
    }
	switch (rc_data[TEMP].key_count[KEY_PRESS][Key_V] % 3) // V键切换云台模式
    {
		case 0:
			robot_state = ROBOT_STOP;
			break;
		case 1:
			robot_state = ROBOT_READY;
			gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
			shoot_cmd_send.shoot_mode = SHOOT_ON;
			break;
		default:
			robot_state = ROBOT_READY;
			gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
			shoot_cmd_send.shoot_mode = SHOOT_ON;
			break;
    }
    
	switch(rc_data[TEMP].mouse.press_l)//鼠标左键控制发射
	{
		case 1:
			shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
			break;
		default:
			shoot_cmd_send.load_mode = LOAD_STOP;//左键未按下停止发射
			break;
	}
	switch(rc_data[TEMP].mouse.press_r)
	{
		case 1:
			VisionControlSet();
			break;
		default:
			break;
	}
	switch (rc_data[TEMP].key_count[KEY_PRESS][Key_B] % 4) // B键reset
    {
		case 3:
			__disable_irq();
			NVIC_SystemReset();
			break;
		default:
			break;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler(void)
{
    // 遥控器掉线无力
	if(rc_data->rc_state == 0)
	{
		robot_state = ROBOT_STOP;
	}
    if (robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
       shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
		
}



void RobotCmdInit(void)
{
	rc_data = RemoteControlInit(&huart3);
	ins_data = GetInsData();
	calibrate_data = CalibrateInit();
	
	gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
	vision_feed_sub = SubRegister("vision_feed", sizeof(Vision_Upload_Data_s));
	
//	gimbal_cmd_send.pitch = 0;		作用不明，保留
	robot_state = ROBOT_READY;
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask(void)
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
	  SubGetMessage(vision_feed_sub, &vision_fetch_data);
    //CalcOffsetAngle();

   
	if (switch_is_up(rc_data[TEMP].rc.switch_left) || rc_data->rc_state == 2) 				// 左侧开关状态为[上]
	{
		MouseKeySet();
	}
	else
	{
		RemoteControlSet();
	}
	
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
	
	
	
	
		shoot_cmd_send.heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;		//热量上限
	  shoot_cmd_send.now_heat = referee_data->PowerHeatData.shooter_17mm_1_barrel_heat;			//当前热量
	  shoot_cmd_send.initial_speed = referee_data->ShootData.bullet_speed;
	
	
    // 设置视觉发送数据,还需增加加速度和角速度数据
	  VisionTask(RadToDeg(ins_data->Roll),-RadToDeg(ins_data->Pitch),RadToDeg(ins_data->Yaw));
  // VisionTask(1,2,3);
    // 推送消息,双板通信,视觉通信等
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
