#include "shoot.h"
#include "robot_def.h"
#include "main.h"  // 包含主头文件，其中有HAL库相关定义
#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
//#include "general_def.h"
#include "tim.h"
 extern Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
TIM_HandleTypeDef *friction_fl, *friction_fr, *friction_bl, *friction_br; // 摩擦轮电机
DJIMotorInstance *loader; // 拨盘电机
TIM_HandleTypeDef DEBUG_friction_fl, DEBUG_friction_fr, DEBUG_friction_bl, DEBUG_friction_br;
DJIMotorInstance DEBUG_loader;
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息




static void fric_off(void)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1,Fric_OFF);
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,Fric_OFF);
}
static void fric1_on(uint16_t cmd)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1,cmd);
}
static void fric2_on(uint16_t cmd)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,cmd);
}






void ShootInit(void)
{

	  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);  // 使能CH1的PWM输出
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);  // 使能CH2的PWM输出
    __HAL_TIM_ENABLE(&htim1);  
   
	
	  		friction_fl = &htim1;  // 摩擦轮左前 -> TIM1
        friction_fr = &htim1;  // 摩擦轮右前 -> TIM1（若共用一个定时器，需用不同通道）
	     
    // 拨盘电机CAN初始化
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 0, // 30
                .Ki = 0.0,
                .Kd = 0,
                .MaxOut = 1000,
            },
            
						.speed_PID = {
                .Kp = 100, // 10
                .Ki = 0.5, // 1
                .Kd = 0.2,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 100000,
                .MaxOut = 6000,
            },
            .current_PID = {
                .Kp = 0.250, // 0.7
                .Ki = 0.10, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 6000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, 
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = (Closeloop_Type_e)(CURRENT_LOOP | SPEED_LOOP ),
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type =M2006  // 2006
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}






//防止超热量
static uint8_t JudgeCanShoot(void)
{
	if(shoot_cmd_recv.now_heat + 45 > shoot_cmd_recv.heat_limit)	//一发子弹10热量留4发缓存
		return 1;
	else 
		return 0;
}

//防止超射速
static uint16_t JudgeBulletSpeed(void)
{
	static uint16_t deleat = 0;
	static float last;
	if(shoot_cmd_recv.initial_speed > 25 && last != shoot_cmd_recv.initial_speed)	//步兵初速上限25m/s
	{
		deleat += 10;
		last = shoot_cmd_recv.initial_speed;
		return deleat;
	}
	else
	{
		last = shoot_cmd_recv.initial_speed;
		return deleat;
	}
}

//堵转判断
static uint8_t JudgeBlock(void)
{
	static float stop_cnt;	//拨盘未达到目标速度的计时
	if(0.8* fabs(loader->motor_controller.pid_ref*6) > fabs( loader->measure.speed_aps) )
	{
		stop_cnt += loader->dt;
	}
	else
	{
		stop_cnt = 0;
	}
	if(stop_cnt > 0.3f)
	{
		return 1;
	}
	else
		return 0;

}


float ref;
///* 机器人发射机构控制核心任务 */
void ShootTask(void)
{
    static loader_mode_e load_state;
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    load_state = shoot_cmd_recv.load_mode;
    DEBUG_friction_fl = *friction_fl;
    DEBUG_loader = *loader;
//    static uint8_t first_shot_flag = 1;
//    static uint32_t last_shot_time = 0;
//    
//    // 检测到发射指令
//    if (shoot_cmd_recv.shoot_mode == SHOOT_ON && 
//        shoot_cmd_recv.load_mode == LOAD_BURSTFIRE) {
//        
//        if (first_shot_flag) {
//            // 第一发，给云台一个反向补偿
//            gimbal_cmd_send.pitch = -0.03f;  // 负值下压
//            first_shot_flag = 0;
//            last_shot_time = HAL_GetTick();
//        }
//        
//        // 补偿持续100ms后逐渐撤销
//        if (!first_shot_flag && HAL_GetTick() - last_shot_time > 100) {
//					
//            gimbal_cmd_send.pitch = 0;
//        }
//    } else {
//        // 发射停止，重置标志
//        first_shot_flag = 1;}
	
	
    switch (shoot_cmd_recv.shoot_mode)
    {
        case SHOOT_OFF:
					  fric_off();
            DJIMotorStop(loader);
            break;
        case SHOOT_ON:
            // 可以根据实际情况设置默认占空比
//				    fric1_on(Fric_UP);
//				    fric2_on(Fric_UP2);
            DJIMotorEnable(loader);
            break;
        default:
            while(1);
    }

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
			  
			      fric1_on(Fric_UP - JudgeBulletSpeed());
				    fric2_on(Fric_UP2  - JudgeBulletSpeed());
           
			
			
			   
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
//        switch (shoot_cmd_recv.bullet_speed)
//        { 
//        case SMALL_AMU_15:
//            __HAL_TIM_SET_COMPARE(friction_fl, TIM_CHANNEL_1, 200);
//            __HAL_TIM_SET_COMPARE(friction_fr, TIM_CHANNEL_2, 200);
//            break;
//        case SMALL_AMU_18:
//            __HAL_TIM_SET_COMPARE(friction_fl, TIM_CHANNEL_1, 300);
//            __HAL_TIM_SET_COMPARE(friction_fr, TIM_CHANNEL_2, 300);
//            break;
//        case SMALL_AMU_30:
//            __HAL_TIM_SET_COMPARE(friction_fl, TIM_CHANNEL_1, 400);
//            __HAL_TIM_SET_COMPARE(friction_fr, TIM_CHANNEL_2, 400);
//            break;
//        default: // 当前为了调试设定的默认值4000,因为还没有加入裁判系统无法读取弹速.
//            __HAL_TIM_SET_COMPARE(friction_fl, TIM_CHANNEL_1, 500);
//            __HAL_TIM_SET_COMPARE(friction_fr, TIM_CHANNEL_2, 500);

//            break;
        
    }
    else // 关闭摩擦轮
    {
			  					  fric_off();
        load_state = LOAD_STOP;
    }
   
		if(JudgeCanShoot())
		load_state = LOAD_STOP;
	  if(JudgeBlock())
		load_state = LOAD_REVERSE;
		
    switch (load_state)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式
//    case LOAD_1_BULLET:
//        // 可以根据实际情况设置拨盘电机参考值
//        DJIMotorOuterLoop(loader, SPEED_LOOP);
//        DJIMotorSetRef(loader,2000); 
//        break;
    // 连发模式,对速度闭环
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * ((360 / NUM_PER_CIRCLE) / 6) * REDUCTION_RATIO_LOADER);
		    break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, -shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER);
        // ...
        break;
    default:
        while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}    
