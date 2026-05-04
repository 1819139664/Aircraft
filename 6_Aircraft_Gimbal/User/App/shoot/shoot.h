#ifndef SHOOT_H
#define SHOOT_H

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
#define Fric_UP 1160
	
#define Fric_UP2 1160

#define Fric_DOWN 1100
#define Fric_OFF 1000
 
void ShootInit(void);

/**
 * @brief 发射任务
 * 
 */
void ShootTask(void);

#endif // SHOOT_H
