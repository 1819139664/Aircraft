#ifndef __ROBOT_CMD_H
#define __ROBOT_CMD_H

#include "stdint.h"

void RobotCmdInit(void);
void RobotCMDTask(void);
// Roll角补偿Yaw/Pitch核心函数
// 输入：原始云台Yaw/Pitch指令（rad）、INS姿态数据指针
// 输出：补偿后的Yaw/Pitch指令（指针传递，直接修改）
void Gyro_Roll_Compensate_YawPitch(float *raw_yaw, float *raw_pitch, const INS_t *ins_data);
float get_pitch_angle(void);
#endif
