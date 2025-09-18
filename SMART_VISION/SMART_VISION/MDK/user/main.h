#ifndef _MAIN_H
#define _MAIN_H


#include "headfile.h"
#define BEEP_PIN   B11       //定义蜂鸣器引脚

extern uint8_t flag_finish;                         	 //一个点的任务完成标志 0 表示在计算下一个点的位置和需要旋转的角度，1表示正在去往下一个，2表示到达进行识别任务，完成后计算下一个点               
extern float record_angle;                        //记录临时角度
extern int num_now[5];
extern int encoder_v[8];
extern int X;
extern int Y;
extern uint8 temp_x;
extern uint8 temp_y;
extern int last_X;
extern int last_Y;
extern float target_speed;
extern float recode_angle;
extern uint8 flag_finish2_stage;
extern int temp_nextx;
extern int temp_nexty;
extern uint8 msg[18];
extern float recode_opponentangle;
extern uint8 flag_stop;
extern uint8 send_shibiecount;
extern uint16 time_fen;
extern uint16 time_haomiao;
extern uint8 flag_speed;
#endif


