/**************************************************************************
*
*@file     	 motor_control
*@brief      电机的相关控制
*
***************************************************************************/

#ifndef _motor_control_h
#define _motor_control_h

typedef struct motor_control{

	int motor1;    //左前轮
	int motor2;    //右前轮
	int motor3;    //后左轮
	int motor4;		 //后右轮
	
}MOTOR;

typedef struct motor_model{

	int motor1;    //左前轮
	int motor2;    //右前轮
	int motor3;    //后左轮
	int motor4;		 //后右轮
	
}MODEL;


extern MOTOR motor;
extern MODEL forward;
extern MODEL back;
extern MODEL right;
extern MODEL left;
extern MODEL turn_right;
extern MODEL turn_left;
extern MODEL circle_left;
extern MODEL circle_right;

void motor_init(void);     //pwm的初始化函数
void motor_ctrl(MODEL *model);
void motor_stop(void);
void motor_control(void);     //用于测试电机转动

#endif


