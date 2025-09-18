#ifndef _CONTROL2_H
#define _CONTROL2_H

#include "headfile.h"


#define SERVOMOTOR_PIN   PWM4_MODULE2_CHA_C30       //定义舵机引脚
#define duty_up 	2.2*50000/20
#define duty_mid 	1.65*50000/20
//#define duty_down 1.35*50000/20
#define duty_down 1.0*50000/20
#define T_acc 		0.005             //陀螺仪加速度计算位移的周期时间


typedef struct motor_goal_speed
{

  float motor3_goal_speed;  //左上
  float motor4_goal_speed;  //右上
  float motor1_goal_speed;  //左下
  float motor2_goal_speed;  //右下

}goal_speed;

typedef struct Speed{

//	float target_speed;
	float total_left_speed; //前左轮和后右轮
	float total_right_speed;//前右轮和后左轮
//	float front_left_speed;
//	float front_right_speed;
//	float back_left_speed;
//	float back_right_speed;
	
}SPEED;



extern goal_speed motors_goal_speed;
extern float x_dis;
extern float y_dis;
extern uint8 flag_tranfer;
extern float X_acc;
extern float Y_acc;
extern float data_Xacc;
extern float data_Yacc;
extern float end_X;
extern float end_Y;
extern uint8 tranfer_midx;
extern uint8 tranfer_midy;
extern float minimum_speed;
extern float add_speed;
extern float reduce_speed;
extern float first_accx;
extern float first_accy;
extern float max_speed;
extern uint8 close_y;
extern uint16 count_boun;
extern uint8 flag_coordinate_location;
extern uint8 recode_left_midx;
void motor_control2(void);
uint8 transfer_deal(uint8 sort);
void Mecannum_rotation(int now_x,int now_y,int goal_x,int goal_y,float now_w,float goal_w,float goal_w_speed,float goal_speed);
void rotation(int now_x,int now_y,int goal_x,int goal_y,int goal_speed);
void  WZL_arbitrarily_motor(uint8 falg_pid,float motor1,float motor2,float motor3,float motor4);
void WZL_adjust_control(float now_angle,float first_angle);
void transport_mission(uint8_t sort_goal,uint8_t nowx,uint8_t nowy,uint8_t (*coordinate)[2]);
void avoid_coordinate(uint8_t flag_avoid);
void transfer_avoid_coordinate(int nowx,int nowy,uint8_t (*coordinate)[2],uint8 goals_sort);
void int_to_char(uint8 flag_sign,unsigned char* arr, unsigned char arr_size, int *num, unsigned char num_size);
void WZL_turn_target(float target_angle);
void WZL_Mid_control(void);
void steeringengine_control(uint8 transfer);
void count_time(void);
void sliding_average_filter(float accX_data,float accY_data);
void Kalman_coalesce(float encoderX,float encoderY,float imuX,float imuY);
uint8 reach_boundary(uint8 sort_goals,int8 nextx,int8 nexty);
uint8 avoid_deal(uint8 goals_sort,float nowx,float nowy,float temp_nowx,float temp_nowy);
void adjust_find_image(int8 adjust_stage);
void Go_back(uint8 left_midx);
void find_closest(uint8_t (*p)[2],uint8 sort,uint8 nowx,uint8 nowy);
double dimension_kalman(double encoder_Sw,double imu_Sw);
#endif
