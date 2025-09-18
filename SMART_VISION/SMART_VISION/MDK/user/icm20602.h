//#ifndef _ICM20602_H
//#define _ICM20602_H

//#define PI          3.1415926f
//#include "headfile.h"

//typedef struct gyro_param_t{

//	float Xdata;
//	float Ydata;
//  float Zdata;
//	float Xacc;
//	float Yacc;
//	float Zacc;
//	
//	
//}Gyro;

//typedef struct KFT{

//		float LastP;
//	float NewP;
//	float kg;
//	float Q;
//	float R;
//	float out;

//}kfp;



//typedef struct icm_20602{
//	float acc_x;
//	float acc_y;
//  float acc_z;
//	float gyro_x;
//	float gyro_y;
//	float gyro_z;
//}icm_param_t;

//typedef struct quater{

//	float q0;
//	float q1;
//	float q2;
//	float q3;
//	

//}quater_param_t;

//typedef struct eulerAngle_data{
//	
//	float pitch;
//	float yaw;
//	float roll;
//	
//}euler_param_t;

////1. 结构体类型定义
//typedef struct 
//{
//    float LastP;//上次估算协方差 初始化值为0.02
//    float Now_P;//当前估算协方差 初始化值为0
//    float out;//卡尔曼滤波器输出 初始化值为0
//    float Kg;//卡尔曼增益 初始化值为0
//    float Q;//过程噪声协方差 初始化值为0.001
//    float R;//观测噪声协方差 初始化值为0.543
//}KFP;//Kalman Filter parameter



//extern float a_x;
//extern float a_y;
//extern float a_z;
//extern euler_param_t eulerAngle;
//extern quater_param_t Q_info;
//extern float record_Q[4];
//extern Gyro GyroOffset;
//void gyroOffsetInit(void);     
//void icmGetValues(void); 
//void get_angle(void);
//void icm20602_test(void);

//#endif
