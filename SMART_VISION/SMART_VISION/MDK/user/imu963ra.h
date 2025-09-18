//#ifndef _ICM20602_H
//#define _ICM20602_H
//#define DEG2RAD		0.017453293f	/* 度转弧度 π/180 */
//#define RAD2DEG		57.29578f			/* 弧度转度 180/π */

//#define PI          3.1415926f
//#define Kp_imu963ra 30.0f                       
////Kp比例增益 决定了加速度计和磁力计的收敛速度
//#define Ki_imu963ra 0.007f          
////Ki积分增益 决定了陀螺仪偏差的收敛速度
//#define halfT 0.0025f      
////halfT采样周期的一半
//#define dt 0.005f		

//#include "headfile.h"

//typedef struct gyro_param_t{

//float Xdata;
//float Ydata;
//float Zdata;
//float Xacc;
//float Yacc;
//float Zacc;


//}Gyro;

//typedef struct icm_20602{
//float acc_x;
//float acc_y;
//float acc_z;
//float gyro_x;
//float gyro_y;
//float gyro_z;
//float mag_x;
//float	mag_y;
//float	mag_z;

//}icm_param_t;

//typedef struct quater{

//float q0;
//float q1;
//float q2;
//float q3;


//}quater_param_t;

//typedef struct eulerAngle_data{

//float pitch;
//float yaw;
//float roll;

//}euler_param_t;


//extern float a_x;
//extern float a_y;
//extern float a_z;
//extern euler_param_t eulerAngle;
//extern quater_param_t Q_info;
//extern float record_Q[4];
//extern float arbitrarily_angle;
//extern float arbitrarily_angle_opponent;
//extern float yaw_angle;
//extern float q0, q1, q2, q3;
//extern float last_yaw;
//void gyroOffsetInit(void);     
//void icmGetValues(void); 
//void get_angle(void);
//void AHRSupdate(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz,float *roll,float *pitch,float *yaw);

//#endif


