#ifndef _pid_h
#define _pid_h

#include "headfile.h"

typedef struct pid_arguments{
    float Kp;//比例系数
    float Ki;//积分系数
    float Kd;//微分系数
    float i_out;//积分项输出
    float err_current;//当前误差
    float err_last;//上一次误差
    float err_previous;//上上一次的误差(增量pid)
    double target;//目标值
    float pid_out;//输出pid
    //积分限幅
    float i_max;
    float i_min;
    //pid输出限幅度
    float pid_max;
    float pid_min;
}PID;





float PID_Increase(PID* pid,float now_value,float Target_value);
float PID_Realize(PID* pid,float now_value,float Target_value);


//void PID_calculation(void);
extern PID turn_pid;
extern PID turn2_pid;
extern PID turncheck_pid;
extern PID motor1_pid;
extern PID motor2_pid;
extern PID motor3_pid;
extern PID motor4_pid;
extern PID motor1_Realizepid;
extern PID motor2_Realizepid;
extern PID motor3_Realizepid;
extern PID motor4_Realizepid;
extern PID adjust_mid_x_pid;
extern PID adjust_mid_y_pid;
extern PID adjust_control_pid;
extern PID translation_pid;
extern PID cir_left;
extern PID cir_right;

#endif
