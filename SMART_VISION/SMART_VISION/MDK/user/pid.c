/*************************************************************************
*智能视觉组
*@file       pid
*@brief      pid的计算
*************************************************************************/

#include "pid.h"

PID turn_pid = {1.5,0.1,130.0,0.0,0.0,0.0,0.0,0.0,0.0,10.0,-10.0,40.0,-40.0},
		turn2_pid = {1.0,1.2,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,7000.0,-7000.0},
		turncheck_pid = {0.01,0.01,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.2,-0.2},
		motor1_pid = {220,300.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},		//230 300				//四个电机的PID
		motor2_pid = {270,300.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},   //280 300
		motor3_pid = {250,300.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},		//230 300
		motor4_pid = {260,300.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},   //24 0 300
		adjust_mid_x_pid = {0.045,0.001,0.05,0.0,0.0,0.0,0.0,0.0,0.0,0.1,-0.1,0.50,-0.50},       //根据中心点纠正时的PID
		adjust_mid_y_pid = {0.061,0.001,0.1,0.0,0.0,0.0,0.0,0.0,0.0,0.1,-0.1,0.60,-0.60},
		adjust_control_pid = {0.04,0.001,0.1,0.0,0.0,0.0,0.0,0.0,0.0,0.1,-0.1,0.30,-0.30},
		cir_left = {83.8,3.6,16.90,0.0,0.0,0.0,0.0,0.0,0.0,1500.0,-1500.0,9000.0,-9000.0},
		cir_right = {83,5.6,16.90,0.0,0.0,0.0,0.0,0.0,0.0,1500.0,-1500.0,9000.0,-9000.0},
		turn_adjust_pid = {290.0,0.1,0.1,0.0,0.0,0.0,0.0,0.0,0.0,500.0,-500.0,10000.0,-10000.0},	
		motor1_Realizepid = {13500,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},						//四个电机的PID
		motor2_Realizepid = {13500,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},
		motor3_Realizepid = {14500,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0},
		motor4_Realizepid = {14500,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,8000.0,-8000.0,40000.0,-40000.0};//小车朝向0度的PID


		
		

/************************************************************************
 * @name:  PID_Realize
 * @brief: 位置式PID计算
 * @param  PID的参数，当前的值，目标值
 * @return PID计算的输出值
*************************************************************************/
float PID_Realize(PID* pid,float now_value, float Target_value)
{
		

    pid->err_current = now_value - Target_value;//计算误差

    pid->i_out += pid->Ki*pid->err_current;//误差项积分 
    pid->i_out = (pid->i_out > pid->i_max)?pid->i_max:
                  ((pid->i_out < pid->i_min)?pid->i_min:pid ->i_out);//积分限幅
    
    pid->pid_out = (pid->Kp*pid->err_current)//比例项
                    +(pid->Kd*(pid->err_current - pid->err_last))//微分项
                    +pid->i_out;//积分项    
    pid->pid_out = pid->pid_out > pid->pid_max?pid->pid_max:
                    ((pid->pid_out < pid->pid_min)?pid->pid_min:pid ->pid_out);//pid限幅
    
    pid->err_last = pid->err_current;//记录误差
    
    return pid->pid_out;
   
}

/************************************************************************
 * @name:  PID_Increase
 * @brief: 增量式PID计算
 * @param  PID的参数，当前的值，目标值
 * @return PID计算的输出值
*************************************************************************/
float PID_Increase(PID* pid,float now_value,float Target_value)
{

    pid->err_current = now_value - Target_value;//计算误差
    pid->pid_out += (pid->Kd*(pid->err_current - pid->err_last))//比例项
                    +(pid->Ki*(pid->err_current - 2*pid->err_last + pid->err_previous))//微分项
                    +pid->Kp*pid->err_current;//积分项    
    pid->pid_out = (pid->pid_out > pid->pid_max)?pid->pid_max:
                    ((pid->pid_out < pid->pid_min)?pid->pid_min:pid ->pid_out);//pid限幅
    
    pid->err_previous = pid->err_last;//误差记录
    pid->err_last = pid->err_current;//误差记录
    
    return pid->pid_out;

}
