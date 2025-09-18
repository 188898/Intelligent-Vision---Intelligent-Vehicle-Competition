/************************************************************************************************************************
* 智能视觉组
*@file     		motor_control
*@brief      电机的相关控制
*
*************************************************************************************************************************/


#include "headfile.h"
#include "motor_control.h"



MOTOR motor = {0,0,0,0};   //四个电机的占空比设置值   0~50000
MODEL  back	 = {1,1,1,1},     //前进
			 forward      = {0,0,0,0},		  //后退
			 left     = {0,1,1,0},     //右平移
		 	 right      = {1,0,0,1},		  //左平移
			 turn_left= {1,0,1,0},     //原地右转
			 turn_right = {0,1,0,1},     //原地左转
			 circle_right= {1,0,0,1},
			 circle_left= {0,1,1,0};
/******************************************************************************************************************
 * @name:  motor_init
 * @brief: 电机pwm的初始化
 * @param  void
 * @return void
 ******************************************************************************************************************/
void motor_init()
{
	pwm_init(PWM1_MODULE3_CHA_D0,17*1000,0);
	pwm_init(PWM2_MODULE3_CHA_D2,17*1000,0);
	
	pwm_init(PWM1_MODULE3_CHB_D1,17*1000,0);
	pwm_init(PWM2_MODULE3_CHB_D3,17*1000,0);
	
	pwm_init(PWM1_MODULE0_CHA_D12,17*1000,0);
	pwm_init(PWM1_MODULE1_CHA_D14,17*1000,0);
	
	pwm_init(PWM1_MODULE0_CHB_D13,17*1000,0);
	pwm_init(PWM1_MODULE1_CHB_D15,17*1000,0);
}


/******************************************************************************************************************
 * @name:  motor_ctrl
 * @brief: 电机控制函数
 * @param  电机的运行模式
 * @return void
 ******************************************************************************************************************/
void motor_ctrl(MODEL *model)
{
			
				
				
				pwm_duty(PWM1_MODULE0_CHA_D12,motor.motor3*model->motor3);
				pwm_duty(PWM1_MODULE1_CHA_D14,motor.motor3*!model->motor3);
				
				pwm_duty(PWM1_MODULE0_CHB_D13,motor.motor4*model->motor4);
				pwm_duty(PWM1_MODULE1_CHB_D15,motor.motor4*!model->motor4);		

				pwm_duty(PWM1_MODULE3_CHB_D1,motor.motor2*model->motor2);
				pwm_duty(PWM2_MODULE3_CHB_D3,motor.motor2*!model->motor2);
	
				pwm_duty(PWM1_MODULE3_CHA_D0,motor.motor1*model->motor1);
				pwm_duty(PWM2_MODULE3_CHA_D2,motor.motor1*!model->motor1);
}



/******************************************************************************************************************
 * @name:  motor_stop
 * @brief: 电机停止函数
 * @param  void
 * @return void
 ******************************************************************************************************************/
void motor_stop(void){

				motor.motor1 = motor.motor2= motor.motor3 = motor.motor4 = 0;
				pwm_duty(PWM1_MODULE3_CHA_D0,0);
				pwm_duty(PWM2_MODULE3_CHA_D2,0);
					
				pwm_duty(PWM1_MODULE3_CHB_D1,0);
				pwm_duty(PWM2_MODULE3_CHB_D3,0);
	
				pwm_duty(PWM1_MODULE0_CHA_D12,0);
				pwm_duty(PWM1_MODULE1_CHA_D14,0);
				
				pwm_duty(PWM1_MODULE0_CHB_D13,0);
				pwm_duty(PWM1_MODULE1_CHB_D15,0);				

}


/******************************************************************************************************************
 * @name:  motor_control
 * @brief: 电机控制函数
 * @param  void
 * @return void
 ******************************************************************************************************************/
void motor_control(void)
{
	
	if(flag_stop == 0){
			if(motor.motor3>0){
				pwm_duty(PWM1_MODULE0_CHA_D12,motor.motor3);
				pwm_duty(PWM1_MODULE1_CHA_D14,0);
			}
			else{
				pwm_duty(PWM1_MODULE0_CHA_D12,0);
				pwm_duty(PWM1_MODULE1_CHA_D14,-motor.motor3);
			
			}
		
			if(motor.motor4>0){
				pwm_duty(PWM1_MODULE0_CHB_D13,motor.motor4);
				pwm_duty(PWM1_MODULE1_CHB_D15,0);				
			}
			else{	
				pwm_duty(PWM1_MODULE0_CHB_D13,0);
				pwm_duty(PWM1_MODULE1_CHB_D15,-motor.motor4);			
				
			}
			
			if(motor.motor2>0){
				pwm_duty(PWM1_MODULE3_CHB_D1,motor.motor2);
				pwm_duty(PWM2_MODULE3_CHB_D3,0);
			}
			else{
				pwm_duty(PWM1_MODULE3_CHB_D1,0);
				pwm_duty(PWM2_MODULE3_CHB_D3,-motor.motor2);			
			}
			
	   if(motor.motor1>0){
				pwm_duty(PWM1_MODULE3_CHA_D0,motor.motor1);
				pwm_duty(PWM2_MODULE3_CHA_D2,0);
			}
			else{
				pwm_duty(PWM1_MODULE3_CHA_D0,0);
				pwm_duty(PWM2_MODULE3_CHA_D2,-motor.motor1);
			
			}
		}
	else{
		if(motor.motor3>0){
				pwm_duty(PWM1_MODULE0_CHA_D12,0);
				pwm_duty(PWM1_MODULE1_CHA_D14,0);
			}
			else{
				pwm_duty(PWM1_MODULE0_CHA_D12,0);
				pwm_duty(PWM1_MODULE1_CHA_D14,0);
			
			}
		
			if(motor.motor4>0){
				pwm_duty(PWM1_MODULE0_CHB_D13,0);
				pwm_duty(PWM1_MODULE1_CHB_D15,0);				
			}
			else{	
				pwm_duty(PWM1_MODULE0_CHB_D13,0);
				pwm_duty(PWM1_MODULE1_CHB_D15,0);			
				
			}
			
			if(motor.motor2>0){
				pwm_duty(PWM1_MODULE3_CHB_D1,0);
				pwm_duty(PWM2_MODULE3_CHB_D3,0);
			}
			else{
				pwm_duty(PWM1_MODULE3_CHB_D1,0);
				pwm_duty(PWM2_MODULE3_CHB_D3,0);			
			}
			
	   if(motor.motor1>0){
				pwm_duty(PWM1_MODULE3_CHA_D0,0);
				pwm_duty(PWM2_MODULE3_CHA_D2,0);
			}
			else{
				pwm_duty(PWM1_MODULE3_CHA_D0,0);
				pwm_duty(PWM2_MODULE3_CHA_D2,0);			
			}	
	}
		
									
}
  




