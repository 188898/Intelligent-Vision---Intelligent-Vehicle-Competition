/********************************************************************************************


* NOTICE:   

contorol  和   control2  均为逻辑控制代码 但二者有区别，可以混用各自其中的个别程序。
control的控制逻辑是，在计算出目标点的位置角度和距离之后，依靠陀螺仪旋转一定的角度，然后运动到目
标位置。在途中全程需要陀螺仪的参与，会存在航向角数据漂移的现象。
control2的控制逻辑是充分利用麦轮的优势，车身总是朝向一个角度运动，利用给不同轮子不同PWM实现平移
或者朝某一角度运动。在这个文件中可以调用control中的求角度等函数，部分函数可以使用

************************************************************************************************/

#include "control2.h"




float x_dis = 0.0,y_dis = 0.0;
float data_Xacc = 0.0,data_Yacc = 0.0;
float X_acc = 0.0,Y_acc = 0.0;
float acc_Xdata[7] = {0};//存储陀螺仪X轴加速度的值
float acc_Ydata[7] = {0};//存储陀螺仪Y轴加速度的值
float lastx_V = 0.0;//上一时刻X轴的速度
float lasty_V = 0.0;//上一时刻Y轴的速度
float end_X = 0.0;
float end_Y = 0.0;
uint8 tranfer_midx 	=	77;
uint8 tranfer_midy 	=	87;


//float minimum_speed =	0.7;
//float max_speed = 1.5;
//float add_speed 		=	0.16;
//float reduce_speed 	=	0.16; 


//float minimum_speed =	0.7;
//float max_speed = 2.0;
//float add_speed 		=	0.2;      //2
//float reduce_speed 	=	0.2; 


//float minimum_speed =	0.7;
//float max_speed = 2.5;
//float add_speed 		=	0.2;      //2.5
//float reduce_speed 	=	0.12; 


//float minimum_speed =	0.7;
//float max_speed = 2.6;					//good
//float add_speed 		=	0.2;       //2.6
//float reduce_speed 	=	0.1; 


float minimum_speed =	0.7;				//OK
float max_speed = 2.8;
float add_speed 		=	0.32;				//2.8
float reduce_speed 	=	0.12; 


//float minimum_speed =	0.7;
//float max_speed = 3.0;
//float add_speed 		=	0.3;				//3.0
//float reduce_speed 	=	0.13; 


goal_speed motors_goal_speed = {0,0,0,0};

/***
 * 函数名：Mecannum_rotation
 * 返回参数：无
 * 输入参数：now_x/y:当前小车坐标  goal_x/y:目标坐标 goal_w_speed:自旋转角速度°/s goal_speed:运动速度m/s
 * 返回：每个轮胎的目标速度
 * 作用：控制mecannum小车移动
 ***/
void Mecannum_rotation(int now_x,int now_y,int goal_x,int goal_y,float now_w,float goal_w,float max_w_speed,float goal_speed)
{

		//转向角速度
		float goal_w_speed = 0.0;
		//相对于原点的偏移距离
		x_dis = goal_x*0.2;
		y_dis = goal_y*0.2;
		//角度偏差
		float error_w = goal_w - now_w;
    //计算x坐标差
    int error_x = goal_x - now_x;
    //计算y坐标差
    int error_y = goal_y - now_y;
    //存储角度，以免反复计算
    float ratio_sin = 0.0,ratio_cos = 0.0;
		float x0 = 0.0,x1 = 0.0;
		float y0 = 0.0,y1 = 0.0;
		//计算角速度
		if(fabs(now_w - goal_w) >= 4.5)
			goal_w_speed = -PID_Realize(&turn_pid,now_w,goal_w);
		else
			goal_w_speed = 0.0;
//        if(error_w < 2.0 && error_w > -2.0)  error_w = 0.0;
//        goal_w_speed = error_w*2;
//        if(goal_w_speed > max_w_speed)
//        {
//            goal_w_speed = max_w_speed;
//        }
//        else if(goal_w_speed < -max_w_speed)
//        {
//            goal_w_speed = -max_w_speed;
//        }
    //速度分解
    float x_speed = 0.0,y_speed = 0.0,w_speed = goal_w_speed*0.001745329;//25;
    
    if(error_x == 0 && error_y == 0) // 目标位置和当前位置相同的情况
    {
      x_speed = 0.0;
      y_speed = 0.0;
    }
    else
    {
        ratio_cos = error_x/sqrt(error_x*error_x + error_y*error_y);
        ratio_sin = error_y/sqrt(error_x*error_x + error_y*error_y);

        x_speed = goal_speed*ratio_cos;
        y_speed = goal_speed*ratio_sin;
      
    }
    
		x0 = x_speed*sin((-now_w)*0.01745329);
		x1 = x_speed*cos((-now_w)*0.01745329);

		y0 = y_speed*sin((90.0 - now_w)*0.01745329);
		y1 = y_speed*cos((90.0 - now_w)*0.01745329);
					
		x_speed = x1 + y1;
		y_speed = x0 + y0;
			
		motors_goal_speed.motor3_goal_speed = y_speed + x_speed - w_speed*1.89; //1.89
		motors_goal_speed.motor4_goal_speed = y_speed - x_speed + w_speed*1.89;
		motors_goal_speed.motor1_goal_speed = y_speed - x_speed - w_speed*1.89;
		motors_goal_speed.motor2_goal_speed = y_speed + x_speed + w_speed*1.89; 
		
//		encoder_v[0] = (int16)(motors_goal_speed.motor1_goal_speed*1000);
//		encoder_v[1] = (int16)(motors_goal_speed.motor2_goal_speed*1000);
//		encoder_v[2] = (int16)(motors_goal_speed.motor3_goal_speed*1000);
//		encoder_v[3] = (int16)(motors_goal_speed.motor4_goal_speed*1000);	
}


/*********
 * @name:  motor_control2(int target_left_up,int target_right_up)
 * @brief: 电机控制函数
 * @param  int target_left_up  左前轮的目标速度  int target_right_up 右前轮的目标速度
 * @return void
 ******/
void motor_control2(void)
{
	
	motor.motor1 = PID_Increase(&motor1_pid,motor1_v,motors_goal_speed.motor1_goal_speed);
	motor.motor2 = PID_Increase(&motor2_pid,motor2_v,motors_goal_speed.motor2_goal_speed);
	motor.motor3 = PID_Increase(&motor3_pid,motor3_v,motors_goal_speed.motor3_goal_speed);
	motor.motor4 = PID_Increase(&motor4_pid,motor4_v,motors_goal_speed.motor4_goal_speed);
	//电机差异进行补偿，电机的最低启动PWM值
	if(motor.motor1 > 0)
		motor.motor1 = motor.motor1 + 2490;
	else
		motor.motor1 = motor.motor1 - 2560;
	
	if(motor.motor2 > 0)
		motor.motor2 = motor.motor2 + 2590;
	else
		motor.motor2 = motor.motor2 - 2150;
	
	if(motor.motor3 > 0)
		motor.motor3 = motor.motor3 + 1870;
	else
		motor.motor3 = motor.motor3 - 2700;
	
	if(motor.motor4 > 0)
		motor.motor4 = motor.motor4 + 3000;
	else
		motor.motor4 = motor.motor4 - 2150;
	
	motor_control();
	
}


/******
* 函数名     WZL_stop_motor(void)
* 功能      电机运行在目标速度
* 参数      无
******/
void  WZL_arbitrarily_motor(uint8 falg_pid,float motor1,float motor2,float motor3,float motor4){

	if(falg_pid == 0){    //增量式PID
	motor.motor1 = PID_Increase(&motor1_pid,motor1_v,motor1);
	motor.motor2 = PID_Increase(&motor2_pid,motor2_v,motor2);
	motor.motor3 = PID_Increase(&motor3_pid,motor3_v,motor3);
	motor.motor4 = PID_Increase(&motor4_pid,motor4_v,motor4);	
	}
	else{                //位置式PID
	motor.motor1 = PID_Realize(&motor1_Realizepid,motor1_v,motor1);
	motor.motor2 = PID_Realize(&motor2_Realizepid,motor2_v,motor2);
	motor.motor3 = PID_Realize(&motor3_Realizepid,motor3_v,motor3);
	motor.motor4 = PID_Realize(&motor4_Realizepid,motor4_v,motor4);
	}		
	motor_control();	
}



/********
* 函数名  transport_mission(uint8_t sort_goal,uint8_t nowx,uint8_t nowy)
* 功能		搬运任务
* 参数 		识别到的种类   当前位置X  当前位置Y
* 
********/
void transport_mission(uint8_t sort_goal,uint8_t nowx,uint8_t nowy,uint8_t (*coordinate)[2]){

	
	if(sort_goal == animal){	
		next_x = -1;     //左边外界
		next_y = nowy;
	}

	else if(sort_goal == fruit){
		next_x = 28;     //右边外界
		next_y = nowy;
	}
	else if(sort_goal == vehicle){
		next_x = nowx;   //上边外界
		next_y = 21;	
	}	
}


/********
* 函数名  avoid_coordinate(uint8_t (*coordinate)[2])
* 功能		运动过程中避开点位
* 参数 		flag_avoid  避点的操作 0 -- 避点 1 -- 回归原始点   
* 
********/
uint8 flag_coordinate_location = 0;  //11--目标在一象限 01 --第二象限  00--第三象限  10--第四象限
void avoid_coordinate(uint8 flag_avoid){
			
	if(flag_avoid == 0){
		//左下方
		if(Y >= next_y && X > next_x){   
			flag_coordinate_location = 10;   	
			 next_x += 1;	
		}
		//右下方
		else if(Y >= next_y && X < next_x){  
			flag_coordinate_location = 11; 
			next_x -= 1;	
		}		
		//Y轴负半轴
		else if(Y > next_y && X == next_x){       
			flag_coordinate_location = 4;
			next_x += 2;			
		}		
	}
	else{
		if(flag_coordinate_location != 0){
			if(flag_coordinate_location	== 11)
				next_x += 1;
			else if(flag_coordinate_location == 10)
				next_x -= 1;
			else if(flag_coordinate_location == 4)
				next_x -= 2;							
		}
		flag_coordinate_location = 0;	  	    //避点标志
	}	
}
	
/********
* 函数名  transfer_avoid_coordinate(int now_x,int now_y,uint8_t (*coordinate)[2])
* 功能		搬运过程中避开点位
* 参数 		当前位置X  当前位置Y    剩余的目标点位    识别到的目标种类
* 
*******/
uint8 flag_tranfer = 0;
void transfer_avoid_coordinate(int nowx,int nowy,uint8_t (*coordinate)[2],uint8 goals_sort){

	if(flag_tranfer == 0){
		//标记避开点位的方式
		uint8 flag_avoid[3] = {0};
		//识别到的是动物种类
		if(goals_sort == animal){
			
			for(uint8 i = 0; i < total_coordinate;i++){
				if(coordinate[i][0] == nowx - 3){   //车的左下方有点
					if(nowy - 1 == coordinate[i][1])
						flag_avoid[0] = 1;
					if(nowy == coordinate[i][1])     //车的左边有点
						flag_avoid[1] = 1;
					if(nowy + 1 == coordinate[i][1])  //车的左上方有点
						flag_avoid[2] = 1;
				}	
			}				
			//避免避点操作上下界的范围
//			if(next_y <= 10){
					//车身的左下和正左有需要避开的点
				if((flag_avoid[0] == 1 && flag_avoid[1] == 0) || (flag_avoid[1] == 1 && flag_avoid[2] == 0)){
					temp_nexty = nowy + 2;
					temp_nextx = nowx - 2;
				}	
				//车身左上有需要避开的点位
				else if(flag_avoid[1] == 1 && flag_avoid[0] == 0){
					temp_nexty = nowy - 2;
					temp_nextx = nowx - 2;
				}
//			}
//			else{				
//				//车身的左下和正左有需要避开的点
//				if((flag_avoid[0] == 1 && flag_avoid[1] == 0) || (flag_avoid[1] == 1 && flag_avoid[0] == 0)){
//					temp_nexty = nowy - 2;
//					temp_nextx = nowx - 2;
//				}			
//				//车身左上有需要避开的点位				
//				else if(flag_avoid[1] == 1 && flag_avoid[2] == 0){
//					temp_nexty = nowy + 2;
//					temp_nextx = nowx - 2;
//				}		
//			}
		}
		//识别到的是水果
		else if(goals_sort == fruit){			
			for(uint8 i = 0; i < total_coordinate;i++){
				if(coordinate[i][0] == nowx + 3){   
					if(nowy - 1 == coordinate[i][1])
						flag_avoid[0] = 1;
					if(nowy == coordinate[i][1])    
						flag_avoid[1] = 1;
					if(nowy + 1 == coordinate[i][1])  
						flag_avoid[2] = 1;
				}	
			}					
			//当前在地图上半去，避免避点的时候操作最上界
//			if(next_y < 10){
				if((flag_avoid[0] == 1 && flag_avoid[1] == 0) || (flag_avoid[1] == 1 && flag_avoid[2] == 0)){
					temp_nexty = nowy + 2;
					temp_nextx = nowx + 2;		
				}			
				else if(flag_avoid[1] == 1 && flag_avoid[0] == 0){
					temp_nexty = nowy - 2;
					temp_nextx = nowx + 2;
				}
//			}
//			else{
//				if((flag_avoid[0] == 1 && flag_avoid[1] == 0) || (flag_avoid[1] == 1 && flag_avoid[0] == 0)){
//					temp_nexty = nowy - 2;
//					temp_nextx = nowx + 2;		
//				}				
//				else if(flag_avoid[1] == 1 && flag_avoid[2] == 0){
//					temp_nexty = nowy + 2;
//					temp_nextx = nowx + 2;
//				}			
//			}			
		}
		//识别到的交通工具

		 else if(goals_sort == vehicle){
			for(uint8 i = 0; i < total_coordinate;i++){
				if(coordinate[i][1] == nowy + 3){   
					if(nowx - 1 == coordinate[i][0])
						flag_avoid[0] = 1;					
					if(nowx == coordinate[i][0])     
						flag_avoid[1] = 1;
					if(nowx + 1 == coordinate[i][0])  
						flag_avoid[2] = 1;
				}			
			}
			//避免在避点的时候操作左右边界
			if(next_x > 15){
				if(flag_avoid[1] == 1){
					if(flag_avoid[0] == 0){
						temp_nextx = nowx - 2;
						temp_nexty = nowy + 2;
					}
					else{
						temp_nextx = nowx + 2;
						temp_nexty = nowy + 2;
					}
				}
			}
			else{
				if(flag_avoid[1] == 1){
					if(flag_avoid[2] == 0){
						temp_nextx = nowx + 2;
						temp_nexty = nowy + 2;
					}
					else{
						temp_nextx = nowx - 2;
						temp_nexty = nowy + 2;
					}
				}		
			}
		}
		if(flag_avoid[0] == 1||flag_avoid[1] == 1||flag_avoid[2] ==1){
				
			if(goals_sort == animal || goals_sort == fruit)
				next_y = temp_nexty;
			else if(goals_sort == vehicle)
				next_x = temp_nextx;		
			flag_tranfer = 1;	
			
		}
	}
}
	
/***********
* 函数名  avoid_deal
* 功能 		避点完成后的回归操作
* 参数 		goals_sort  识别到的目标种类   nowx/nowy  当前的坐标  temp_nowx/temp_nowy  避点的坐标
					0 -- 不需要标志   1 -- 需要标志
********/
uint8 avoid_deal(uint8 goals_sort,float nowx,float nowy,float temp_nowx,float temp_nowy){
	uint8 finish_avoid = 1;
	//搬运动物
	if(goals_sort == animal){
		if(nowx <= temp_nowx)
			finish_avoid = 0;
	}
	else if(goals_sort == fruit){
		if(nowx >= temp_nowx)
			finish_avoid = 0;
	}
	else if(goals_sort == vehicle){
		if(nowy >= temp_nowy)
			finish_avoid = 0;	
	}
	
	return finish_avoid;
}
	
	

	
/***************************************************
* 函数名  uint8_t int_to_char(uint8 flag_sign,unsigned char* arr, unsigned char arr_size, int16 *num, unsigned char num_size)
* 功能 		uint8_t 转换成 字符串
* 参数 		数据前是否有标志"A、B..."  发送的数组  发送的数组长度  存储数据的数组（可以多个数据）  存储数组的长度
					0 -- 不需要标志   1 -- 需要标志
**************************************************/
void int_to_char(uint8 flag_sign,unsigned char* arr, unsigned char arr_size, int* num, unsigned char num_size)
{
	
	if (arr_size <= 0)
		return;
	uint8 temp = 0;
	uint8 y = 0;
	uint8 flag_s = 65;
	uint8 flag_sy = 0;
	for (int x = 0; x < num_size; x++) {
		int i = 0;
		int base = 1;

		int temp_num = *(num + y);	
		if(temp_num < 0){
			flag_sy = 1;		
			temp_num = -temp_num;
		}
		
		while (temp_num / base >= 10)
			base *= 10;
		if(flag_sign == 1){
			*(arr + temp) = flag_s++;
			temp++;
			*(arr + temp) = '=';
			temp++;
		}
		if(flag_sy == 1){
			*(arr + temp) = '-';
			temp++;	
			flag_sy = 0;
		}
		for (; i < arr_size && base != 0; i++) {
			*(arr + temp) = temp_num / base + '0';
			temp_num %= base;
			base /= 10;
			temp++;
		}
		*(arr + temp) = ',';
		temp++;
		y++;
	}
	*(arr + temp) = '\r';
	temp++;
	*(arr + temp) = '\n';
	
}


/***************************************************
* 函数名 turn_target()
* 功能 让车转向目标角度
* 参数 float target_angle(通过计算得到的当前小车需要旋转的角度)
**************************************************/
void  WZL_turn_target(float target_angle){

		motor.motor1 = abs(PID_Increase(&turn2_pid,eulerAngle.yaw, target_angle));
		motor.motor4 = motor.motor3 = motor.motor2 = motor.motor1 ;
	
	  if(target_angle > 170 || target_angle < -170){
			if(eulerAngle.yaw < 0)
		 eulerAngle.yaw = 360 + eulerAngle.yaw;	
		}
	
		if(eulerAngle.yaw>target_angle)				
			motor_ctrl(&turn_right);		
		else
			motor_ctrl(&turn_left);
}

/******
* 函数名 count_time()
* 功能 计时(在显示器上面显示)

*******/
uint8 time[7] = {0};
void count_time(void){

			time[6]++;
			if(time[6] == ':'){
				time[5]++; time[6] = '0';
			}
			if(time[5] == ':'){
				time[4]++; time[5] = '0';
			}
			if(time[4] == ':'){
				time[2]++; time[4] = '0';
			}
			if(time[2] == ':'){
				time[1]++; time[2] = '0';
			}
			if(time[1] == ':'){
				time[0]++; time[1] = '0';
			}
}



/***************************************************
* 函数名 			WZL_Mid_control()
* 功能 			纠正车的位置，使得图片位于视野正中心
**************************************************/
void WZL_Mid_control(void){	
			
	//x轴方向距离中心的偏差
	int8 ex_x = mid.x - tranfer_midx;
	//y轴方向距离中心的偏差
	int8 ex_y = mid.y - tranfer_midy;
	float V_x = 0.0;
	float V_y = 0.0;
	//X轴方向PID计算
	V_x = (float)fabs(PID_Realize(&adjust_mid_x_pid,ex_x,0));
	//Y轴方向PID计算
	V_y = (float)fabs(PID_Realize(&adjust_mid_y_pid,ex_y,0));
	
	if(abs(ex_y) > abs(ex_x) && abs(ex_y) > 5){
		
		if(ex_y > 0)
			WZL_arbitrarily_motor(1,-V_y,V_y,V_y,-V_y);
		else
			WZL_arbitrarily_motor(1,V_y,-V_y,-V_y,V_y);		
	}
	else if(abs(ex_x) > abs(ex_y)&&abs(ex_x) > 5){	
		
		if(ex_x > 0)
			WZL_arbitrarily_motor(1,-V_x,-V_x,-V_x,-V_x);
		else 
			WZL_arbitrarily_motor(1,V_x,V_x,V_x,V_x);
	}
	else
		WZL_arbitrarily_motor(1,0.0,0.0,0.0,0.0);
	
}

/*********
* 函数名    steeringengine_control
* 功能      在搬运的时候对舵机的控制
* 输入      transfer  搬运的操作   1 --- 进行拾取搬运操作   0 --- 到位置放下操作
*输出       void
*********/
void steeringengine_control(uint8 transfer){

if(transfer == 1){
		//舵机放下进行拾取
		gpio_set(B10,1);
		pwm_duty(SERVOMOTOR_PIN,duty_down);
		//进行延时，确保电磁铁拾取到目标
		systick_delay_ms(500);
		//抬去舵机臂
		pwm_duty(SERVOMOTOR_PIN,duty_mid);
		//延时过程
		systick_delay_ms(20);
	}
	else{
		//舵机臂放下
		
		pwm_duty(SERVOMOTOR_PIN,duty_down);		
		systick_delay_ms(100);
		gpio_set(B10,0);
		systick_delay_ms(300);
		
		pwm_duty(SERVOMOTOR_PIN,duty_up);
		systick_delay_ms(20);

	}

}


/*********
* 函数名    sliding_average_filter
* 功能      对陀螺仪的加速度值进行滑动窗口滤波，并计算出位移
* 输入      accX_data  陀螺仪X轴的加速度值   accY_data 陀螺仪Y轴的加速度值
* 输出       void
*********/
float first_accx = 0.0;
float first_accy = 0.0;
float last_accx = 0.0;
float last_accy = 0.0;
void sliding_average_filter(float accX_data,float accY_data){

	if((fabs(first_accx - accX_data) > 0.008 || fabs(first_accy - accY_data) > 0.008)){
		//X轴方向加速度均值
		float temp_X_acc = (accX_data + acc_Xdata[0] + acc_Xdata[1] + acc_Xdata[2] + acc_Xdata[3] + acc_Xdata[4] + acc_Xdata[5] + acc_Xdata[6])/8;
		//X轴方向加速度均值
		float temp_Y_acc = (accY_data + acc_Ydata[0] + acc_Ydata[1] + acc_Ydata[2] + acc_Ydata[3] + acc_Ydata[4] + acc_Ydata[5] + acc_Ydata[6])/8;
		//计算这一时刻X轴的速度
		float nowx_V = lastx_V + temp_X_acc*T_acc;
		//计算这一时刻Y轴的速度
		float nowy_V = lasty_V + temp_Y_acc*T_acc;
		//X轴方向位移
		X_acc = lastx_V*T_acc + (0.5)*temp_X_acc*(T_acc*T_acc);
		//Y轴方向位移
		Y_acc = lasty_V*T_acc + (0.5)*temp_Y_acc*(T_acc*T_acc);
		//窗口滑动
		for(uint8 i = 1; i < 7;i++){	
			acc_Xdata[i] = acc_Xdata[i-1];
			acc_Ydata[i] = acc_Ydata[i-1];
		}
		//将当前X/Y轴加速度赋值给第一位
		acc_Xdata[0] = accX_data;
		acc_Ydata[0] = accY_data;
		lastx_V = nowx_V;
		lasty_V = nowy_V;
		last_accx = accX_data;
		last_accy = accY_data;
	}
}

/*********
* 函数名    Kalman_coalesce
* 功能      卡尔曼数据融合
* 输入      encoder_X/encoder_Y  编码器计算出来的位移距离   imu_X/imu_Y 陀螺仪计算出来的位移距离
* 输出       void
*********/
float en_X[7] = {0.0};
float en_Y[7] = {0.0};
float imu_X[7] = {0.0};
float imu_Y[7] = {0.0};
void Kalman_coalesce(float encoderX,float encoderY,float imuX,float imuY){
	//滤波计算均值
	float temp_enX = (encoderX + en_X[0] + en_X[1] + en_X[2] + en_X[3] + en_X[4] + en_X[5] + en_X[6])/8;
	float temp_enY = (encoderY + en_Y[0] + en_Y[1] + en_Y[2] + en_Y[3] + en_Y[4] + en_Y[5] + en_Y[6])/8;
	float temp_imuX = (imuX + imu_X[0] + imu_X[1] + imu_X[2] + imu_X[3] + imu_X[4] + imu_X[5] + imu_X[6])/8;
	float temp_imuY = (imuY + imu_Y[0] + imu_Y[1] + imu_Y[2] + imu_Y[3] + imu_Y[4] + imu_Y[5] + imu_Y[6])/8;
	
	for(uint8 i = 1; i < 7;i++){	
		en_X[i] = en_X[i-1];
		en_Y[i] = en_Y[i-1];
		imu_X[i] = imu_X[i-1];
		imu_Y[i] = imu_Y	[i-1];
	}
	en_X[0] = encoderX;
	en_Y[0] = encoderY;
	imu_X[0] = imuX;
	imu_Y[0] = imuY;

	float enX_s = 0.0;
	float enY_s = 0.0;
	float imuX_s = 0.0;
	float imuY_s = 0.0;
	//计算方差
	for(uint8 i = 0; i < 7 ; i++){
		enX_s += pow((en_X[i] - temp_enX),2);
		enY_s += pow((en_Y[i] - temp_enY),2);
		imuX_s += pow((imu_X[i] - temp_imuX),2);
		imuY_s += pow((imu_Y[i] - temp_imuY),2);
	}
	
	enX_s  /= 8;
	enY_s  /= 8;
	imuX_s /= 8;
	imuY_s /= 8;
	//卡尔曼增益
	float K_X =  enX_s/(enX_s + imuX_s);
	float K_Y =  enY_s/(enY_s + imuY_s);
	
	end_X += encoderX + K_X*(imuX - encoderX);
	end_Y += encoderY + K_Y*(imuY - encoderY);
	
}


/*********
* 函数名    reach_boundary
* 功能      搬运到边界的判断条件
* 输入      sort_goals   识别到的目标种类  nextx/nexty 目标坐标
* 输出       void
*********/
uint8 reach_boundary(uint8 sort_goals,int8 nextx,int8 nexty){
	
	//到达边界后返回1
	uint8 reach_deal = 0;
	//识别到的是动物
	if(sort_goals == animal){
		//到达左边界
		if(X == nextx && Y == nexty)
			reach_deal = 1;
	}
	//识别到的是水果
	else if(sort_goals == fruit){
		//到达有边界
		if(X == nextx && Y == nexty)
			reach_deal = 1;
	}
	//识别到的是交通工具
	else if(sort_goals == vehicle){
		//到达上边界
		if(Y == next_y && X == nextx)
			reach_deal = 1;
	}
	
	return reach_deal;

}


/*********
* 函数名    adjust_find_image
* 功能      在寻找图片时的纠正，不同阶段纠正位置不同
* 输入      adjust_stage   纠正的阶段  temp_x/temp_y  纠正更新坐标
* 输出       void
*********/
void adjust_find_image(int8 adjust_stage){

	if(adjust_stage == 0)
		temp_nextx = next_y + 1;			
	else if(adjust_stage == 1 && Y >= 3)			//往下走一格
			temp_nexty = next_y - 3;									
	else if((adjust_stage == 2 || adjust_stage == 12 || adjust_stage == 22)&& X <= 23){ 		//往右走一格
			temp_nextx = next_x + 1;
	}	
	else if((adjust_stage == 3 || adjust_stage == 13 || adjust_stage == 23)&& X >= 3){   //往左走一格
			temp_nextx = next_x - 2;
	}
	else if((adjust_stage == 4 || adjust_stage == 14 || adjust_stage == 24)){ 				//往回位置
			temp_nextx = next_x; 
	}	
	else if(adjust_stage == 5  && Y <= 18)					//往上走一格
			temp_nexty = next_y;
	else if(adjust_stage == 15 && Y <= 18)
		temp_nexty = next_y + 1;

}


///*********
//* 函数名    Go_back
//* 功能      回到车库
//* 输入      end_sort   最后一次识别的种类（知道自己在地图的大概位置）left_midx  边界的信息
//* 输出       void
//*********/
//uint16 count_boun = 0;
//uint8 	find_boun = 0;
//void Go_back(uint8 left_midx){

//	if(find_boun == 1 && left_midx == 0){
//		count_boun++;	
//	}
//	
//	
//	if(count_boun < 120){
//		if(left_midx == 0 && find_boun == 0){
//			next_x = X - 1;
//			next_y = Y;
//		}
//		else{
//			find_boun = 1;
//	//		target_speed = 0.4;	
//	//		next_x = X;
//	//		next_y = Y - 1;
//			//计算左边界的偏差50比较合适
//			int8 ex_boundary = left_midx - 80;

//			if(abs(ex_boundary) > 20){
//				target_speed = 0.2;	
//				if(ex_boundary > 0){
//					next_x = X + 1;
//					next_y = Y;		
//				}			
//				else{
//					next_x = X - 1;
//					next_y = Y;
//				}			
//			}
//			//合适位置往后退
//			else{
//				target_speed = 0.6;	
//				next_x = X;
//				next_y = Y - 10;		
//			}		
//		}		
//	}
//	else{
//			next_x = X + 1;
//			next_y = Y;
//		}
//}
/*********
* 函数名    Go_back
* 功能      回到车库
* 输入      end_sort   最后一次识别的种类（知道自己在地图的大概位置）left_midx  边界的信息
* 输出       void
*********/
uint8 find_boun = 0;
uint8 recode_left_midx = 0;
void Go_back(uint8 left_midx){

	if(find_boun == 1){
		if(left_midx - 30 > 50)
			recode_left_midx++;
	}
	
	if(left_midx == 0 && find_boun == 0){
		target_speed = 0.3;
		next_x = X - 1;
		next_y = Y;
	}
	
	else{
		find_boun = 1;
		int8 ex_boundary = left_midx - 30;
		float V_y = 0.0;	
		V_y = (float)fabs(PID_Realize(&adjust_control_pid,ex_boundary,0));
		
		if(abs(ex_boundary) > 10){			
			if(ex_boundary > 0)
					WZL_arbitrarily_motor(1,-V_y,V_y,V_y,-V_y);
			else
				WZL_arbitrarily_motor(1,V_y,-V_y,-V_y,V_y);		
		}
		else{
				WZL_arbitrarily_motor(1,-0.6,-0.6,-0.6,-0.6);
		}
		
//		if(abs(ex_boundary) < 20){
//			
//			Sx = 0.1 * 0.2;                              	//更新X/Y轴方向总距离（更新实时的坐标）
//			Sy = 5 * 0.2;
//			X = (int)((Sx*100)/20);   		//实时X坐标更新16
//			Y = (int)(((Sy*100))/20); 				  //实时Y坐标更新 8
//			next_x = X + 1;
//			next_y = Y;	
//			find_boun = 2;
//		}			
	}
}

/*********
* 函数名    find_nextclosest
* 功能      找到最近的下一个点
* 输入      
* 输出       void
*********/
uint8 close_x = 0;
uint8 close_y = 0;
void find_nextclosest(uint8_t (*p)[2],uint8 nowx,uint8 nowy,uint8 *close_x,uint8 *close_y){

	float distance = 0.0;
	float temp_distance = 50.0;
	int8 x = 0;
	int8 y = 0;
	//遍历点位数组，找到当前最近的点位
	for (int i = 0; i < total_coordinate; i++){
		distance = sqrt(((float)nowx - (float)(*p)[0]) * ((float)nowx - (float)(*p)[0]) + ((float)nowy - (float)(*p)[1]) * ((float)nowy - (float)(*p)[1]));  //计算距离
		if (distance <= temp_distance){		
			temp_distance = distance;
			x = (*p)[0];
			y = (*p)[1];
		}
		p++;
	}
	*close_x = x;
	*close_y = y;
}



/*********
* 函数名    find_closest
* 功能      找到最近的搬运点
* 输入      
* 输出       void
*********/
void find_closest(uint8_t (*p)[2],uint8 sort,uint8 nowx,uint8 nowy){

	float distance = 0.0;
	float temp_distance = 50.0;
	int8 x = 0;
	int8 y = 0;
	//识别到动物
	if(sort == animal){	
		//计算下一个最近的点
		//find_nextclosest(p,-1,nowy,&close_x,&close_y);	
		for (int i = 0; i < total_coordinate; i++){
			distance = sqrt(((float)(-1) - (float)(*p)[0]) * ((float)(-1) - (float)(*p)[0]) + ((float)nowy - (float)(*p)[1]) * ((float)nowy - (float)(*p)[1]));  //计算距离
			if (distance <= temp_distance){		
				temp_distance = distance;
				close_x = x = (*p)[0];
				close_y = y = (*p)[1];
			}
			p++;
		}	
		next_y = (int)(nowy + (((float)close_y - nowy)/((float)close_x + nowx))*nowx);
		next_x = -1;
	}
	//识别到水果
	else if(sort == fruit){
		//计算下一个最近的点
		for (int i = 0; i < total_coordinate; i++){
			distance = sqrt(((float)(26) - (float)(*p)[0]) * ((float)(26) - (float)(*p)[0]) + ((float)nowy - (float)(*p)[1]) * ((float)nowy - (float)(*p)[1]));  //计算距离
			if (distance <= temp_distance){		
				temp_distance = distance;
				close_x = x = (*p)[0];
				close_y = y = (*p)[1];
			}
			p++;
		}
		next_y = (int)((nowy) + (((float)close_y - nowy)/((float)(close_x - 25) + (nowx - 25)))*(nowx - 25));
		next_x = 28;			
	}
	//识别到交通工具
	else if(sort == vehicle){
		//计算下一个最近的点
		for (int i = 0; i < total_coordinate; i++){
			distance = sqrt(((float)(nowx) - (float)(*p)[0]) * ((float)(nowx) - (float)(*p)[0]) + ((float)21 - (float)(*p)[1]) * ((float)21 - (float)(*p)[1]));  //计算距离
			if (distance <= temp_distance){		
				temp_distance = distance;
				close_x = x = (*p)[0];
				close_y = y = (*p)[1];
			}
			p++;
		}
		next_y = 21;
		next_x = (int)(nowx + (((float)close_x - nowx)/((float)(20 - close_y) + (20 - nowy)))*(20 - nowy));
	}	
}



double Pk_1 = 0.0;
double dimension_kalman(double encoder_Sw,double imu_Sw)
{
    double Q = 0.8; // 调
    double R = 0.2; // 调
    double P = 0.0;
    double K = 0.0;
    double Xk = 0.0;

    P = Pk_1 + Q;
    K = P/(P + R);

    Xk = encoder_Sw + K*(imu_Sw - encoder_Sw);
    Pk_1 = (1 - K)*P;
    return Xk;
}


uint8 transfer_deal(uint8 sort){

	uint8 result = 0;
	if(sort == animal){
		if(Sx <= -0.2 || X <= -1){
			result = 1;	
			X = (int)((Sx*100)/20);
		}			
	}
	else if(sort == fruit){
		if(Sx >= 5.6 || X >= 28){
			result = 1;	
			X = (int)((Sx*100)/20);
		}
	}
	else if(sort == vehicle){
		if(Sy >= 4.2 || Y >= 21){
			result = 1;	
			Y = (int)((Sy*1.05*100)/20);
		}	
	}
	if(result == 1)
	{
		next_x  = X ;
		next_y = Y ;
	
	}	
	return result;
}


