
/****************************
* 智能视觉组
*@file     	encoder
*@brief     编码器
*
****************************/
#include "headfile.h"

ENCODER en_data;

float motor1_v = 0.0;
float motor2_v = 0.0;
float motor3_v = 0.0;
float motor4_v = 0.0;
float Vx = 0.0; //车模x方向的速度
float Vy = 0.0; //车模y方向的速度
float Vw = 0.0; //车模自转速度 rad/s
float Sx = 0.2; //车模x轴走的距离
float Sy = 0.0; //车模y轴走的距离
float Sw = 0.0; //车模自转的角度
float last_Vx = 0.0;
float last_Vy = 0.0;
float last_Vw = 0.0;
float last_1 = 0.0;
float last_2 = 0.0;
float last_3 = 0.0;
float last_4 = 0.0;

/******************************************************************************************************************
 * @name:  Encoder_init
 * @brief: 编码器的初始化
 * @param  void
 * @return void
 ******************************************************************************************************************/
void Encoder_init(void)
{
    qtimer_quad_init(QTIMER_1,QTIMER1_TIMER0_C0,QTIMER1_TIMER1_C1);    
    qtimer_quad_init(QTIMER_1,QTIMER1_TIMER2_C2,QTIMER1_TIMER3_C24);    
    qtimer_quad_init(QTIMER_2,QTIMER2_TIMER0_C3,QTIMER2_TIMER3_C25);
    qtimer_quad_init(QTIMER_3,QTIMER3_TIMER2_B18,QTIMER3_TIMER3_B19);
}


/******************************************************************************************************************
 * @name:  Encoder_getdata
 * @brief: 编码器数值的获取
 * @param  void
 * @return void
 ******************************************************************************************************************/
void Encoder_getdata(void)
{
				float rx = 0.99; //x方向长度
				float ry = 0.09; //y方向长度
	
				float vx0 = 0.0,vx1 = 0.0,vy0 = 0.0,vy1 = 0.0,sw = 0.0;
	
				en_data.encoder1 = -qtimer_quad_get(QTIMER_1,QTIMER1_TIMER0_C0);
        en_data.encoder2 = qtimer_quad_get(QTIMER_1,QTIMER1_TIMER2_C2);
        en_data.encoder3 = -qtimer_quad_get(QTIMER_2,QTIMER2_TIMER0_C3);
        en_data.encoder4 = qtimer_quad_get(QTIMER_3,QTIMER3_TIMER2_B18);
    
        qtimer_quad_clear(QTIMER_1,QTIMER1_TIMER0_C0 );
        qtimer_quad_clear(QTIMER_1,QTIMER1_TIMER2_C2 );
        qtimer_quad_clear(QTIMER_2,QTIMER2_TIMER0_C3 );
        qtimer_quad_clear(QTIMER_3,QTIMER3_TIMER2_B18);
        
				motor1_v = ((((float)en_data.encoder1/1024)*3)/7)*0.19792034*200;  //每一秒走的距离  m/s
				motor2_v = ((((float)en_data.encoder2/1024)*3)/7)*0.19792034*200;
				motor3_v = ((((float)en_data.encoder3/1024)*3)/7)*0.19792034*200;
				motor4_v = ((((float)en_data.encoder4/1024)*3)/7)*0.19792034*200;
	
				motor1_v = (last_1 + motor1_v)/2;
				motor2_v = (last_2 + motor2_v)/2;
				motor3_v = (last_3 + motor3_v)/2;
				motor4_v = (last_4 + motor4_v)/2; 
				
				last_1 = motor1_v;
				last_2 = motor2_v;
				last_3 = motor3_v;
				last_4 = motor4_v; 
				
				Vx = (motor3_v - motor1_v + motor2_v - motor4_v)/4;   //速度
        Vy = (motor1_v + motor2_v + motor3_v + motor4_v)/4; 
//      Vw = ((motor3_v - motor2_v + motor1_v - motor4_v)/(4*1.75))*572.95779;
				Vw = ((-motor3_v + motor2_v - motor1_v + motor4_v)/(4*1.89))*572.95779;
				
					//滑动窗口滤波
//				Vx = (last_Vx + Vx)/2;
//				Vy = (last_Vy + Vy)/2;
				

//				last_Vx = Vx;
//				last_Vy = Vy; 
        Vw = 0.2*last_Vw + 0.8*Vw;
				last_Vw = Vw;				
				Sw += Vw*0.005;
				Sw = dimension_kalman(Sw,eulerAngle.yaw);
				if(Sw > 360.0 ) Sw = Sw - 360.0; 
        else if(Sw < -360.0) Sw = Sw + 360.0;

			  vx0 = Vx*sin((Sw)*0.01745329);
				vx1 = Vx*cos((Sw)*0.01745329);
				vy0 = Vy*sin((90.0 + Sw)*0.01745329);
				vy1 = Vy*cos((90.0 + Sw)*0.01745329);
					
				Vy = vy0 + vx0;
				Vx = vy1 + vx1;


      Vx = 0.05*last_Vx + 0.95*Vx;
      Vy = 0.05*last_Vy + 0.95*Vy;
                
				Sx += Vx*0.005;  //累计路程
				Sy += Vy*0.005;		
	
				
}


