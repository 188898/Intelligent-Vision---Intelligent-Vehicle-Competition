/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		main
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/

#include "headfile.h"

////////////////////////////////////////////初始化结束////////////////////////////////////////
uint8 art_rx_buffer;                          //串口4接收到的数据存储的地方
lpuart_transfer_t   art_receivexfer;
lpuart_handle_t     art_lpuartHandle;
uint8 art_uart_data;
uint8 art_uart_send;
uint8_t flag_finish = 100;                       //一个点的任务完成标志 0 表示在计算下一个点的位置和需要旋转的角度，1表示正在去往下一个，2表示到达进行识别任务，完成后计算下一个点               
int8 adjust_stage = 0;
int X = 0;                                         //实时的X坐标
int Y = 0;																				//实时的Y坐标
int temp_nextx = 1;                               //暂时的X坐标
int temp_nexty = 0;  															//暂时的Y坐标
float target_speed=0.6;                        //目标速度
int last_X = 0;                                  //上一时刻的X坐标
int last_Y = 0;																	//上一时刻的Y坐标
uint8 flag_finish2_stage = 0;
int num_now[5] = {0};      					//实时坐标以及下一个目标点的位置  
int encoder_v[8];             //编码器的值，以及目标速度
float recode_angle = 0.0;
float recode_opponentangle = 0;
uint16 time_fen = 0;
uint16 time_haomiao = 0;
int numm = 0;
uint8 send_shibiecount = 0;
uint8 msg[18] = {0};
uint8 flag_stop = 0;
/////////////// /////////////////////////////变量定义//////////////////////////////////////////	

//////////串口中断时处理的函数
void art_uart_deal(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    if(kStatus_LPUART_RxIdle == status)
    {             
				//输出大类和小类的信息
				WZL_sort_data(art_rx_buffer);           	//判断识别内容
//				WZL_deciphercoordinatedata(art_rx_buffer);//计算坐标和斜率
    }   
    handle->rxDataSize = art_receivexfer.dataSize;  //还原缓冲区长度
    handle->rxData = art_receivexfer.data;          //还原缓冲区地址
}

int main(void)
{
	DisableGlobalIRQ();
  board_init();                                 									//务必保留，本函数用于初始化MPU 时钟 调试串口
	systick_delay_ms(300);                        									//需要等待CR引脚控制其他电源上电之后再开始操作外设
	uart_init(USART_4, 115200, UART4_TX_C16, UART4_RX_C17);					//串口初始化，用于接收OpenART传输的数据
	uart_init (USART_8, 115200, UART8_TX_D16, UART8_RX_D17);           //无线设备初始化
	NVIC_SetPriority(LPUART8_IRQn,15);         											//设置串口中断优先级 范围0-15 越小优先级越高   
	uart_rx_irq(USART_4,1);
	art_receivexfer.dataSize = 1;
  art_receivexfer.data = &art_rx_buffer;
	uart_set_handle(USART_4, &art_lpuartHandle, art_uart_deal, NULL, 0, art_receivexfer.data, 1);
	gpio_init(B9, GPO, GPIO_HIGH, GPIO_PIN_CONFIG);	    						// 初始化引脚为推挽输出 默认高电平
	gpio_set(B9, GPIO_LOW);
	gpio_init(C26, GPI, 0, GPIO_PIN_CONFIG);   											//用于按键
	gpio_init(C27, GPI, 0, GPIO_PIN_CONFIG);   											//用于按键
	gpio_init(C4, GPI, 0, GPIO_PIN_CONFIG);   											//用于按键
	gpio_init(C31, GPI, 0, GPIO_PIN_CONFIG);   											//用于按键
	gpio_init(BEEP_PIN,GPO,0,GPIO_PIN_CONFIG);											//初始化蜂鸣器引脚
	gpio_interrupt_init(C31,LOW,GPIO_INT_CONFIG);										//C31中断
	gpio_interrupt_init(C26,LOW,GPIO_INT_CONFIG);//D0上升沿中断
	gpio_init(B10, GPO, 0, GPIO_PIN_CONFIG);                        //电磁铁引脚初始化	
	pwm_init(SERVOMOTOR_PIN,50,duty_up);	                          //舵机PWM初始化	
	lcd_init();
	motor_init();                   			  													//电机PWM的初始化
	Encoder_init();																									//编码器的初始化
	icm20602_init_spi();            																//陀螺仪的初始化 
	gyroOffsetInit();  																							//陀螺仪零漂初始化	
	mt9v03x_csi_init();           																 	//初始化摄像头
	pit_init();																											//初始化pit外设
	pit_interrupt_ms(PIT_CH0,5);  																	//初始化pit通道0 周期100ms
	NVIC_SetPriority(PIT_IRQn,1);
	pit_interrupt_ms(PIT_CH1,5);  																	//初始化pit通道0 周期1ms
	NVIC_SetPriority(PIT_IRQn,2);  																	//设置中断优先级 范围0-15 越小优先级越高 四路PIT共用一个PIT中断函数
	pit_interrupt_ms(PIT_CH2,300); 
	NVIC_SetPriority(PIT_IRQn,3);
	pit_interrupt_ms(PIT_CH3,1); 
	NVIC_SetPriority(PIT_IRQn,4);
		
		                 																
////////////////////////////////////////////初始化结束//////////////////////////////////////
//总中断最后开启    	
	EnableGlobalIRQ(0);

    while (1)
    {		
			
//			check_image();
			
			
			while(image_finish_flag == 0){   									//当获取的图像正确且完成目标点的获取任务之后跳出				
				for(uint8 i = 0 ; i < 100; i++){          			//清除存储点位的数组
					coordinate[i][0] = coordinate[i][1] = 0;			//不清除，在反复识别时可能会照成数组溢出
				}
				total_coordinate = 0;                     			//归零点位数
				WZL_image();                              			//点位图片处理
				lcd_showint8(0,3,total_coordinate);       			//屏幕显示点位的具体数量，便于判断
			}								
			if(image_finish_flag == 1&&flag_start==1){				//出库。正式出发的点位是(1,1)	
				//numm ++;
				next_x = 1;	                                 
				next_y = 3;	
				check_image();
				//lcd_showuint8(0,1,mid.boundaryup_x);
				target_speed = 0.15;	
				gpio_set(BEEP_PIN,1);			
				if(boundaryup_y != 0 && abs(boundaryup_y - 64) <= 5){                 //出库完成，清屏
					gpio_set(BEEP_PIN,0);
					Sx = 0.44;			
					//Sy = -0.175;
					Sy =(64.0/boundaryup_y)* (-0.175);
					X = (int)((Sx*100)/20);    		//实时X坐标更新16
					Y = (int)((Sy*100)/20); 				  //实时Y坐标更新 				
					lcd_clear(WHITE);
					temp_nextx = X;                    //暂存X/Y轴坐标
					temp_nexty = Y + 1;
					flag_finish = 99;		
					//进入第一阶段任务，
					image_finish_flag = 2;                        //标志更新，不再进入出库操作
				}				
			}
			
			if(flag_finish == 99){
				target_speed = 1.0;	
				temp_th = 0;
				next_x = temp_nextx;	                                 
				next_y = 1;				
				if(X == next_x && Y == next_y)
					flag_finish = 0;		
			}
			
			//目标点位计算更新
			if(flag_finish == 0&&flag_start==1){							//点位计算，找出当前最合适的目标点（最近的点）
				
				if(total_coordinate != 0 && total_coordinate != 50){	            				//判断所有点位是否寻找完成（完成后进入回库操作）
					count_distance(end_result,X,Y);      					//找到目前最近的近的点					
					avoid_coordinate(0);         									//避点操作（找点避点）
					sort_goals_big = 0;	                          //清楚识别的类别记录（在这里比较合适），入库时会使用，不要在每次任务结束后就归零（在无线串口，上位机使用时，在这里归零后显示才正确，不然会一直显示类别）
					sort_goals_small = 0;													//小类记录归零
					flag_finish = 1;                     					//进入下一任务
					gpio_set(BEEP_PIN,0);
				}
				//回归车库
				else{
					next_x = 1;
					next_y = 1;
					flag_tranfer = 0;
					if(abs(Y - next_y) <= 3&&abs(X - next_x) <= 3){		//接近时减速	
						if(target_speed>0.6)
							target_speed -= reduce_speed;		
					}
					lcd_showint8(0,1,flag_stop);
					if(Y <= 1 && X <= 1){										//到达位置后进行回库操作
						//lcd_showint16(0,2,numm++);
						target_speed = minimum_speed;	
						next_x = 1;
						next_y = -1;
						flag_finish = 7;							
					}						
				}		
			}	
			
			if(flag_finish == 7){
			lcd_showint16(0,2,numm++);
				if(fabs(Sy - 0.0) <= 0.058){
//				if(Y <= -1){										//到达位置后进行回库操作
						flag_stop = 1;			
						target_speed = 0.0;	
						next_x = X;
						next_y = Y;
						WZL_arbitrarily_motor(1,0.0,0.0,0.0,0.0);
						flag_start = 0;
						flag_finish = 8;
						lcd_showint8(0,4,flag_finish);
						break;
					}		
			}
			
			//距离目标点3个位置的时候开始减速，最低速度为0.6m/s
			if(flag_finish == 1&&(abs(Y - next_y) <= 4&&abs(X - next_x) <= 4)){			
					if(target_speed>minimum_speed)
							target_speed -= reduce_speed;		
			}
			 
			if(flag_finish == 1&&Y == next_y && X == next_x){			
					avoid_coordinate(1);   									//避开点位的操作后回到原始目标点位
					
					flag_finish = 2;												//进入点位纠正和识别任务
			}
			
			if(flag_finish == 2&&Y == next_y && X == next_x){
				next_y += 1;				
					temp_nextx = next_x;                    //暂存X/Y轴坐标
					temp_nexty = next_y;
					send_openart('K');
				flag_finish = 3;
			}																																	//进行寻找点位并进行识别搬运
			if(flag_finish == 3){                   													//点位运动	
																																				//获取总钻风的图像，用于纠正
				if(mt9v03x_csi_finish_flag && flag_finish2_stage <= 6){
					mt9v03x_csi_finish_flag = 0;					
					float th_s = Get_OSTU(mt9v03x_csi_image);	                 	 	//计算阈值			
					media_filter(mt9v03x_csi_image,MT9V03X_CSI_W,MT9V03X_CSI_H);	//中值滤波	
					WZL_GetBinaryImage(mt9v03x_csi_image, BinaryImg, th_s);				//对图像进行二值化处理
					WZL_Mid_White(BinaryImg);																			//图像中心判断（在图片寻找和边线判断时用到）
					Two_Pass(BinaryImg);                                 					//连通域算法
								
					if(flag_WZL_Mid_control == 1){																//当前图像中有图片存在
						finish3_flag = 1;																						//找到图片后不再进行周围找点操作																				
						if(mid.x >= midx_min&& mid.x <= midx_max&& mid.y >= midy_min&& mid.y <= midy_max)	 //图片处于中心可用范围												
							flag_finish2_stage++;						
					}						
					else if(finish3_flag ==0 || flag_WZL_Mid_control == 0){																		//当前图像中没有图片存在，进行周围找点操作			
							if(adjust_stage == 0)
								temp_nexty = next_y; //+ 1;			
							else if(adjust_stage == 1 && Y >= 3)																										//往下走一格
									temp_nexty = next_y - 3;									
							else if((adjust_stage == 2 || adjust_stage == 12 || adjust_stage == 22)&& X <= 23) 			//往右走一格
									temp_nextx = next_x + 1;								
							else if((adjust_stage == 3 || adjust_stage == 13 || adjust_stage == 23)&& X >= 3)   		//往左走一格
									temp_nextx = next_x - 2;							
							else if((adjust_stage == 4 || adjust_stage == 14 || adjust_stage == 24)) 								//往回位置
									temp_nextx = next_x; 								
							else if(adjust_stage == 5  && Y <= 18)																									//往上走一格
									temp_nexty = next_y;
							else if(adjust_stage == 15 && Y <= 18)          																				//往前走一个
								temp_nexty = next_y + 1;
							if(adjust_stage == 6)																																		//走一个位置在进行找点
								adjust_stage = 11;															
							else if(adjust_stage == 16)																															//走一个位置在进行找点
								adjust_stage = 21;															
							if(X == temp_nextx && Y == temp_nexty)    																							//到达位置后变换范围寻找													
									adjust_stage++;   																																	//纠正阶段变化							
					}
					
					if(flag_finish2_stage > 5){														//中心可用范围出现一定数量后判断为此时车处于可以是搬运位置
						WZL_arbitrarily_motor(1,0.0,0.0,0.0,0.0);         	//速度归零，避免移动
						target_speed = 0.0;								
						mid.x = tranfer_midx;                        
						mid.y = tranfer_midy;	
	
						WZL_find_adjust_iamge(BinaryImg);                  	//计算图片倾斜角度（用于补偿Sw）						
						send_openart('S');                              		//发送识别标志
						flag_recognition = 2;          											//中断中不断发送openart识别的任务标志，直到识别完成
						while(flag_recognition != 1){												//识别完成跳出循环
							gpio_set(BEEP_PIN,1);                           	//蜂鸣器响
						} 
						gpio_set(BEEP_PIN,0);									
						send_msg(USART_8, time_fen,time_haomiao, goal_x, goal_y-1, sort_goals_big,sort_goals_small);						
						steeringengine_control(1);                        	//控制舵机抓取目标
						Sx = goal_x * 0.2 + 0.1;                            //更新X/Y轴方向总距离（更新实时的坐标）
						Sy = (goal_y-1) * 0.2 - 0.07;
						X = (int)((Sx*100)/20);   													//实时X坐标更新16
						Y = (int)(((Sy*100))/20); 				  								//实时Y坐标更新 
//						if(iamge_angle != 90){
//							if(iamge_angle >= 45.0)
//								eulerAngle.yaw = iamge_angle - 90.0;
//							else
//								eulerAngle.yaw = iamge_angle;
//						}
										
						find_closest(end_result,sort_goals_big,X,Y);
						temp_nextx = next_x;                               	//暂存目标点位，用于避点
						temp_nexty = next_y;
						flag_finish = 4;                                   	//进入下一阶段
						target_speed = minimum_speed; 		
					}					
				}							
			}
			//减速（放在中断的没有反应，具体看看）
			if(flag_finish == 4&&(abs(Y - next_y) <= 4&&abs(X - next_x) <= 4)){			
					if(target_speed>minimum_speed)
							target_speed -= reduce_speed;							
			}				
			if(flag_finish == 4){              					//进行搬运	
				uint8 resu = transfer_deal(sort_goals_big);
				if(resu == 1){						//搬运到达位置
					steeringengine_control(0);             	//控制舵机放下目标					
					adjust_stage = 0;                      													
					target_speed = minimum_speed;						
					flag_recognition = 0;       					
					flag_WZL_Mid_control = 0;   					
          flag_finish2_stage = 0;		  				
					finish3_flag = 0;
					flag_finish = 0;					
				}
			}				
		}
		
		
		while(1){
			
				lcd_showint8(0,4,18);
				flag_stop = 1;
				target_speed = 0;
				motor.motor1 = motor.motor2 = motor.motor3 = motor.motor4 = 0;
				motor.motor1 = motor.motor2 = motor.motor3 = motor.motor4 = 0;
				flag_start = 0;
				flag_finish = 8;
				X = 0;
				Y = 0;
				next_x = 0;
				next_y = 0;
				motor.motor1 = motor.motor2 = motor.motor3 = motor.motor4 = 0;
				target_speed = 0;
		}	
		
		
		
}
//////////////////////////////////////////////正式程序结束//////////////////////////////////////////



				



			
	



