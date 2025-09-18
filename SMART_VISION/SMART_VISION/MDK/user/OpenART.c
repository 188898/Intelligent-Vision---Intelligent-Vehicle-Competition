/***********************************************************

该文件关于OpenART的程序，识别类别，识别Apriltag

***********************************************************/
#include "headfile.h"

uint8_t data_art[255] = {0};              		//用于存OpenART的数据
uint8_t sort_goals_big = 0;             			//用于标志识别到目标的种类（大类）（1--动物  2--水果  3--交通工具）
uint8_t sort_goals_small = 0;            			//用于标志识别到目标的种类（小类）
uint8_t flag_sort = 0;                   			//标志已经识别到目标（用程序中判断是否进行下一步）
uint16_t coordinate_data[2] = {0};      			//存储openart传输的矩形中心坐标
uint8 flag_recognition = 0 ;       						//表示是否在进行识别
//int16 record_K = 0;                          //记录当前的斜率
/***********************************
* @name    WZL_deciphercoordinatedata()
* @brief   解算从OpenART传输过来的数据（矩形的坐标）
* @param   uint8_t *original_date       OpenART传输过来的原始数据的存储地址

***********************************/
//uint8_t flaish = 0; 
//uint16_t data_right = 10;
//uint8_t count_x = 0;
//uint8_t count_y = 0;
//uint8_t count_k = 0;
//int16_t art_x = 0;
//int16_t art_y = 0;
//int16_t art_k = 0;
//uint8_t symbol = 0;
//void WZL_deciphercoordinatedata(uint8_t art_data){
//		
//	if(art_data == 'X'){           //判断帧头
//		art_x = art_y = art_k = 0;
//		count_x = 1;	
//	}
//	else if(art_data == 'Y'){           //判断帧头
//		if(symbol == 1){
//			art_x = -art_x;
//			symbol = 0;
//		}
//		count_y = 1;
//		count_x = 0;
//	
//	}
//	else if(art_data == 'K'){
//		if(symbol == 1){
//			art_y = -art_y;
//			symbol = 0;
//		}
//		count_k = 1;
//		count_y = 0;	
//	}
//	else if(art_data == '\r'){
//		if(symbol == 1){
//			art_k = -art_k;
//			symbol = 0;
//		}
//		count_k = 0;
//		flaish = 1;      //一次数据接收完成
//	}
//	
//	else if(count_x != 0){
//		if(art_data == '-')
//			symbol = 1;
//		else
//			art_x =  art_x*data_right + (art_data - '0');	
//	}
//	
//	else if(count_y != 0){
//		if(art_data == '-')
//			symbol = 1;		
//		else
//			art_y =  art_y*data_right + (art_data - '0');	
//		
//	}
//	
//	else if(count_k != 0){
//		if(art_data == '-')
//			symbol = 1;
//		else	
//			art_k =  art_k*data_right + (art_data - '0');
//	}	
//	else if(flaish == 1){	
//		flaish = 0;
//		record_K = art_k;
////		lcd_showint16(0,0,art_x);
////		lcd_showint16(0,1,art_y);
////		lcd_showint16(0,2,art_k);		

//	}

//}

/***********************************
* @name    send_openart(char flag_data)
* @brief   像OpenArt发送数据
* @param   char flag_data       发送的数据
（'O' -- 开灯     'C' -- 关灯    'S' -- 识别）
***********************************/

void send_openart(char flag_data){
	
	switch(flag_data){
	
		case 'O': uart_putchar(USART_4,'O'); break;   //开灯
	
		case 'C': uart_putchar(USART_4,'C'); break;   //关灯
		
		case 'K': uart_putchar(USART_4,'K'); break;   
		
		default : uart_putchar(USART_4,'S'); break;   //识别内容
		
	}
}

/***********************************
* @name    WZL_sort_data(void)
* @brief   接收OpenArt传输过来识别的种类信息，并进行处理判断

***********************************/	
uint8_t sort_end[5][2] = {0};       //存放识别到的目标信息
uint8_t sort_flag = 0;              //标记是否需要进行识别内容的判断
uint8_t sort0 = '0';                  //传输过来的前三个字母
uint8_t sort1 = '0';
uint8_t sort2 = '0';
uint8_t flish_sort = 0;             //判断是否获取完足够判断的信息
void WZL_sort_data(uint8_t art_data){
		
			if(art_data == '#'&&sort_flag==0)     //判断帧头
				sort_flag = 1;        //标志目前需要进行对识别内容的判断了
				
			else if(sort_flag == 1 && flish_sort <= 2){
				if(art_data == 'F'){                 //此时没有识别到目标
					sort_flag = 0;
					send_openart('S');    //再发送一次进行识别 					
				}
				else{
					switch(flish_sort){
						case 0: sort0 = art_data; flish_sort++; break;
						case 1: sort1 = art_data; flish_sort++; break;
						case 2: sort2 = art_data; flish_sort++; break;
						default: break;
					}			
				}
			}
				
			else if(sort_flag == 1 && flish_sort >= 3){
				
	//////////////////////////////动物///////////////////////////////
				if(sort0 == 'h'){
					sort_goals_big = animal;   //动物
					sort_goals_small = horse; //马
				}
				else if(sort0 == 'd'&&sort1 == 'o'){
					sort_goals_big = animal;   //动物
					sort_goals_small = dog; //狗
				}
				else if(sort0 == 'c'&&sort2 == 't'){
					sort_goals_big = animal;   //动物
					sort_goals_small = cat; //猫
				}
				else if(sort0 == 'd'&&sort1 == 'e'){
					sort_goals_big = animal;   //动物
					sort_goals_small = deer; //牛
				}
				else if(sort0 == 'p'&&sort1 == 'i'){
					sort_goals_big = animal;   //动物
					sort_goals_small = pig; //猪
				}
				
		/////////////////////////水果/////////////////////////
				if(sort0 == 'o'){
					sort_goals_big = fruit;   //水果
					sort_goals_small = orange; //橘子
				}
				else if( sort0 == 'a'){
					sort_goals_big = fruit;   //水果
					sort_goals_small = apple; //苹果
				}
				else if(sort0 == 'd'&&sort1 == 'u'){
					sort_goals_big = fruit;   //水果
					sort_goals_small = durian; //榴莲
				}
				else if(sort0 == 'g'){
					sort_goals_big = fruit;   //水果
					sort_goals_small = grape; //葡萄
				}
				else if(sort0 == 'b'){
					sort_goals_big = fruit;   //水果
					sort_goals_small = banana; //香蕉
				}
				
		/////////////////////////交通工具/////////////////////////
				if((sort0 == 't'&&sort2 == 'a')){
					sort_goals_big = vehicle;   //交通工具
					sort_goals_small = train; //火车
				}
				else if( sort0 == 's' ){
					sort_goals_big = vehicle;   //交通工具
					sort_goals_small = ship; //船
				}
				else if(sort0 == 'p'&&sort1 == 'l'){
					sort_goals_big = vehicle;   //交通工具
					sort_goals_small = plane; //飞机
				}
				else if(sort0 == 'c'&&sort2 == 'r'){
					sort_goals_big = vehicle;   //交通工具
					sort_goals_small = car; //轿车
				}
				else if(sort0 == 't'&&sort2 == 'u'){
					sort_goals_big = vehicle;   //交通工具
					sort_goals_small = truck; //大货车
				}
					
//				lcd_showint8(0,3,sort_goals_big);
//				lcd_showint8(0,4,sort_goals_small);
				flish_sort = 0;
				sort0 = sort1 = sort2 = '0';
				sort_flag = 0;		
				flag_recognition = 1;	 	        //进行识别的表示，必然输出最后识别到的结果				
		}	
}
	




