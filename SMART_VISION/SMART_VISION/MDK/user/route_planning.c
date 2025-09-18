/*******************************************

路径规划方面程序

*******************************************/
#include "route_planning.h"

uint8_t memory = 0;                     //记录找到的最近点是第几个点
int8_t now_x = 1;                  		//当前小车所在的位置X坐标
int8_t now_y = 0;                  		//当前小车所在的位置Y坐标
int8_t next_x = 1;                  		//小车下一个的位置X坐标
int8_t next_y = 0;
int8 goal_x = 0;
int8 goal_y = 0;
/*******************************************************************************
* @name count_distance(uint8_t (*p)[2], uint8_t n_x, uint8_t n_y)
* @brief 路径规划，找到下一个需要去的目标点
* @param float (*p)[2] 存所有目标点的数组
* @param float n_x  当前的x坐标位置
* @param float n_y  当前的y坐标位置
* @return 到最近点的距离
********************************************************************************/
void count_distance(uint8_t (*p)[2], int8_t n_x, int8_t n_y){
	float distance = 0.0;
	float temp_distance = 50.0;
	int8 x = 0;
	int8 y = 0;
	//遍历点位数组，找到当前最近的点位
	for (int i = 0; i < total_coordinate; i++){
		distance = sqrt(((float)n_x - (float)(*p)[0]) * ((float)n_x - (float)(*p)[0]) + ((float)n_y - (float)(*p)[1]) * ((float)n_y - (float)(*p)[1]));  //计算距离
		if (distance <= temp_distance){		
			temp_distance = distance;
			goal_x = x = (*p)[0];
			goal_y = y = (*p)[1];
			memory = i;
		}
		p++;
	}
	next_x = x;
//	if(y >= 3)
		next_y = y - 2;   //去目标点位的下一面两个点位	      
//	else
//		next_y = y - 1;		//去目标点位的下一面一个点位	
	
	
	for(int j = memory; j < total_coordinate-1; j++) {
		end_result[j][0] = end_result[j + 1][0];
		end_result[j][1] = end_result[j + 1][1];
	}
	total_coordinate--;
}


/*******************************************************************************
* @name 	deal_mistake_coordinate
* @brief 	避免找错点位
* @param float (*p)[2] 存所有目标点的数组  nowx/nowy  当前的位置   goalx/goaly  本来的目标点位
* @return 确定寻找错误之后返回1
********************************************************************************/
void deal_mistake_coordinate(uint8_t (*p)[2],int8 nowx,int8 nowy,int8_t *goalx,int8_t *goaly){
	uint8 mistake_flag = 0;
	int8 x = 0;
	int8 y = 0;
	//计算与原本目标点的距离
	float distance_goal = sqrt(((float)nowx - (float)(*goalx)) * ((float)nowx - (float)(*goalx)) + ((float)nowy - (float)(*goaly + 1)) * ((float)nowy - (float)(*goaly + 1)));  
	//遍历数组，寻找比原本点距离更近的点，若有，则判断为找错点位。
	for (int i = 0; i < total_coordinate; i++){
		float distance_coor = sqrt(((float)nowx - (float)(*p)[0]) * ((float)nowx - (float)(*p)[0]) + ((float)nowy - (float)(*p)[1]) * ((float)nowy - (float)(*p)[1]));
		if(distance_coor < distance_goal){
			x = (*p)[0];
			y = (*p)[1];
			mistake_flag = 1;
		}	
		p++;		
	}
	//找错点之后，将没有找到的点归入点位数组
	if(mistake_flag == 1){
		end_result[total_coordinate][0] = *goalx;
		end_result[total_coordinate][1] = *goaly + 1;
		total_coordinate++;
		*goalx = x;
		*goaly = y - 1;
	}
	//更新当前的目标点坐标
}







