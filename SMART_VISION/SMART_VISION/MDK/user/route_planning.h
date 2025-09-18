#ifndef _ROUTE_PLANNING_H
#define _ROUTE_PLANNING_H


#include "headfile.h"

extern uint8_t memory;                      //记录找到的最近点是第几个点
extern int8_t now_x;                  				//当前下车所在的位置X坐标
extern int8_t now_y;                  				//当前下车所在的位置Y坐标点    
extern int8_t next_x;                  		  //小车下一个的位置X坐标
extern int8_t next_y;                  	  	//小车下一个位置Y坐标
extern int8 goal_x;
extern int8 goal_y;

void count_distance(uint8_t (*p)[2],int8_t n_x, int8_t n_y);
void deal_mistake_coordinate(uint8_t (*p)[2],int8 nowx,int8 nowy,int8_t *goalx,int8_t *goaly);

#endif
