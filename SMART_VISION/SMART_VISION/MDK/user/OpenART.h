#ifndef _OPENART_H_
#define _OPENART_H_

#include "headfile.h"

#define animal    1
#define fruit     2
#define vehicle   3

//动物
#define dog 			1
#define horse 		2
#define cat 			3
#define deer 			4
#define pig 			5
//水果
#define orange 		1
#define apple 		2
#define durian	  3
#define grape 		4
#define banana 		5
//交通工具
#define train 		1
#define ship 			2
#define plane 		3
#define car 			4
#define truck 		5

extern uint8_t data_art[255];
extern uint16_t coordinate_data[2];
extern uint8_t sort_goals_big;
extern uint8_t sort_goals_small;
extern uint8_t flag_sort;
extern uint8_t flag_recognition;
extern uint8_t flish_sort;
extern uint8_t sort_end[5][2];
extern int16_t art_x;
extern int16_t art_y;
extern int16_t art_k;
extern int16 record_K;
void WZL_deciphercoordinatedata(uint8_t art_data);
void send_openart(char flag_data);
void WZL_sort_data(uint8_t art_data);

#endif




