#ifndef _camera_h
#define _camera_h
#include "headfile.h"

#define image_w 188
#define image_h 120


#define midx_min 77 - 5   //纠正车身容许图像中心点的范围
#define midx_max 77 + 5 
#define midy_min 87 - 5
#define midy_max 87 + 5


typedef struct Side{

	uint8_t best_up;      //去暗边最合适的上边界
	uint8_t best_down;    //去暗边最合适的下边界
	uint8_t best_right;   //去暗边最合适的有边界
	uint8_t best_left;    //去暗边最合适的左边界
	
}SIDE;


typedef struct Square{

	uint8_t left_up_x;     //矩形框左上顶点坐标x
	uint8_t left_up_y;     //矩形框左上顶点坐标y
	uint8_t right_up_x;    //矩形框右上顶点坐标x
	uint8_t right_up_y;    //矩形框右上顶点坐标y
	uint8_t left_down_x;   //矩形框左下顶点坐标x
	uint8_t left_down_y;   //矩形框左下顶点坐标y
	uint8_t right_down_x;  //矩形框右下顶点坐标x
	uint8 right_down_y;  	 //矩形框右下顶点坐标y

}SQUARE;

typedef struct adjust{      //纠正车身时存图片上个角的坐标

	uint8_t mid_x;    
	uint8_t mid_y;    
	uint8_t right_x;    
	uint8_t right_y;    
	uint8_t left_x;    
	uint8_t left_y;    
	
}ADJUST;

typedef struct Mid{      		//纠正车身时存图片上个角的坐标

	float x;    
	float y;    	 
	float boundaryup_x;    
	float boundaryup_y;    	
	float boundaryleft_x;    
	float boundaryleft_y;
	
}MID;

extern uint8_t BinaryImg[image_h][image_w]; 
extern uint8_t use_img_w;
extern uint8_t use_img_h;
extern SQUARE square;
extern MID mid;
extern uint8_t UseImg[image_h][image_w];
extern uint8_t end_result[100][2]; 
extern float coordinate[100][3]; 
extern uint8_t total_coordinate;
extern uint8 image_finish_flag;
extern uint8_t flag_WZL_Mid_control;
extern int corners[40][3];
extern float boundary_y;
extern float boundaryup_y;
extern float boundaryfind;
extern float iamge_angle;
extern uint8 temp_th;
uint8 Get_OSTU (uint8_t (*Img)[image_w]);
void WZL_GetBinaryImage(uint8_t (*InImg)[image_w],uint8_t (*OutImg)[image_w],uint8_t Threshold);
void WZL_find_side_boundary(uint8_t (*InImg)[image_w]);
void WZL_GetUseImg(uint8_t (*InImg)[image_w]);
void WZL_show_useimage(uint8_t (*InImg)[image_w],uint8_t (*OutImg)[image_w]);
void WZL_Get_target_coordinate(uint8_t (*InImg)[image_w],float (*coordinate)[3]);
void WZL_sort(uint8 *num,uint8 leng);
void media_filter(uint8 (*image)[image_w],uint8 weight,uint8 hight);
void WZL_image(void);
//void WZL_mid_image(uint8_t (*InImg)[image_w]);
void WZL_beforehand_image(uint8_t (*InImg)[image_w]);
uint8_t WZL_Mid_White(uint8_t (*InImg)[image_w]);
void harris(uint8 (*image)[image_w],uint8 hight,uint8 weight,int thread,float k);
void harris_sort(int (*corner)[3],uint8 leng);
void sobel(uint8 (*image)[image_w],int (*Ixx)[image_w],int (*Iyy)[image_w],int (*Ixy)[image_w],uint8 weight,uint8 hight);
void gauss_filter(int (*image)[image_w],uint8 weight,uint8 hight);
void NMS(int (*corner)[3],int *num);
void check_image(void);
void sauvola(uint8_t (*image)[image_w], uint8_t (*BinaryImg)[image_w],float K);
void Two_Pass(uint8_t (*image)[image_w]);
void find_point(uint8 (*image)[128],uint8 kx,uint8 ky,uint8 kw,uint8 kh,uint8 theard);
uint8_t WZL_find_adjust_iamge(uint8_t (*InImg)[image_w]);

#endif


