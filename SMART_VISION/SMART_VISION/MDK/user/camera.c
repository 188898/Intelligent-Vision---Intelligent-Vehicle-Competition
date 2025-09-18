/*********************************************************************************
* 智能视觉组
*@file       		camera
*@brief         总钻风摄像头识别A4纸坐标

图片：  ——————————>  X轴              InImg[image_h][image_w]   ——————————>  Y轴 
       |                                                       |
			 |                                                       |
			 |																											 |
       V  Y轴                                                  V  X轴                                                                 
                                                                 
                                                      
																																 


**********************************************************************************/
#include "headfile.h"

uint8_t BinaryImg[image_h][image_w];   					//二值化图
uint8_t UseImg[image_h][image_w];   						//最后的到的可用的图
float coordinate[100][3] = {0};  									//用来存目标点位的坐标信息 (*coordinate)[0]存x轴坐标，(*coordinate)[1]存y轴坐标
uint8_t end_result[100][2];
uint8_t total_coordinate = 0;
//uint8_t end_result[100][2] = {{14,18},{10,17},{5,16},{21,16},{17,14},{6,11},{18,10},{2,9},{11,9},{6,6},{21,4},{17,3}};
//uint8_t total_coordinate = 12;										//目标点的数量
//uint8_t end_result[100][2] = {{18,18},{23,18},{6,16},{10,13},{20,13},{5,11},{2,8},{21,9},{9,7},{12,4},{21,3},{7,2}};
//uint8_t total_coordinate = 12;										//目标点的数量
//uint8_t end_result[100][2] = {{2,8}};
//uint8_t total_coordinate = 1;										//目标点的数量
uint8_t use_img_w;  														//截取出来有用的矩形方框的宽
uint8_t use_img_h; 											 				//截取出来有用的矩形方框的高
uint8 image_finish_flag = 0;  									//对点位图片的获取处理完成（得到了目标坐标）
SQUARE square = {0,0,0,0,0,0,0,0};  						//记录A4中矩形边框的四个顶点
ADJUST adjust = {0,0,0,0,0,0};   								//记录纠正车身时找到目标图形的坐标
SIDE side = {0,120,188,0};                          //记录去暗边的边合适的值
MID mid = {0.0,0.0,0.0,0.0,0.0,0.0};
uint8 temp_th = 21;
//角点存储
int corners[40][3] = {-5};
float midy = 0.0;																		//暂存图片位置
float midx = 0.0;
float boundary_y = 0.0; 
float boundaryup_y = 0.0;                            //判断边界（用于回库）
float boundaryfind = 0.0;													//标记已经找到了边界
/*==================================================================
* 函数名:Get_OSTU (uint8(*Img)[image_w])
* 功能:获取灰度图像的阈值 （优化大津法）
* 输入: uint8(*Img)[image_w]   传入图像为8位灰度图
* 输出: 返回最佳阈值Threshold
* 用法:THRESHOLD = Get_OSTU(PICTURE_USE2);
* 修改记录:
===================================================================*/
uint8 Get_OSTU(uint8_t (*Img)[image_w])
{
    uint16_t i, j;
    uint32_t Amount = 0;
    uint32_t PixelBack = 0;
    uint32_t PixelshortegralBack = 0;
    uint32_t Pixelshortegral = 0;
    int32_t  PixelshortegralFore = 0;
    int32_t  PixelFore = 0;
    float OmegaBack, OmegaFore, MicroBack, MicroFore, SigmaB, Sigma; // 类间方差;
    int32_t MinValue, MaxValue;
    uint8_t Threshold = 0;
    uint16_t HistoGram[256];

    for (j = 0; j < 256; j++)
    {
        HistoGram[j] = 0; //初始化灰度直方图
    }

    for (j = 0; j < image_h; j++)
    {
        for (i = 0; i < image_w; i++)
        {
            HistoGram[(uint8)Img[j][i]]++; //统计灰度级中每个像素在整幅图像中的个数
        }
    }

    for (MinValue = 0; MinValue < 256 && HistoGram[MinValue] == 0; MinValue++)
    {
        ;//获取最小灰度的值
    }

    for (MaxValue = 255; MaxValue > MinValue && HistoGram[MinValue] == 0; MaxValue--)
    {
        ;//获取最大灰度的值
    }

    if (MaxValue == MinValue)
    {
        return ((uint8)MaxValue); // 图像中只有一个颜色
    }
    if (MinValue + 1 == MaxValue)
    {
        return ((uint8)MinValue);// 图像中只有二个颜色
    }

    for (j = (uint16)MinValue; j <= MaxValue; j++)
    {
        Amount += HistoGram[j];        //  像素总数
    }

    Pixelshortegral = 0;
    for (j = (uint16)MinValue; j <= MaxValue; j++)
    {
        Pixelshortegral += HistoGram[j] * j;        //灰度值总数
    }
    SigmaB = -1;
    for (j = (uint16)MinValue; j < MaxValue; j++)
    {
        PixelBack = PixelBack + HistoGram[j];     //前景像素点数
        PixelFore = Amount - PixelBack;           //背景像素点数
        OmegaBack = (float) PixelBack / Amount;   //前景像素百分比
        OmegaFore = (float) PixelFore / Amount;   //背景像素百分比
        PixelshortegralBack += HistoGram[j] * j;  //前景灰度值
        PixelshortegralFore = Pixelshortegral - PixelshortegralBack;  //背景灰度值
        MicroBack = (float) PixelshortegralBack / PixelBack;   //前景灰度百分比
        MicroFore = (float) PixelshortegralFore / PixelFore;   //背景灰度百分比
        Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore);   //计算类间方差
        if (Sigma > SigmaB)                    //遍历最大的类间方差g //找出最大类间方差以及对应的阈值
        {
            SigmaB = Sigma;
            Threshold = (uint8)j;
        }
    }
    return Threshold;                        //返回最佳阈值;
}


/*********************************************
* @name  GetBinaryImage
* @brief 图片的二值化
* @param  uint8_t (*InImg)[MT9V03X_W] 输入图像地址
* @param  uint8_t (*OutImg)[MT9V03X_W] 输出图像地址
* @param  uint8_t Threshold 图像阈值
*********************************************/
void WZL_GetBinaryImage(uint8_t (*InImg)[image_w], uint8_t (*OutImg)[image_w], uint8_t Threshold)
{
//		uint8 temp_Threshold = Threshold + 15;
//		for(int i = 0 ; i < image_h ; i++){
//			for(int j = 0 ; j < image_w ; j++){
//				
//				if((*InImg)[j] < Threshold) (*OutImg)[j] = BLACK;
//				else  (*OutImg)[j] = WHITE;			
//			}
//			InImg++;
//			OutImg++;
//		}	
			
	
	
    int16_t t_i16i, t_i16j;
    uint8_t TempTh;//横向阈值确认
    const int16_t Y_OFFSET = 0;                   /*横向阈值范围（未用）:实际传入原图像的高度*/
    const int16_t X_OFFSET = (int16_t)(image_w / 7); /*纵向阈值范围:实际传入原图像的宽度*/
    /*通常我们是在一个大小为188*120的图像上面截  范围:实际传入原图像的高度*/
    /*通常我们是在一个大小为188*120的图像上面截取我们所需要图像的大小*/
    /*Y_OFFSET 用来截取图像的,实际是在Y轴的偏移*/
    /*在摄像头高度为10cm的时候,我们通常采用110度的强抗反光镜头,图像大小裁剪为188*40的大小*/

    //图像分区阈值确认
    t_i16i = 0 + Y_OFFSET - 1;
    while ((++t_i16i) < (Y_OFFSET + image_h))
    {
        if(t_i16i<image_w/4)//正常
        {
            TempTh=Threshold+5;//15最大了
        }
        else
        {
            TempTh = Threshold;
        }
        /*纵向阈值确认*/
        t_i16j = image_w;
        while ((--t_i16j) > (image_w - X_OFFSET))//右
        {
            if (InImg[t_i16i][t_i16j] > (TempTh - temp_th)) //图像边缘会有暗边,所以这儿的-10是为了去除暗边,10效果还好.
                OutImg[t_i16i][t_i16j] = WHITE;
            else
                OutImg[t_i16i][t_i16j] = BLACK;
        }
        t_i16j++;
        while ((--t_i16j) > X_OFFSET)
        {
            if (InImg[t_i16i][t_i16j] > TempTh)//中间
                OutImg[t_i16i][t_i16j] = WHITE;
            else
                OutImg[t_i16i][t_i16j] = BLACK;
        }
        t_i16j++;
        while (--t_i16j)//左
        {
            if (InImg[t_i16i][t_i16j] > (TempTh - temp_th))
                OutImg[t_i16i][t_i16j] = WHITE;
            else
                OutImg[t_i16i][t_i16j] = BLACK;
        }
    }
}


/*********************************************
* @name  WZL_beforehand_image(uint8_t (*InImg)[image_w])
* @brief 对总钻风传回的图像进行预处理，避免周围的暗边对点位识别的影响
* @param  uint8_t (*InImg)[MT9V03X_W] 输入图像地址(这是二值化之后的图片)
*********************************************/
void WZL_beforehand_image(uint8_t (*InImg)[image_w]){

	uint8_t count_white = 0;
	uint8_t flag_w = 0;
	side.best_up = 0;
	side.best_down = 120;
	side.best_left = 0;
	side.best_right = 188;
	uint8_t first_w = 0;
	uint8_t last_j = 0;
	for(uint8_t i = 40; i < 100; i++){                      //寻找上边暗边的宽度
		for(uint8_t j = 0 ; j < 60 ; j++){
			if(InImg[j][i] == WHITE){
				for(uint8_t m = j ; m < j + 5; m++){
					for(uint8_t n = i ; n < i + 6; n++){
						if(InImg[m][n] == WHITE)count_white++;
					}
				}
				if(count_white >= 5){
					if(first_w == 0){ last_j = j;side.best_up = j;first_w = 1;}
					if(side.best_up < j && abs(j - last_j) < 5 && j - side.best_up < 5)
						side.best_up = j;
					if(j > 7)
						flag_w = side.best_up - 6;
					count_white = 0;
					last_j = j;
					break;
				}				
			}			
		}
	}	
	first_w = 0;
	last_j = 0;
	flag_w = 0;
	for(uint8_t i = 50; i < 80; i++){                           //寻找左边暗边的宽度
		for(uint8_t j = 0 ; j < 90 ; j++){
			if(InImg[i][j] == WHITE){
				for(uint8_t m = i ; m < i + 5; m++){
					for(uint8_t n = j ; n < j + 6; n++){
						if(InImg[m][n] == WHITE)count_white++;
					}
				}
				if(count_white >= 5){
					if(first_w == 0){ last_j = j;side.best_left = j;first_w = 1;}
					if(side.best_left < j && abs(j - last_j) < 5 && j - side.best_left < 5)
						side.best_left = j;
					if(j > 7)
						flag_w = side.best_left - 6;
					count_white = 0;
					last_j = j;
					break;
				}			
			}		
		}
	}
	first_w = 0;
	last_j = 0;
	flag_w = 0;
	for(uint8_t i = 40; i < 100; i++){                             //寻找下边暗边的宽度
		for(uint8_t j = image_h ; j > 60 ; j--){
			if(InImg[j][i] == WHITE){
				for(uint8_t m = j ; m > j - 6; m--){
					for(uint8_t n = i ; n < i + 6; n++){
						if(InImg[m][n] == WHITE)count_white++;
					}
				}
				if(count_white >= 5){
					if(first_w == 0){ last_j = j;side.best_down = j;first_w = 1;}
					if(side.best_down > j && abs(j - last_j) < 5 && side.best_down - j< 5)
						side.best_down= j;
					if(j < image_h - 7)
						flag_w = side.best_down + 6;
					count_white = 0;
					last_j = j;
					break;
				}			
			}			
		}
	}
	first_w = 0;
	last_j = 0;
	flag_w = 0;
	for(uint8_t i = 50; i < 80; i++){                                //寻找右边暗边的宽度
		for(uint8_t j = image_w ; j > 90 ; j--){
			if(InImg[i][j] == WHITE){
				for(uint8_t m = i ; m < i + 5; m++){
					for(uint8_t n = j ; n > j - 6; n--){
						if(InImg[m][n] == WHITE)count_white++;
					}
				}
				if(count_white >= 5){
					if(first_w == 0){ last_j = j;side.best_right = j;first_w = 1;}
					if(side.best_right > j && abs(j - last_j) < 5 && side.best_right - j < 5)
						side.best_right= j;
					if(j < image_w - 7)
						flag_w = side.best_right + 6;
					count_white = 0;
					last_j = j;
					break;
				}			
			}		
		}
	}
	flag_w = 0;	
	
	for(uint8_t i = 2;i < side.best_up; i++){      //矩形上边消线
		for(uint8_t j = side.best_left;j < side.best_right; j++){
				if(InImg[i][j] == BLACK) InImg[i][j] = WHITE;
		}
	}	
	for(uint8_t i = 2; i < side.best_left;i++){    //矩形左边消线
		for(uint8_t j = side.best_up; j < side.best_down;j++){
			if(InImg[j][i] == BLACK) InImg[j][i] = WHITE;
		}	
	}
	for(uint8_t i =side.best_right; i < image_w;i++){    //矩形右边消线
		for(uint8_t j = side.best_up; j < side.best_down;j++){
			if(InImg[j][i] == BLACK) InImg[j][i] = WHITE;
		}	
	}	
	for(uint8_t i = side.best_down; i < image_h;i++){    //矩形下边消线
		for(uint8_t j = side.best_left; j < side.best_right;j++){
			if(InImg[i][j] == BLACK) InImg[i][j] = WHITE;
		}	
	}
	for(uint8_t i = side.best_up ; i < side.best_down ; i++){    //画线左右
		InImg[i][side.best_left]  = BLACK;   
		InImg[i][side.best_right] = BLACK;
	}	
	for(uint8_t i = side.best_left ; i < side.best_right; i++){    //画线上下
		InImg[side.best_up][i]  = BLACK;   
		InImg[side.best_down][i] = BLACK;
	}
	
}

/*********************************************
* @name  GetUseImg
* @brief 截取出二值化之后图片中的矩形方框，找到我们需要的区域
* @param  uint8_t (*InImg)[MT9V03X_W] 输入图像地址(这是二值化之后的图片)
*********************************************/
void WZL_GetUseImg(uint8_t (*InImg)[image_w]){
	InImg = InImg +side.best_up + 1;
	uint8_t add_x = side.best_up + 1;                //在寻找第一个点的时候下X轴自增
	uint8_t add_y = side.best_left + 1;                //在寻找第一个点的时候下Y轴自增
	uint8_t count_num = 0;   					//用于记录找到黑白跳变点后记录周围为黑点的数量
	uint8_t Up = 0;          					//记录矩形上边框的Y坐标
	uint8_t Down = 0;								  //记录矩形下边框的Y坐标
	uint8_t Right = 0;       					//记录矩形右边框的X坐标
	uint8_t Left = 0;        					//记录矩形左边框的X坐标
	uint8_t temp_black = 0;  					//找合适边框坐标的中间变量
	
	uint8_t count_black = 0;
	while(square.left_up_x == 0){   	//寻找A4纸里面矩形边框得左上顶点 x轴坐标  y轴坐标	
		for(uint8_t i = side.best_up + 1  ; i < add_x; i++){
				
				if(InImg[i][add_y] == BLACK){    //发现顶点
					for(uint8_t j = i - 1 ; j < i + 3; j++){
						for(uint8_t k = add_y ; k < add_y + 8 ;k++){
							if(InImg[j][k] == BLACK) count_num++;		
						}
					}
					if(count_num >= 3){     //当其右边的黑点数量达到3个，确定为左上顶点
					square.left_up_y = i;square.left_up_x = add_y; count_num = 0;
							
						for(uint8_t q = i - 2; q < i + 3 ; q++){//在第一次找到的点向左拓展，避免找到的不是上边框最左边的点
							for(uint8_t p = add_y - 1 ; p > side.best_left + 2; p--){
								if(InImg[q][p] == BLACK){ 
									if(p <= add_y) //&& InImg[square.left_up_y+1][p-3] == WHITE)  square.left_up_x = p;
									{
										for(uint8_t m = p + 5; m > p - 1 ; m--)  //在点的横向遍历几个点
											if(InImg[q][m] == BLACK)   count_num++;
										for(uint8_t m = square.left_up_y + 5; m > square.left_up_y - 1 ; m--)//在点的纵向遍历几个点
											if(InImg[m][p] == BLACK) count_num++;
									
										if(count_num > 3){square.left_up_x = p;count_num = 0;} //黑点数量
									}
								
								}					
							}
						}
									
						for(uint8_t q = square.left_up_x - 2; q < square.left_up_x + 2; q++){//在找到的最左边点向上扩展，找到啊左边框最上点
							for(uint8_t p = square.left_up_y ; p > side.best_up + 3; p--){
								if(InImg[p][q] == BLACK){
									
									if(p < square.left_up_y){
										for(uint8_t m = p + 5; m > p ; m--)  //在该点的纵向遍历几个点
											if(InImg[m][q] == BLACK) count_num++;
										for(uint8_t m = square.left_up_x + 4; m > square.left_up_x ; m--)//在该点的横向遍历几个点
											if(InImg[p][m] == BLACK) count_num++;
									
										if(count_num > 3){square.left_up_y = p;count_num = 0;} //黑点的数量	

									}										
								}
							}
						}			
					}
				}			
		}
	add_y++; add_x++;
	}  
		
	for(uint8_t i = square.left_up_y - 2 ; i < square.left_up_y + 3; i++){  //寻找右上顶点的坐标
		for(uint8_t j = square.left_up_x ; j < side.best_right - 2; j++){
			if(InImg[i][j] == BLACK){
				if(j > square.right_up_x) square.right_up_x = j;
				count_black++;			
			}
		}		
		if(count_black > temp_black){
			temp_black = count_black;
			Up = i;                                          //找上边的Y值
			count_black = 0;
		}
	}
	
	temp_black =0;
	
	for(uint8_t i = square.left_up_x - 3; i < square.left_up_x + 3; i++){  //寻找左下顶点
		for(uint8_t j = square.left_up_y ; j < side.best_down - 3; j++){
			if(InImg[j][i] == BLACK){                    //发现黑色区域
				if( j > square.left_down_y) square.left_down_y = j;  //找到下方最远的点，记为左下点的x轴坐标
					count_black++;
			}
		}
		if(count_black > temp_black){
			temp_black = count_black;
			Left = i;                                //找左边的X值
			count_black = 0;
		}	
	}
	temp_black =0;
	
	for(uint8_t i = square.right_up_x - 3; i < square.right_up_x + 2; i++){
		for(uint8_t j = square.left_up_y ; j < side.best_down - 2; j++){
			if(InImg[j][i] == BLACK)
					count_black++;
			}
		if(count_black > temp_black){
			temp_black = count_black;
			Right = i;                                //找右边的X值
			count_black = 0;
		}				
	}
	temp_black =0;
	
	for(uint8_t i = square.left_down_y - 3; i < square.left_down_y +2 ;i++){
		for(uint8_t j = square.left_up_x; j < side.best_right - 3;j++){
			if(InImg[i][j] == BLACK) 
				count_black++;
			}
		if(count_black > temp_black){
			temp_black = count_black;
			Down = i;                            //找下边的Y值
			count_black = 0;
		}		
	}
	temp_black =0;
	
	square.left_up_x = Left;           //获取矩形的四个顶点的具体坐标
	square.left_up_y = Up;
	square.right_up_x = Right;
	square.right_up_y = Up;
	square.left_down_x = Left;
	square.left_down_y = Down;
	square.right_down_x = Right;
	square.right_down_y = Down;	

	use_img_h = square.left_down_y - square.left_up_y;  //得到矩形方框的宽和高
	use_img_w = square.right_up_x - square.left_up_x;   //后期找点时候有用
	
	
	for(uint8_t i = square.left_up_y - 3;i < square.left_up_y + 3; i++){      //矩形上边消线
		for(uint8_t j = square.left_up_x - 3;j < square.right_up_x + 3; j++){
				if(InImg[i][j] == BLACK) InImg[i][j] = WHITE;
		}
	}	
	for(uint8_t i = square.left_up_x - 3; i < square.left_up_x +3;i++){    //矩形左边消线
		for(uint8_t j = square.left_up_y - 3; j<square.left_down_y + 3;j++){
			if(InImg[j][i] == BLACK) InImg[j][i] = WHITE;
		}	
	}
	for(uint8_t i = square.right_up_x - 3; i < square.right_up_x + 3;i++){    //矩形右边消线
		for(uint8_t j = square.right_up_y - 3; j<square.right_down_y + 3;j++){
			if(InImg[j][i] == BLACK) InImg[j][i] = WHITE;
		}	
	}	
	for(uint8_t i = square.left_down_y - 4; i > square.left_down_y + 5;i++){    //矩形下边消线
		for(uint8_t j = square. left_down_x - 3; j<square.right_down_x + 3;j++){
			if(InImg[i][j] == BLACK) InImg[i][j] = WHITE;
		}	
	}
	for(uint8_t i = square.left_up_y ; i < square.left_down_y ; i++){    //画线左右
		InImg[i][square.left_up_x]  = BLACK;   
		InImg[i][square.right_up_x] = BLACK;
	}	
	for(uint8_t i = square.left_up_x ; i < square.right_up_x; i++){    //画线上下
		InImg[square.left_up_y - 1][i]  = BLACK;   
		InImg[square.left_down_y + 1][i] = BLACK;
	}
}



/****************************************
* @name    Get_target_coordinate(uint8_t_t (*InImg)[image_w])
* @brief  获取所有目标点的坐标
* @param  输入的图像地址为截取出来的矩形边框存入数组的地址(*UseImg)[image_w]
******************************************/
void WZL_Get_target_coordinate(uint8_t (*InImg)[image_w],float (*coordinate)[3]){


	uint8_t flag_coordinate = 0; //用于表示找到已经存在的点
	uint8_t temp[100][2] = {0};
	for(uint8_t i = 0; i < 100; i++){  //将记录数据一位定为1
		coordinate[i][2] = 1;
	}

	for(uint8_t i = square.left_up_y + 2 ;i < square.left_down_y - 2; i++){
			for(uint8_t j = square.left_up_x + 2 ; j < square.right_up_x - 2; j++){
					
				if(InImg[i][j] == BLACK){    //发现有疑似目标点存在
					if(i - square.left_up_y <= 2)
						continue;
					for(uint8_t m = 0; m < total_coordinate; m++){							
						if((abs(j - temp[m][0]) <= 6)&&( i - temp[m][1] <= 6)){							
							coordinate[m][0] += j;  //累计x坐标
							coordinate[m][1] += i;  //累计y坐标
							coordinate[m][2]++;     //记录发现同一个坐标的个数
							flag_coordinate = 1;  break;
						} 					
						flag_coordinate = 0;
					}			
				
					if(flag_coordinate == 0){					
						temp[total_coordinate][0] = j;   				//赋值x轴坐标
						temp[total_coordinate][1] = i;   				//赋值y轴坐标
						coordinate[total_coordinate][0] = j;   	//赋值x轴坐标
						coordinate[total_coordinate][1] = i;    //赋值y轴坐标
						total_coordinate++;
					}		
				}
			}	
	}
	
	for(uint8_t i = 0 ; i < total_coordinate; i++){
		coordinate[i][0] = coordinate[i][0] / coordinate[i][2] ;  //获取相对于矩形边框左下角（小车的出发位置）X的坐标
		coordinate[i][1] = coordinate[i][1] /coordinate[i][2];//获取相对于矩形边框左下角（小车的出发位置）Y的坐标
		for(int8 m = -2 ; m < 2 ; m++){
			for(int8 n = -2 ; n < 2 ; n++){
				lcd_drawpoint(coordinate[i][0]*((float)160/188)+m,coordinate[i][1]*((float)102/120)+n,RED);
			}
		}	
	}		
	
	if(flag_start == 1){
		
		if(total_coordinate%3 == 0){
			for(uint8_t i = 0 ; i < total_coordinate; i++){
				coordinate[i][0] = coordinate[i][0] - square.left_up_x;  //获取相对于矩形边框左下角（小车的出发位置）X的坐标
				coordinate[i][1] = square.left_down_y - coordinate[i][1];//获取相对于矩形边框左下角（小车的出发位置）Y的坐标

			}
		
			for(uint8_t i = 0; i < total_coordinate; i++){   //转换成现场场地的坐标，在具体运动的距离是需要*20得到实际
				
//				if(coordinate[i][2] > 4){
					end_result[i][1] = (int)((coordinate[i][1]/use_img_h*500)/20) + 1;
					end_result[i][0] = (int)((coordinate[i][0]/use_img_w*700)/20) + 1;

//				}	
			}
			
			systick_delay_ms(300);	
			image_finish_flag = 1;
			temp_th = 0;
			lcd_clear(WHITE);
	
		}		
	}
}

void WZL_sort(uint8 *num,uint8 leng)
{
    int temp = 0;
    int i = 0,j = 0;
    for(i = 1;i < leng;i++)
    {
        temp = num[i];
        for(j = i - 1; j >= 0 && num[j] > temp;j--)
        {
            num[j + 1] = num[j];
        }
        num[j + 1] = temp;
    }
}


/***********
 * 函数名 media_filter
 * 返回类型 void
 * 输入参数 image：图像 weight：图像宽度 hight：图像高度 
 * 函数作用 中值滤波
 * ********/
void media_filter(uint8 (*image)[image_w],uint8 weight,uint8 hight)
{
    //中值数组
    uint8 media_num[9] = {0};
    //拓展图像数组
    uint8 image_copy[MT9V03X_CSI_H+2][MT9V03X_CSI_W+2] = {0};
    //初始化拓展图像数组
//    for(uint8 u = 0;u < hight+2;u++)
//    {
//        for(uint8 k = 0;k < weight+2;k++)
//        {
//            image_copy[u][k] = 0;
//        }
//    }
    uint8 w = 1,h = 1;
    //填充图像
    image_copy[0][0] = image[0][0];
    image_copy[0][weight+1] = image[0][weight-1];
    image_copy[hight+1][0] = image[hight-1][0];
    image_copy[hight+1][weight+1] = image[hight-1][weight-1];


    for(;h <= hight;h++)
    {

        image_copy[h][0] = image[h -1 ][0];
        image_copy[h][weight + 1] = image[h - 1][weight-1];

    }

    for(;w <= weight;w++)
    {

        image_copy[0][w] = image[0][w-1];
        image_copy[hight+1][w] = image[hight-1][w-1];

    }
    //复制图像
    for(w = 1;w < weight+1;w ++)
    {
        for(h = 1;h < hight+1;h ++)
        {
            image_copy[h][w] = image[h-1][w-1];
        }
    }
    for(w = 1;w < weight+1;w ++)
    {
        for(h = 1;h < hight+1;h ++)
        {
            media_num[0] = image_copy[h-1][w-1];
            media_num[1] = image_copy[h][w-1];
            media_num[2] = image_copy[h+1][w-1];
            media_num[3] = image_copy[h-1][w];
            media_num[4] = image_copy[h][w];
            media_num[5] = image_copy[h+1][w];
            media_num[6] = image_copy[h-1][w+1];
            media_num[7] = image_copy[h][w+1];
            media_num[8] = image_copy[h+1][w+1];
            
            WZL_sort(media_num,9);
            image[h-1][w-1] = media_num[4];
        }
    }
}


/**********************************************************************
* @name  WZL_image(void)
* @brief 用于再最开时获取正确的图像，并从中获取目标点的坐标

***********************************************************************/
void WZL_image(void){
			           
		if(mt9v03x_csi_finish_flag){   																	//图像获取完   
				mt9v03x_csi_finish_flag = 0;	 															//清除标志											
				float th_s = Get_OSTU(mt9v03x_csi_image);
				WZL_GetBinaryImage(mt9v03x_csi_image, BinaryImg, th_s);					//对图像进行二值化处理
				if(flag_image == 0)
					WZL_beforehand_image(BinaryImg);                             //简单处理边界的干扰
				else{
					WZL_GetUseImg(BinaryImg);	
					
					WZL_Get_target_coordinate(BinaryImg,coordinate);               //获取点位
				}
				lcd_displayimage032_zoom(BinaryImg[0], MT9V03X_CSI_W, MT9V03X_CSI_H, 160, 102);		
     }			
}



/***************************************************************************
* @name          check_image
* @brief         查看二值化的图像
* @param         无
* @return        void
****************************************************************************/
void check_image(void){

	if(mt9v03x_csi_finish_flag){   																	//图像获取完          
			mt9v03x_csi_finish_flag = 0;					
			float th_s = Get_OSTU(mt9v03x_csi_image);	                 	 //计算阈值			
			media_filter(mt9v03x_csi_image,MT9V03X_CSI_W,MT9V03X_CSI_H);			
			WZL_GetBinaryImage(mt9v03x_csi_image, BinaryImg, th_s);					//对图像进行二值化处理
			WZL_Mid_White(BinaryImg);
			Two_Pass(BinaryImg);
//			Go_back(mid.boundaryleft_y);	
//			WZL_Mid_control();
//			lcd_displayimage032_zoom(BinaryImg [0], MT9V03X_CSI_W, MT9V03X_CSI_H, 160, 102);					
//			lcd_showuint8(0,0,mid.x);
//			lcd_showuint8(0,1,mid.y);
		}				
}



/***************************************************************************
* @name          Mid_White(uint8_t (*InImg)[image_w])
* @brief         寻找图片中白色区域的中心点，便于纠正车身
* @param         uint8_t (*InImg)[image_w]  二值化后的图像地址
* @return        void
****************************************************************************/
uint8_t flag_WZL_Mid_control = 0; 		//标志是否运行了下面这个函数
uint8_t WZL_Mid_White(uint8_t (*InImg)[image_w]){

	uint8_t count_w = 0;  							//用于记录白色像素的数量，避免误识别
	uint8_t flag_first = 0;  						//用于确定判断区域白色像素个数的上界
	uint8_t flag_end= 0;								//用于确定判断区域白色像素个数的下界
	uint8_t flag_ok = 0;  							//表示视野中有图片
	uint8_t up_image = 120;        			//原始坐标
	uint8_t left_image = 188;
	uint8_t right_image = 0;
	uint8_t down_image = 0;
	uint8_t x = 0;
	uint8_t deal_center = 0;
	uint8_t result_deal = 0;
	uint8_t low = 0;
	
	uint8_t endup_image = 120;        			//原始坐标
	uint8_t endupx_image = 0;
	uint8_t endleft_image = 188;
	uint8_t endlefty_image = 0;
	uint8_t endright_image = 0;
	uint8_t enddown_image = 0;
	
	for(uint8_t i = 0 ; i < image_h ; i++){    //遍历
		for(uint8_t j = 0 ; j < image_w; j++){
	
			if(i > 54 && i < 66 && j > 88 && j < 100){
				if(InImg[i][j] == BLACK)
					deal_center++;		
			}
				
			if(InImg[i][j] == WHITE){
				if(j > 6){                  	//避免再前面最前面找到的白色像素
							flag_first = j - 4;	
							flag_end = j + 4;
					}
					else{
							flag_first = j;
							flag_end = j + 8;
					}
					
				if(flag_ok == 0){              //用于第一次的判断，避免外界干扰
					
					for(uint8_t m = i; m < i + 8; m++){	
							for(uint8_t n = flag_first ; n < flag_end; n++){
								if(InImg[m][n] == WHITE){ count_w++;}         //白色像素个数计数
							}				
					}	
					if(count_w >= 15){ flag_ok = 1;count_w = 0;} 
				}			
				else{
					for(uint8_t m = i; m < i + 6; m++){	
							for(uint8_t n = flag_first ; n < flag_end; n++){
								if(InImg[m][n] == WHITE){ count_w++;}         //白色像素个数计数
							}				
					}	
					if(count_w >= 3){

						if(i < 70 && j < image_w){
							if(up_image > i) {                     //找最上点
								endup_image = i;    	//			Y
								endupx_image = j;			//X
							}
							if(left_image > j){                    //找最左点
								endleft_image = j;     //X
								endlefty_image = i;		//Y
							}
							if(right_image < j)                   //找最右点
								endright_image = j;
							if(down_image < i)                   //找最下点
								enddown_image = i;					
						}								
						if(up_image > i)                      //找最上点
							up_image = i;
						if(left_image > j)                    //找最左点
							left_image = j;
						if(right_image < j)                   //找最右点
							right_image = j;
						if(down_image < i)                   //找最下点
							down_image = i;					
						count_w = 0;
						
					}
				}	
			}			
		}		
	}	
	
	
		if(down_image - up_image <=80 && right_image - left_image <= 80&&down_image - up_image >= 10 && right_image - left_image >= 10){
			midy = ((float)left_image+right_image)/2;   //计算白色区域的中心坐标
			midx = ((float)up_image+down_image)/2;
		}
		uint8 temp_upx = 0; //临时
		uint8 temp_upy = 0;
		if(enddown_image - endup_image <= 70 && endright_image - endleft_image <= 35){
			
			temp_upx = (endright_image + endleft_image )/2;
			temp_upy = (endup_image + enddown_image)/2;
			
			if(fabs((endup_image - endlefty_image)/(endupx_image - endleft_image)) - fabs((endup_image - temp_upy)/(endupx_image - temp_upx)) < 0.26)
				boundary_y = ((float)left_image+right_image)/2;
		}
		if(down_image - up_image <40 && right_image - left_image >= 160)
			boundaryup_y = ((float)up_image+down_image)/2;
			
		return result_deal;
}

/******** 
* 函数名				min_Two_Pass
* 功能          找出四领域内的最小值，用于第一遍扫描是的标志更新 
* 输入					up_label 上领域   left_label 左领域    right_label  右领域  low_label  下领域
* 返回          void
********/
uint8 min_Two_Pass(uint8 up_label,uint8 left_label){

	uint8 min_data = 0;
	if(up_label <= left_label)
		min_data = up_label;
	else
		min_data = left_label;		
	return min_data;
}



/********
* 函数名				Two_Pass
* 功能          两边扫描法   连通域算法  
* 输入					(*InImg)[image_w]   二值化后的图像 (经过连通域处理过后的去除边线影响)  
* 返回          void
********/
uint16 S_white = 0;
void Two_Pass(uint8_t (*image)[image_w]){

	//进行标记的
	uint8 label[image_h][image_w] = {0};
	//用于标记
	uint8 label_flag = 1;
	//第一次遍历图片数组
	for(uint8 i = 0 ; i < image_h ; i++){
		for(uint8 j = 1 ; j < image_w ; j++){
			
			if(image[i][j] == WHITE){
				//计算白色像素面积
				S_white++;
				//判断四领域范围	
				if(i >= 1&& i < image_h){
					//四领域内没有标记，更新为一个新的标记
					if(label[i-1][j] == 0&&label[i][j-1] == 0)
						label[i][j] = label_flag++;
					else if(label[i-1][j] != 0&&label[i][j-1] == 0)
						label[i][j] = label[i-1][j];
					else if(label[i-1][j] == 0&&label[i][j-1] != 0)
						label[i][j] = label[i][j-1];
					//四领域内已有标记，将最小的赋值给该像素点的标志
					else{
						//不相等，存在大小比较
						if(label[i-1][j] != label[i][j-1]){
							//该像素大小等于其中较小的标签值
							label[i][j] = min_Two_Pass(label[i-1][j],label[i][j-1]);
							//往回更新，将等价关系的像素更新关联
							if(label[i][j] == label[i-1][j]){
								for(uint8 m = 0; m <= j ; m++){
									if(label[i][m] == label[i][j-1])
										label[i][m] = label[i][j];
								}
							}
							else{
								for(uint8 m = 0; m <= j ; m++){
									if(label[i][m] == label[i-1][j])
										label[i][m] = label[i][j];
								}							
							}
						}
						else
							label[i][j] = label[i-1][j];
					}						
				}
				//处理最第一行和最后一行
				else {				
					if (label[i][j - 1] == 0)
						label[i][j] = label_flag++;
					else
						label[i][j] = label[i][j - 1];
				}
			}
		}
	}
	//记录数组赋值
	uint8 temp_label[120][6] = {0};
	for(uint8 i = 0; i < 100;i++){

			temp_label[i][1] = 120;
			temp_label[i][2] = 188;
		
	}
	//用于最后去除二值化图中的无用信息	
	uint8 remove_label[120] = {0};
	//记录可以去除的标志个数
	uint8 flag_remove_num = 0;
	
	if(label_flag <= 120){
		for(uint8 i = 0; i < image_h;i++){	
			for(uint8 j = 0;j < image_w;j++){		
				if(label[i][j] != 0){
					//将标签值存下
					temp_label[label[i][j]][0] = label[i][j];
					//记录该标签的个数
					temp_label[label[i][j]][5]++;
					//找该连通域最上点
					if(temp_label[label[i][j]][1] > i)
						temp_label[label[i][j]][1] = i;
					//找该连通域最左点
					if(temp_label[label[i][j]][2] > j)
						temp_label[label[i][j]][2] = j;
					//找该连通域最右点
					if(temp_label[label[i][j]][3] < j)
						temp_label[label[i][j]][3] = j;
					//找该连通域最下点
					if(temp_label[label[i][j]][4] < i)
						temp_label[label[i][j]][4] = i;
				}			
			}
		}
		
		for(uint8 i = 1 ;i <= label_flag ;i++){
			
			if(next_x <= 2 || next_x >= 24 || next_y <= 1 || next_y >= 18){
							
				if(total_coordinate == 50|| image_finish_flag == 0){    //找完所有点之后才执行
//					if(boundary_y != 0)					 //图像视野中图像判断
//							mid.boundaryleft_y = boundary_y;										
//					else if(temp_label[i][4] - temp_label[i][1] > 80 && temp_label[i][3] - temp_label[i][2] < 40 ){
//						if(S_white < 3800){
//								mid.boundaryleft_y = (temp_label[i][3] + temp_label[i][2])/2;
//								mid.boundaryleft_x = (temp_label[i][4] + temp_label[i][1])/2;
//							
//						}											
//					}
					if(boundaryup_y != 0){
						mid.boundaryup_x = boundaryup_y;
					}
					else if(temp_label[i][4] - temp_label[i][1] < 40 && temp_label[i][3] - temp_label[i][2] > 160 ){
							if(S_white <10000){
								mid.boundaryup_x = (temp_label[i][4] + temp_label[i][1])/2;
						}
					}
				}
				//去除边界等信息
				if(temp_label[i][5] < 20)
					remove_label[flag_remove_num++] = temp_label[i][0];
				else if(temp_label[i][4] - temp_label[i][1] > 80 || temp_label[i][3] - temp_label[i][2] < 20 )
					remove_label[flag_remove_num++] = temp_label[i][0];
				else if(temp_label[i][3] - temp_label[i][2] > 80 || temp_label[i][4] - temp_label[i][1] < 20 )
					remove_label[flag_remove_num++] = temp_label[i][0];		
				else{
					if(abs((temp_label[i][4] - temp_label[i][1]) - (temp_label[i][3] - temp_label[i][2])) < 20&&temp_label[i][3] - temp_label[i][2] <= 75&&temp_label[i][4] - temp_label[i][1] <= 75 && temp_label[i][3] - temp_label[i][2] > 20&&temp_label[i][4] - temp_label[i][1] >= 20){				
							mid.x = (temp_label[i][4] + temp_label[i][1])/2;
							mid.y = (temp_label[i][3] + temp_label[i][2])/2;
//								lcd_showuint8(0,6,mid.x);
//								lcd_showuint8(0,7,mid.y);
							flag_WZL_Mid_control = 1;																	
					}									
				}			
			}
			else if(next_x > 2 && next_x < 24 && next_y > 1 && next_y < 18){
				if(midy != 0.0 && midx != 0.0){	
					if(total_coordinate == 50 || image_finish_flag == 0){
//						if(boundary_y != 0)
//							mid.boundaryleft_y = boundary_y;				
//						else if(temp_label[i][4] - temp_label[i][1] > 80 && temp_label[i][3] - temp_label[i][2] < 40 ){					
//							if(S_white < 3800){
//								mid.boundaryleft_y = (temp_label[i][3] + temp_label[i][2])/2;		
//							}							
//						}
						if(boundaryup_y != 0){
							mid.boundaryup_x = boundaryup_y;
						}
						else if(temp_label[i][4] - temp_label[i][1] < 40 && temp_label[i][3] - temp_label[i][2] > 150 ){
								if(S_white < 10000){
									mid.boundaryup_x = (temp_label[i][4] + temp_label[i][1])/2;
							}
						}									
					}

					if(temp_label[i][5] < 20)
						remove_label[flag_remove_num++] = temp_label[i][0];			
					else if(temp_label[i][4] - temp_label[i][1] > 80 || temp_label[i][3] - temp_label[i][2] < 20 )
						remove_label[flag_remove_num++] = temp_label[i][0];
					else if(temp_label[i][3] - temp_label[i][2] > 80 || temp_label[i][4] - temp_label[i][1] < 20 )
						remove_label[flag_remove_num++] = temp_label[i][0];		
					else{
						if(abs((temp_label[i][4] - temp_label[i][1]) - (temp_label[i][3] - temp_label[i][2])) < 20&&temp_label[i][3] - temp_label[i][2] <= 75&&temp_label[i][4] - temp_label[i][1] <= 75 && temp_label[i][3] - temp_label[i][2] > 20&&temp_label[i][4] - temp_label[i][1] >= 20){				
								mid.x = (temp_label[i][4] + temp_label[i][1])/2;
								mid.y = (temp_label[i][3] + temp_label[i][2])/2;
//								lcd_showuint8(0,6,mid.x);
//								lcd_showuint8(0,7,mid.y);
								flag_WZL_Mid_control = 1;																	
						}									
					}
				}
				else
					flag_WZL_Mid_control = 0;	
			}					
		}	
	}
	for(uint8 i = 0; i < image_h;i++){	
		for(uint8 j = 0;j < image_w;j++){	
			if(label[i][j] != 0){
				for(uint8 m = 0 ;m < flag_remove_num ;m++){
					if(label[i][j] == remove_label[m])
						image[i][j] = BLACK;				
				}
			}
		}
	}
//	lcd_showuint8(0,1,mid.boundaryleft_x);
//	lcd_showuint8(0,2,mid.boundaryleft_y);
//	lcd_showuint8(0,3,mid.boundaryup_x);
//	lcd_showuint8(0,4,mid.boundaryup_y);
	midx = 0.0;
	midy = 0.0;	
//	boundaryup_y = 0;
}


/***************************************************************************
* @name          find_adjust_iamge(uint8_t (*InImg)[image_w])
* @brief         在到达目标点附近后寻找目标图形，用于纠正车身
* @param         uint8_t (*InImg)[image_w]  二值化后的图像地址
* @return        返回判断矩形是否正的标志位 （0--矩形是斜的   1--矩形是正的）
****************************************************************************/
float iamge_angle = 0.0;
uint8_t WZL_find_adjust_iamge(uint8_t (*InImg)[image_w]){
	uint8_t image_adjust[3][2] = {{0,120},{188,0},{0,0}};
	uint8_t temp_w = 0;          														//上一个白色像素
	uint8_t fit_X = 0;       															  //用于判断矩形是否正的找点的X轴坐标
	uint8_t fit_Y = 0;       															  //用于判断矩形是否正的找点的Y轴坐标
	uint8_t flag_Forward = 0;                               //标记当前图片是否正
	uint8_t count_w = 0;
	uint8_t flag_left = 0;
	uint8_t flag_right = 0;
	uint8_t flag_up = 0;
	uint8_t flag_down = 0;
	
	for(uint8_t i = 0; i < image_h; i++){              //第一层遍历（X轴）	
		for(uint8_t j = 0; j < image_w; j++){            //第二层遍历（Y轴）
			if(InImg[i][j] == WHITE){
				
				if(j > 6){                  //避免再前面最前面找到的白色像素
							flag_left = j - 4;
							flag_right = j + 4;
				}
				else{
							flag_left = j;
							flag_right = j + 8;
				}
				if(i < 10)
					flag_up = i;
				else
					flag_up = i - 5;
				
				if(flag_down < 115)
					flag_down = i + 5;
				else
					flag_down = 120;
				
				for(uint8_t m = flag_up; m < flag_down; m++){					
							for(uint8_t n = flag_left ; n < flag_right; n++){
								if(InImg[m][n] == WHITE){ count_w++;}         //白色像素个数计数					
							}				
				}	
				
					if(count_w >= 3){
				
					if(image_adjust[0][1] >= i){
						image_adjust[0][0] = j;
						image_adjust[0][1] = i;					
					}
					if(image_adjust[1][0] >= j){
						image_adjust[1][0] = j;
						image_adjust[1][1] = i;
					}
					if(image_adjust[2][1] <= i){
						image_adjust[2][0] = j;
						image_adjust[2][1] = i;					
					}
					count_w = 0;
					break;
				}					
			}								
		}			
	}

	temp_w = (image_adjust[0][1] + image_adjust[1][1])/2;
	for(uint8_t i = image_adjust[1][0] - 2; i < image_w ; i++){       //判断矩形左边界角度
		if(InImg[temp_w][i] == WHITE){
			for(uint8_t m = temp_w - 3; m < temp_w + 3; m++){
				for(uint8_t n = i ; n < i + 5; n++){
					if(InImg[m][n] == WHITE)count_w++;
				}			
			}
			if(count_w >= 3){
				count_w=0;
				fit_X = i;
				fit_Y = temp_w;		
				break;
			}
		}		
	}
	
	if(abs(fit_X - image_adjust[1][0]) < 3)
		flag_Forward = 1;
	else if(image_adjust[0][0] == image_adjust[1][0])
		flag_Forward = 1;
	else if(image_adjust[1][1] == image_adjust[2][1])
		flag_Forward = 1;
	else
		flag_Forward = 0;
	
	if(flag_Forward == 0){
		
		iamge_angle = atan2(image_adjust[2][1]-image_adjust[1][1],image_adjust[1][0]-image_adjust[2][0])*180/PI;
		iamge_angle = 180 - iamge_angle;
	}	
	else{
		iamge_angle = 90.0;
		iamge_angle = 180 - iamge_angle;
	}	
	
	return flag_Forward;
}


/***********************************************************************************
* @name            WZL_adjust_car(float angle)
* @berif           纠正车身
* @param           float angle 目前图片的角度
************************************************************************************/
void WZL_adjust_car(float angle){

	
	float ang = 180.0 - angle;
	if(ang >= 45.0){		
		motor.motor3= 3000;
		motor.motor1 = abs(PID_Realize(&cir_left,90.0 - ang,90.0));		
		motor.motor2 = motor.motor1;
		motor.motor4 = abs(motor.motor1 - 1000.0);
		motor_ctrl(&circle_right);			
	}
	else{
		motor.motor4 = 3000;
		motor.motor1 =  abs(PID_Realize(&cir_left,ang,90.0));
		motor.motor2 = motor.motor1;
		motor.motor3 = abs(motor.motor1 - 1000.0);
		motor_ctrl(&circle_left);		
	}		
}
			
			
			










