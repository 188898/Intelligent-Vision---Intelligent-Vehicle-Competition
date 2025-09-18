#ifndef _ENCODER_H
#define _ENCODER_H


typedef struct encoder_data{

	int encoder1;
	int encoder2;
	int encoder3;
	int encoder4;
	
}ENCODER;

extern ENCODER en_data;
extern float total_S;
extern float S_Trans;
extern float pre_v;
extern float motor1_v;
extern float motor2_v;
extern float motor3_v;
extern float motor4_v;
extern float Vx; //车模x方向的速度
extern float Vy; //车模y方向的速度
extern float Vw; //车模自转速度 rad/s
extern float Sx; //车s模x轴走的距离
extern float Sy; //车模y轴走的距离
extern float Sw; //车模自转的角度
extern float KSw;



void Encoder_init(void);         //编码器的初始化
void Encoder_getdata(void);      //编码器数据的获取
	
#endif