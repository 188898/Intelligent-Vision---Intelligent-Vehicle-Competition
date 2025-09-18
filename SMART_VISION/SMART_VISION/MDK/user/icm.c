/*******************************************************
* 智能视觉组
*@file     	icm20602
*@brief     icm20602陀螺仪数据的解算
*
********************************************************/
#include "headfile.h"

#define delta_T     0.005f  // 采样周期1ms 即频率1KHZ


float I_ex, I_ey, I_ez;  // 误差积分
quater_param_t Q_info = {1, 0, 0, 0};  // 四元数初始化
euler_param_t eulerAngle;              // 欧拉角
icm_param_t icm_data;                  // ICM20602采集的六轴数值
float icm_kp= 50.0;    // 加速度计的收敛速率比例增益   15.0    0.004
float icm_ki= 0.007;   // 陀螺仪收敛速率的积分增益
float temp[4] = {0};
Gyro GyroOffset = {0.0,0.0,0.0,0.0,0.0,0.0};    // 陀螺仪校准值 
float record_Q[4] = {0.0,0.0,0.0,0.0};
kfp kalman_f={
							0.02,//上次估算协方差
							0,//本次估算协方差
							100,//卡尔曼增益
							0.005,//过程噪声协方差
							20.350354//观测噪声协方差
};


/************************************************************************************
 * @brief 陀螺仪零漂初始化
 * 通过采集一定数据求均值计算陀螺仪零点偏移值。
 * 后续 陀螺仪读取的数据 - 零飘值，即可去除零点偏移量。
 ************************************************************************************/
void gyroOffsetInit(void)     
{
	
    for (uint16_t i = 0; i < 1000; ++i) 
	{
        get_icm20602_gyro_spi();    // 获取陀螺仪角速度
        GyroOffset.Xdata += icm_gyro_x;
        GyroOffset.Ydata += icm_gyro_y;
        GyroOffset.Zdata += icm_gyro_z;
		
        systick_delay_ms(1);    // 最大 1Khz
    }

    GyroOffset.Xdata /= 1000;
    GyroOffset.Ydata /= 1000;
    GyroOffset.Zdata /= 1000;		
}

/*****************************************************************************************
 * @brief 将采集的数值转化为实际物理值, 并对陀螺仪进行去零漂处理
 * 加速度计初始化配置 -> 测量范围: ±8g        对应灵敏度: 4096 LSB/g
 * 陀螺仪初始化配置   -> 测量范围: ±2000 dps  对应灵敏度: 16.4 LSB/dps   (degree per second)
 * @tips: gyro = (gyro_val / 16.4) °/s = ((gyro_val / 16.4) * PI / 180) rad/s
 **********************************************************************************************/
void icmGetValues(void) 
{
//    float alpha = 0.3;  
//    //一阶低通滤波，单位g                         
//    icm_data.acc_x = (((float) icm_acc_x) * alpha)/4096  + icm_data.acc_x * (1 - alpha);
//    icm_data.acc_y = (((float) icm_acc_y) * alpha)/4096  + icm_data.acc_y * (1 - alpha);
//    icm_data.acc_z = (((float) icm_acc_z) * alpha)/4096  + icm_data.acc_z * (1 - alpha);

    icm_data.gyro_x = ((float) icm_gyro_x - GyroOffset.Xdata) * PI / 180 / 16.4f; 
//    icm_data.gyro_y = ((float) icm_gyro_y - GyroOffset.Ydata) * PI / 180 / 16.4f;
//    icm_data.gyro_z = ((float) icm_gyro_z - GyroOffset.Zdata) * PI / 180 / 16.4f;

	
}

/**
 * @brief 用互补滤波算法解算陀螺仪姿态(即利用加速度计修正陀螺仪的积分误差)
 * 加速度计对振动之类的噪声比较敏感，长期数据计算出的姿态可信；陀螺仪对振动噪声不敏感，短期数据可信，但长期使用积分误差严重(内部积分算法放大静态误差)。
 * 因此使用姿态互补滤波，短期相信陀螺仪，长期相信加速度计。
 * @tips: n - 导航坐标系； b - 载体坐标系
 */
//void icmAHRSupdate(icm_param_t* icm)            
//{
//    float halfT = 0.5 * delta_T;    // 采样周期一半
//    float vx, vy, vz;               // 当前姿态计算得来的重力在三轴上的分量
//    float ex, ey, ez;               // 当前加速计测得的重力加速度在三轴上的分量与用当前姿态计算得来的重力在三轴上的分量的误差
//    
//    float q0 = Q_info.q0;  //四元数
//    float q1 = Q_info.q1;
//    float q2 = Q_info.q2;
//    float q3 = Q_info.q3;
//    
//	  temp[0] = 	Q_info.q0;
//		temp[1] = 	Q_info.q1;
//		temp[2] = 	Q_info.q2;
//		temp[3] = 	Q_info.q3;
//	  
//	
//    float q0q0 = q0 * q0;  //先相乘，方便后续计算
//    float q0q1 = q0 * q1;
//    float q0q2 = q0 * q2;
//    float q0q3 = q0 * q3;
//    float q1q1 = q1 * q1;
//    float q1q2 = q1 * q2;
//    float q1q3 = q1 * q3;
//    float q2q2 = q2 * q2;
//    float q2q3 = q2 * q3;
//    float q3q3 = q3 * q3;

//    // 正常静止状态为-g 反作用力。
//    if(icm->acc_x * icm->acc_y * icm->acc_z == 0) // 加计处于自由落体状态时(此时g = 0)不进行姿态解算，因为会产生分母无穷大的情况
//        return;

//    // 对加速度数据进行归一化 得到单位加速度 (a^b -> 载体坐标系下的加速度)
//    float norm = sqrt(icm->acc_x * icm->acc_x + icm->acc_y * icm->acc_y + icm->acc_z * icm->acc_z); 
//		
//    icm->acc_x = icm->acc_x / norm;
//    icm->acc_y = icm->acc_y / norm;
//    icm->acc_z = icm->acc_z / norm;
//		

//		
//    // 载体坐标系下重力在三个轴上的分量
//    vx = 2 * (q1q3 - q0q2);
//    vy = 2 * (q0q1 + q2q3);
//    vz = q0q0 - q1q1 - q2q2 + q3q3;
//		
//    // g^b 与 a^b 做向量叉乘，得到陀螺仪的校正补偿向量e的系数
//    ex = icm->acc_y * vz - icm->acc_z * vy;
//    ey = icm->acc_z * vx - icm->acc_x * vz;
//    ez = icm->acc_x * vy - icm->acc_y * vx; 
//	
//		//用叉乘误差来做PI修正陀螺零偏，
//    //通过调节 param_Kp，param_Ki 两个参数，
//    //可以控制加速度计修正陀螺仪积分姿态的速度。
//    // 误差累加
//		if(ex != 0 && ey != 0 && ez != 0)
//			{
//    I_ex += halfT * ex;
//    I_ey += halfT * ey;
//    I_ez += halfT * ez;
//		
//    // 使用PI控制器消除向量积误差(陀螺仪漂移误差)
//    icm->gyro_x = icm->gyro_x + icm_kp* ex + icm_ki*I_ex;
//    icm->gyro_y = icm->gyro_y + icm_kp* ey + icm_ki*I_ey;
//    icm->gyro_z = icm->gyro_z + icm_kp* ez + icm_ki*I_ez;
//		 	}
//		 
//    // 一阶龙格库塔法求解四元数微分方程，其中halfT为测量周期的1/2，gx gy gz为b系陀螺仪角速度。
////		q0 = q0 + (-q1 * icm->gyro_x - q2 * icm->gyro_y - q3 * icm->gyro_z) * halfT;
////		q1 = q1 + (q0 * icm->gyro_x + q2 * icm->gyro_z - q3 * icm->gyro_y) * halfT;
////		q2 = q2 + (q0 * icm->gyro_y - q1 * icm->gyro_z + q3 * icm->gyro_x) * halfT;
////		q3 = q3 + (q0 * icm->gyro_z + q1 * icm->gyro_y - q2 * icm->gyro_x) * halfT;

//			q0 = temp[0] + (-temp[1] * icm->gyro_x - temp[2] * icm->gyro_y - temp[3] * icm->gyro_z) * halfT;
//			q1 = temp[1] + (temp[0] * icm->gyro_x + temp[2] * icm->gyro_z - temp[3] * icm->gyro_y) * halfT;
//			q2 = temp[2] + (temp[0] * icm->gyro_y - temp[1] * icm->gyro_z + temp[3] * icm->gyro_x) * halfT;
//			q3 = temp[3] + (temp[0] * icm->gyro_z + temp[1] * icm->gyro_y - temp[2] * icm->gyro_x) * halfT;

//			//PRINTF("%f\r\n",q0);
//			// 单位化四元数在空间旋转时不会拉伸，仅有旋转角度，下面算法类似线性代数里的正交变换
//    norm = sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
//		
//    Q_info.q0 = q0 / norm;
//    Q_info.q1 = q1 / norm;
//    Q_info.q2 = q2 / norm;
//    Q_info.q3 = q3 / norm;  // 用全局变量记录上一次计算的四元数值
//		
//		
//}



float kft(float input,float zero,kfp kalman)
{
	float result;
	if(fabs(input)<zero)
	{
	 input = 0;
	}
//定积分求解
		kalman.NewP = kalman.LastP+kalman.Q;
		kalman.kg = kalman.NewP/(kalman.NewP+kalman.R);
		kalman.out = kalman.out+kalman.kg*(input- kalman.out);
	  kalman.LastP = (1-kalman.kg)*kalman.NewP;
	 if(fabs(kalman.out)<zero)
		 {
				result = 0;
		 }
		 else
		 {
			 result = kalman.LastP;
		 }
		return kalman.out;
}




/******************************************************************************************************************
 * @name:  get_angle
 * @brief: icm20602数据解算结果
 * @param  void
 * @return void
 ******************************************************************************************************************/
float last_gyro_z = 0.0;
void get_angle(void)
{
//	get_icm20602_accdata_spi();
		get_icm20602_gyro_spi();
		icmGetValues(); 
    
		//eulerAngle.pitch = asin(2 * q0 * q2 - 2 * q1 * q3) * 180 / PI; 
		//eulerAngle.roll = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2 * q2 + 1) * 180 / PI; 
//     eulerAngle.yaw = atan2(2 * q1 * q2 + 2 * q0 * q3, -2 * q2 * q2 - 2 * q3 * q3 + 1) * 180 / PI;  
		
	kft(icm_data.gyro_x,0,kalman_f);
	eulerAngle.yaw += (icm_data.gyro_x *57.295779) * 0.005;
	last_gyro_z= kalman_f.out;
}
