///*******************************************************
//* 智能视觉组
//*@file     	IMU963RA
//*@brief     IMU963RA陀螺仪数据的解算
//*
//********************************************************/
//#include "headfile.h"

//float I_ex, I_ey, I_ez;  												// 误差积分
//quater_param_t Q_info = {1, 0, 0, 0};  					// 四元数初始化
//euler_param_t eulerAngle;              					// 欧拉角
//float last_yaw = 0.0;
//icm_param_t imu_data;                  					// ICM20602采集的六轴数值
//Gyro GyroOffset = {0.0,0.0,0.0,0.0,0.0,0.0};    // 陀螺仪校准值 
//float a_x = 0;
//float a_y = 0;
//float a_z = 0;
//float arbitrarily_angle = 0.0;
//float arbitrarily_angle_opponent = 0;
//float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
//static float exInt = 0, eyInt = 0, ezInt = 0;
//float beta = 0.2;																//0.04 加速计和磁力计补偿因子，数值越大纠正越快，越不稳定
///************************************************************************************
// * @brief 陀螺仪零漂初始化
// * 通过采集一定数据求均值计算陀螺仪零点偏移值。
// * 后续 陀螺仪读取的数据 - 零飘值，即可去除零点偏移量。
// ************************************************************************************/
//void gyroOffsetInit(void)     
//{
//	
//    for (uint8_t i = 0; i < 100; i++) 
//		{   

//        imu963ra_get_gyro();
//        GyroOffset.Xdata += imu963ra_gyro_x;
//        GyroOffset.Ydata += imu963ra_gyro_y;
//        GyroOffset.Zdata += imu963ra_gyro_z;			
//				systick_delay_ms(1);    // 最大 1Khz
//    }

//    GyroOffset.Xdata /= 100;
//    GyroOffset.Ydata /= 100;
//    GyroOffset.Zdata /= 100;

//}

///*****************************************************************************************
// * @brief 将采集的数值转化为实际物理值, 并对陀螺仪进行去零漂处理
// * 加速度计初始化配置 -> 测量范围: ±8g        对应灵敏度: 4096 LSB/g
// * 陀螺仪初始化配置   -> 测量范围: ±2000 dps  对应灵敏度: 16.4 LSB/dps   (degree per second)
// * @tips: gyro = (gyro_val / 16.4) °/s = ((gyro_val / 16.4) * PI / 180) rad/s
// **********************************************************************************************/
//void icmGetValues(void) 
//{
//    
//    //一阶低通滤波，单位g                         
//    imu_data.acc_x = (((float) imu963ra_acc_x) * 0.7f)/4096  + imu_data.acc_x * 0.3f;
//    imu_data.acc_y = (((float) imu963ra_acc_y) * 0.7f)/4096  + imu_data.acc_y * 0.3f;	
//		imu_data.acc_z = (((float) imu963ra_acc_z) * 0.7f)/4096  + imu_data.acc_z * 0.3f;
//		imu_data.gyro_x = ((float) imu963ra_gyro_x - GyroOffset.Xdata) * (PI / 180) / 16.4f;  //16.4
//    imu_data.gyro_y = ((float) imu963ra_gyro_y - GyroOffset.Ydata) * (PI / 180) / 16.4f;
//    imu_data.gyro_z = ((float) imu963ra_gyro_z - GyroOffset.Zdata) * (PI / 180) / 16.4f;
//		imu_data.mag_x = (float)imu963ra_mag_x;
//    imu_data.mag_y = (float)imu963ra_mag_y;
//    imu_data.mag_z = (float)imu963ra_mag_z;
//		
//}

///**
// * @brief 用互补滤波算法解算陀螺仪姿态(即利用加速度计修正陀螺仪的积分误差)
// * 加速度计对振动之类的噪声比较敏感，长期数据计算出的姿态可信；陀螺仪对振动噪声不敏感，短期数据可信，但长期使用积分误差严重(内部积分算法放大静态误差)。
// * 因此使用姿态互补滤波，短期相信陀螺仪，长期相信加速度计。
// * @tips: n - 导航坐标系； b - 载体坐标系
// */
//float temp_yaw_deal = 0.0;
//void AHRSupdate(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz,float *roll,float *pitch,float *yaw)
//{
//           float norm;									//用于单位化
//           float hx, hy, hz, bx, bz;		
//           float vx, vy, vz, wx, wy, wz; 
//           float ex, ey, ez;
// 
//           //辅助变量减少重复操作次数
//           float q0q0 = q0*q0;
//           float q0q1 = q0*q1;
//           float q0q2 = q0*q2;
//           float q0q3 = q0*q3;
//           float q1q1 = q1*q1;
//           float q1q2 = q1*q2;
//           float q1q3 = q1*q3;
//           float q2q2 = q2*q2;
//           float q2q3 = q2*q3;
//           float q3q3 = q3*q3;
//          
//           //normalise the measurements  对加速度计和磁力计数据进行规范化
//           norm = sqrt(ax*ax + ay*ay + az*az);
//					 if(norm == 0.0f) return;
//           ax = ax / norm;
//           ay = ay / norm;
//           az = az / norm;
//           norm = sqrt(mx*mx + my*my + mz*mz);
//					 if(norm == 0.0f) return;
//           mx = mx / norm;
//           my = my / norm;
//           mz = mz / norm;
//           
//           //计算磁场的参考方向
//					 //hx,hy,hz是mx,my,mz在参考坐标系的表示
//           hx = 2*mx*(0.5f - q2q2 - q3q3) + 2*my*(q1q2 - q0q3) + 2*mz*(q1q3 + q0q2);
//           hy = 2*mx*(q1q2 + q0q3) + 2*my*(0.5f - q1q1 - q3q3) + 2*mz*(q2q3 - q0q1);
//           hz = 2*mx*(q1q3 - q0q2) + 2*my*(q2q3 + q0q1) + 2*mz*(0.5f - q1q1 -q2q2);    
//						//bx,by,bz是地球磁场在参考坐标系的表示
//           bx = sqrt((hx*hx) + (hy*hy));
//           bz = hz;
//          
//					// estimated direction of gravity and magnetic field (v and w)  //估计重力和磁场的方向
//					//vx,vy,vz是重力加速度在物体坐标系的表示
//           vx = 2*(q1q3 - q0q2);
//           vy = 2*(q0q1 + q2q3);
//           vz = q0q0 - q1q1 - q2q2 + q3q3;
//					 //wx,wy,wz是地磁场在物体坐标系的表示
//           wx = 2*bx*(0.5f - q2q2 - q3q3) + 2*bz*(q1q3 - q0q2);
//           wy = 2*bx*(q1q2 - q0q3) + 2*bz*(q0q1 + q2q3);
//           wz = 2*bx*(q0q2 + q1q3) + 2*bz*(0.5f - q1q1 - q2q2); 
//          

//					//ex,ey,ez是加速度计与磁力计测量出的方向与实际重力加速度与地磁场方向的误差，误差用叉积来表示，且加速度计与磁力计的权重是一样的
//           ex = (ay*vz - az*vy) + (my*wz - mz*wy);
//           ey = (az*vx - ax*vz) + (mz*wx - mx*wz);
//           ez = (ax*vy - ay*vx) + (mx*wy - my*wx);
//          
//           // integral error scaled integral gain
//					 //积分误差
//           exInt = exInt + ex*Ki_imu963ra* dt;
//           eyInt = eyInt + ey*Ki_imu963ra* dt;
//           ezInt = ezInt + ez*Ki_imu963ra* dt;
//           // adjusted gyroscope measurements
//					 //PI调节陀螺仪数据
//           gx = gx + Kp_imu963ra*ex + exInt;
//           gy = gy + Kp_imu963ra*ey + eyInt;
//           gz = gz + Kp_imu963ra*ez + ezInt;
//          
//           // integrate quaernion rate aafnd normalaizle
//					 //欧拉法解微分方程
//           q0 = q0 + (-q1*gx - q2*gy - q3*gz)*halfT;
//           q1 = q1 + (q0*gx + q2*gz - q3*gy)*halfT;
//           q2 = q2 + (q0*gy - q1*gz + q3*gx)*halfT;
//           q3 = q3 + (q0*gz + q1*gy - q2*gx)*halfT; 
//        
//           norm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
//					 if(norm == 0.0f) return;
//           q0 = q0 / norm;
//           q1 = q1 / norm;
//           q2 = q2 / norm;
//           q3 = q3 / norm;
//					 
//					 *pitch = asin(-2 * q1 * q3 + 2 * q0* q2)* 57.3f;	// pitch
//					 *roll  = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2* q2 + 1)* 57.3f;	// roll
//					 *yaw   = atan2(2*(q1*q2 + q0*q3),q0*q0+q1*q1-q2*q2-q3*q3) * 57.3f;	//yaw			 
//						//temp_yaw_deal = atan2(2*(q1*q2 + q0*q3),q0*q0+q1*q1-q2*q2-q3*q3) * 57.3f;	//yaw

//}	



///*******
// * @name:  get_angle
// * @brief: icm20602数据解算结果
// * @param  void
// * @return void
// *******/
//float sliding_yaw[6] = {0.0};
//float yaw_angle = 0;
//void get_angle(void) 
//{
//	
//		imu963ra_get_acc();
//		imu963ra_get_gyro();
//		imu963ra_get_mag();
//		icmGetValues(); 
//		AHRSupdate(imu_data.gyro_x,imu_data.gyro_y,imu_data.gyro_z,imu_data.acc_x,imu_data.acc_y,imu_data.acc_z,imu_data.mag_x,imu_data.mag_y,imu_data.mag_z,&eulerAngle.roll,&eulerAngle.pitch,&eulerAngle.yaw);  
//		//滑动滤波
//		eulerAngle.yaw = (eulerAngle.yaw + sliding_yaw[0] + sliding_yaw[1] + sliding_yaw[2] + sliding_yaw[3] + sliding_yaw[4] + sliding_yaw[5])/7;		
//		for(uint8 i = 1; i < 6;i++){	
//			sliding_yaw[i] = sliding_yaw[i-1];
//		}
//		sliding_yaw[0] = eulerAngle.yaw;
//		if(flag_start == 1){
//		//初始角度大于零
//			if(recode_angle > 0){
//				if(eulerAngle.yaw >= 0 || (eulerAngle.yaw < 0 && eulerAngle.yaw >= recode_opponentangle))
//					yaw_angle = eulerAngle.yaw - recode_angle;
//				else
//					yaw_angle = eulerAngle.yaw - recode_angle + 360;
//			}
//			//初始角度小于零
//			else{
//				if(eulerAngle.yaw <= 0 || (eulerAngle.yaw > 0 && eulerAngle.yaw <= recode_opponentangle))
//					yaw_angle = eulerAngle.yaw - recode_angle;
//				else
//					yaw_angle = eulerAngle.yaw - recode_angle - 360;	
//			}	
//		}
//}




