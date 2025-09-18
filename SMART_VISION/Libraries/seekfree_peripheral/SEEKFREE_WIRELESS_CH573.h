/*********************************************************************************************************************
* COPYRIGHT NOTICE
* Copyright (c) 2018,逐飞科技
* All rights reserved.
* 技术讨论QQ群：一群：179029047(已满)  二群：244861897
*
* 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
* 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
*
* @file				SEEKFREE_WIRELESS_CH573
* @company			成都逐飞科技有限公司
* @author			逐飞科技(QQ3184284598)
* @version			查看doc内version文件 版本说明
* @Software			IAR 8.3 or MDK 5.24
* @Taobao			https://seekfree.taobao.com/
* @date				2020-11-23
* @note
// *************************** 例程硬件连接说明 ***************************
//      模块管脚            单片机管脚
//      RX                  查看SEEKFREE_WIRELESS_CH573.h文件中WIRELESS_CH573_UART_RX宏定义的引脚 默认 D16
//      TX                  查看SEEKFREE_WIRELESS_CH573.h文件中WIRELESS_CH573_UART_TX宏定义的引脚 默认 D17
//      RTS                 查看SEEKFREE_WIRELESS_CH573.h文件中RTS_PIN宏定义的引脚 默认 D26
//      GND                 电源地
//      VCC                 5V电源


********************************************************************************************************************/

#ifndef _SEEKFREE_WIRELESS_CH573_H_
#define _SEEKFREE_WIRELESS_CH573_H_

#include "common.h"

#define WIRELESS_CH573_UART			USART_8												// 无线转串口模块 所使用到的串口
#define WIRELESS_CH573_UART_TX		UART8_RX_D17
#define WIRELESS_CH573_UART_RX		UART8_TX_D16
#define WIRELESS_CH573_UART_BAUD		115200

#define RTS_PIN					D26													// 定义流控位引脚  指示当前模块是否可以接受数据  0可以继续接收  1不可以继续接收


void		wireless_ch573_init	(void);
uint32		wireless_ch573_send_buff(uint8 *buff, uint32 len);

#endif
