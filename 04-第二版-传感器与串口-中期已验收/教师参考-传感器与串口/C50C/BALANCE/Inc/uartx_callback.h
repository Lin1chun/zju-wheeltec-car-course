#ifndef __UARTX_CALLBACK_H
#define __UARTX_CALLBACK_H 

#include "system.h"

//机器人接收控制命令的数据长度
//11 = 帧头(1) + 功能码(1) + 保留(1) + 三轴速度(6) + 校验(1) + 帧尾(1)
#define RECEIVE_DATA_SIZE 11

//机器人接收控制命令的结构体
// 说明：结构体里的 Control_Str 只是"逻辑视角"，方便理解字段含义；
//       真正接收时是逐字节写入 buffer[]，两者共用同一块内存（union 效果）。
typedef struct _RECEIVE_DATA_  
{
	unsigned char buffer[RECEIVE_DATA_SIZE];
	struct _Control_Str_
	{
		unsigned char Frame_Header; //1个字节  帧头 0x7B
		float X_speed;	            //4个字节  注意：实际协议里速度是 2 字节/轴
		float Y_speed;              //4个字节
		float Z_speed;              //4个字节
		unsigned char Frame_Tail;   //1个字节  帧尾 0x7D
	}Control_Str;
}RECEIVE_DATA;


// K210 视觉模块（C10B 协议）双字节帧头
#define C10B_HEAD1 0xCC
#define C10B_HEAD2 0xDD

// 必须 1 字节对齐：结构体要能直接和串口收到的原始字节 memcpy 对应，
// 否则编译器会自动插入填充字节，导致字段错位、数据全乱。
#pragma pack(1)   // 设置对齐模数 n，n可取 1,2,4,8,16...
typedef struct {
	uint8_t Head1;            // [0]  帧头 0xCC
    uint8_t Head2;          // [1]  帧头 0xDD
	uint8_t k210_alive;       // [2]  K210 存活标志（非 0 表示视觉在线）
	uint16_t k210_cx;         // [3~4] 目标中心 X 坐标（小端序）
	uint16_t k210_size;       // [5~6] 目标框大小
	uint16_t distance;        // [7~8] 测距值（单位 mm）
	short temperature;        // [9~10] 温度（有符号）
	uint8_t BCCcheck;         // [11] 校验位（前 11 字节异或）
}C10B_Recvmsg;
#pragma pack()   // 恢复编译器默认对齐（非常重要！别忘恢复）

extern C10B_Recvmsg c10b_recv;

// 内部函数
// 这三个函数在 uartx_callback.c 里定义为 static，头文件里再声明一次是为了
// 保持一致（实际上仅在本文件内可见，属于原位代码风格，不影响编译）
static float XYZ_Target_Speed_transition(u8 High,u8 Low);
static u8 AT_Command_Capture(u8 uart_recv);
static void _System_Reset_(u8 uart_recv);

#endif

