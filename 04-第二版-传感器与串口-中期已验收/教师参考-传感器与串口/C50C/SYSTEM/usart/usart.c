#include "usart.h"	
////////////////////////////////////////////////////////////////////////////////// 	 
//如果使用ucos,则包括下面的头文件即可.
#if SYSTEM_SUPPORT_OS
#include "FreeRTOS.h"					//FreeRTOS使用	  
#endif  
 

//////////////////////////////////////////////////////////////////
//加入以下代码,支持printf函数,而不需要选择use MicroLIB	  
#if 1
// 说明：下面这段是 MDK 环境下的 printf 重定向模板
// 关闭半主机模式，避免程序在没接调试器时卡在 BKPT 上
#pragma import(__use_no_semihosting)             
//标准库需要的支持函数                 
struct __FILE 
{ 
	int handle; 
}; 

FILE __stdout;       
//定义_sys_exit()以避免使用半主机模式    
void _sys_exit(int x) 
{ 
	x = x; 
} 

/**
  * @brief  printf 底层输出函数重定向
  * @note   本工程把 printf 映射到了 UART4（蓝牙/无线烧录口），
  *         所以用 printf 调试时，串口助手要接 UART4，波特率按 system.c 里的配置。
  *         若想改成 USART1 输出，把下面注释掉的两行换上来即可（二选一，别重复）。
  *         这种"等 TC 再发"的写法是阻塞式的，在中断或高频任务里调用会拖慢节拍。
  */
int fputc(int ch, FILE *f)
{ 	
	while((UART4->SR&0X40)==0);//循环发送,直到发送完毕   
	UART4->DR = (u8) ch;      
	return ch;

//	while((USART1->SR&0X40)==0);//循环发送,直到发送完毕   
//	USART1->DR = (u8) ch;      
//	return ch;

}

//任意串口printf
#include "stdarg.h"
uint8_t Ux_TxBuff[256];     //串口x发送缓冲区（全局共用，多任务并发调用不安全）
/**
  * @brief  向指定串口打印格式化字符串
  * @param  USARTx 目标串口，如 USART1
  * @param  format 格式串，用法与 printf 一致
  * @note   实现：可变参数 -> vsprintf 拼进 256 字节缓冲区 -> 逐字节阻塞发送。
  *         注意两点：
  *         1) 缓冲区只有 256 字节，实际输出超过这个长度会溢出/截断，打印长日志要分次；
  *         2) 逐字节 while 等 TC，输出越长占用 CPU 越久，别在中断里调用。
  */
void any_printf(USART_TypeDef* USARTx,char *format,...)
{	
	uint8_t i;                                           //定义for循环用的变量
	
	va_list listdata;                                     //定义一个va_list变量listdata
	va_start(listdata,format);                            //让listdata指向...传入的可变参数
	vsprintf((char *)Ux_TxBuff,format,listdata);          //格式化字符串并保存到Ux_TxBuff
	va_end(listdata);                                     //释放listdata

	for(i=0;i<strlen((const char*)Ux_TxBuff);i++){        //遍历缓冲区，一个字节一个字节地发
		while((USARTx->SR&0x40)==0);                      //等上一个字节发送完成
		USARTx->DR = Ux_TxBuff[i];
			
	}
	while((USARTx->SR&0x40)==0);	     //等最后一个字节发送完成再退出函数
}

#endif
 
#if EN_USART1_RX   //如果使能了接收
//串口1中断服务程序
//注意,读取USARTx->SR能避免莫名其妙的错误   	
u8 USART_RX_BUF[USART_REC_LEN];     //接收缓冲,最大USART_REC_LEN个字节.
//接收状态
//bit15，	接收完成标志
//bit14，	接收到0x0d
//bit13~0，	接收到的有效字节数目
u16 USART_RX_STA=0;       //接收状态标记	

//初始化IO 串口1 
//bound:波特率
/**
  * @brief  最简版串口 1 初始化（正点原子例程模板，本工程实际未使用）
  * @note   功能与 HARDWARE/uartx.c 里的 UART1_Init() 完全重复，
  *         工程真正调用的是 uartx.c 那个（见 USER/system.c 的 systemInit）。
  *         这里保留只是为了兼容老例程，改串口配置时别改错文件。
  */
void uart_init(u32 bound){
	//GPIO端口设置
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);//使能USART1时钟
 
	//串口1对应引脚复用映射
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1); //GPIOA9复用为USART1
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1); //GPIOA10复用为USART1
	
	//USART1端口配置
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10; //GPIOA9与GPIOA10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化PA9，PA10

   //USART1 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
	USART_Init(USART1, &USART_InitStructure); //初始化串口1
	
	USART_Cmd(USART1, ENABLE);  //使能串口1 
	
	//USART_ClearFlag(USART1, USART_FLAG_TC);
	
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);//开启相关中断

	//Usart1 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3;//抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority =3;		//子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器


	
}
#endif




 

