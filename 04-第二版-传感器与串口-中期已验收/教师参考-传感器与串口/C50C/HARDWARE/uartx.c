/**
  ******************************************************************************
  * @file    uartx.c
  * @brief   串口外设初始化与单字节发送
  *
  * 本文件只做两件事：
  *   1) 把 USART1 / USART2 / USART3 / UART4 的时钟、引脚、中断、波特率配好
  *   2) 提供阻塞式单字节发送函数（uartX_send）
  *
  * 四个串口的初始化套路完全一样，记住下面 6 步，以后换芯片也能照着写：
  *   ① 开时钟：GPIO 端口时钟（AHB1）+ 串口外设时钟（USART1 在 APB2，其余在 APB1）
  *   ② 配复用：GPIO_PinAFConfig() 把引脚映射到对应 USARTx
  *   ③ 配引脚：GPIO_Mode_AF + 推挽 + 上拉 + 50MHz
  *   ④ 配中断：NVIC 优先级（本工程分组为 Group4，即 4 位抢占、0 位子优先级）
  *   ⑤ 配串口：115200 / 8 数据位 / 1 停止位 / 无校验 / 无流控 / 收发模式
  *   ⑥ 开中断 + 使能串口：USART_ITConfig(RXNE) + USART_Cmd(ENABLE)
  *
  * 引脚定义都在 uartx.h 里用宏写好了，想换引脚改头文件即可，本文件不用动。
  ******************************************************************************
  */

#include "uartx.h"

//app按键定义
APP_CONTROL_t appkey;

/**
  * @brief  APP 控制标志位清零
  * @param  p 待初始化的控制结构体指针
  * @note   上电或切换控制模式时调用，避免残留标志导致小车自己动
  */
void APPKey_Param_Init(APP_CONTROL_t *p)
{
	p->DirectionFlag = 0;
	p->ParamSaveFlag = 0;
	p->ParamSendflag = 0;
	p->TurnFlag = 0;
	p->TurnPage = 0;
}

/**************************************************************************
函数功能：串口1初始化
入口参数：无
返 回 值：无
**************************************************************************/
/**
  * @brief  USART1 初始化（PA9=TX / PA10=RX）
  * @param  bound 波特率，本工程传 115200
  * @note   典型用途：与上位机/ROS 通信，同时作为调试串口打印日志
  *         中断优先级：抢占 4 / 子 0 —— 优先级最低，让电机、IMU 等实时任务先跑
  */
void UART1_Init(u32 bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    //对应引脚、对应串口时钟开启
    // ① 时钟：GPIOA(AHB1) + USART1(APB2)，F4 系列串口时钟必须逐个开
    ENABLE_UART1_TX_PIN_CLOCK;
    ENABLE_UART1_RX_PIN_CLOCK;
    ENABLE_UART1_CLOCK;

    //AF初始化
    // ② 把 PA9 映射为 USART1_TX、PA10 映射为 USART1_RX
    GPIO_PinAFConfig(UART1_TX_PORT,UART1_TX_Soure,GPIO_AF_USART1);
    GPIO_PinAFConfig(UART1_RX_PORT,UART1_RX_Soure,GPIO_AF_USART1);

    //对应引脚端口初始化
    // ③ TX 引脚：复用模式 + 推挽输出 + 50MHz（推挽才能输出完整高低电平）
    GPIO_InitStructure.GPIO_Pin = UART1_TX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART1_TX_PORT, &GPIO_InitStructure);

    // ③ RX 引脚：同样是复用模式，配上拉可避免悬空时收到乱码
    GPIO_InitStructure.GPIO_Pin = UART1_RX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART1_RX_PORT, &GPIO_InitStructure);

    //UsartNVIC配置
    // ④ 中断配置：优先级分组是 Group4，所以只有抢占优先级有效，子优先级写 0
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    //抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= 4;
    //子优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    //IRQ通道使能
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    
    //根据指定的参数初始化VIC寄存器
    NVIC_Init(&NVIC_InitStructure);

    //USART 初始化设置
    // ⑤ 串口参数：8-N-1，无流控，收发都用
    USART_InitStructure.USART_BaudRate = bound; //串口波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; //字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1; //一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; //无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
    USART_Init(USART1, &USART_InitStructure); //初始化串口1

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); //开启串口接受中断（只开接收，发送用轮询）
    USART_Cmd(USART1, ENABLE);                     //使能串口1
}

/**************************************************************************
函数功能：串口1发送数据
入口参数：要发送的数据
返 回 值：无
**************************************************************************/
/**
  * @brief  USART1 发送 1 字节（阻塞方式）
  * @param  data 要发送的字节
  * @note   直接操作寄存器比调库函数快：先写 DR 启动发送，
  *         再等 SR 的 bit6（TC，发送完成）置 1 才返回。
  *         这正是 main 里为什么要先等 TC 再拉 RS485 DE 引脚的原因。
  */
void uart1_send(u8 data)
{
    USART1->DR = data;
    while((USART1->SR&0x40)==0);   // 0x40 = USART_FLAG_TC，等这个字节彻底发出去
}


/**************************************************************************
函数功能：串口3初始化
入口参数：无
返 回 值：无
**************************************************************************/
/**
  * @brief  USART3 初始化（PB10=TX / PB11=RX）
  * @param  bound 波特率，本工程传 115200
  * @note   默认与 ROS 端通信的主控串口；抢占优先级 0，是四个串口里最高的
  */
void UART3_Init(u32 bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    //对应引脚、对应串口时钟开启
    ENABLE_UART3_TX_PIN_CLOCK;
    ENABLE_UART3_RX_PIN_CLOCK;
    ENABLE_UART3_CLOCK;

    //AF初始化
    GPIO_PinAFConfig(UART3_TX_PORT,UART3_TX_Soure,GPIO_AF_USART3);
    GPIO_PinAFConfig(UART3_RX_PORT,UART3_RX_Soure,GPIO_AF_USART3);

    //对应引脚端口初始化
    GPIO_InitStructure.GPIO_Pin = UART3_TX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART3_TX_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = UART3_RX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART3_RX_PORT, &GPIO_InitStructure);

    //UsartNVIC配置
    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    //抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= 0;   // 最高优先级：ROS 控制指令不能延迟
    //抢占优先级（原注释笔误，这里其实是子优先级）
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    //IRQ通道使能
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    
    //根据指定的参数初始化VIC寄存器
    NVIC_Init(&NVIC_InitStructure);

    //USART 初始化设置
    USART_InitStructure.USART_BaudRate = bound; //串口波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; //字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1; //一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; //无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
    USART_Init(USART3, &USART_InitStructure);      //初始化串口3

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE); //开启串口接受中断
    USART_Cmd(USART3, ENABLE);                     //使能串口3
}

/**************************************************************************
函数功能：串口3发送数据
入口参数：要发送的数据
返 回 值：无
**************************************************************************/
/**
  * @brief  USART3 发送 1 字节（阻塞方式）
  * @param  data 要发送的字节
  */
void uart3_send(u8 data)
{
    USART3->DR = data;
    while((USART3->SR&0x40)==0);   // 等 TC 置位，确保发送完成
}

/**************************************************************************
函数功能：串口4初始化
入口参数：无
返 回 值：无
**************************************************************************/
/**
  * @brief  UART4 初始化（PC10=TX / PC11=RX）
  * @param  bound 波特率：普通固件 9600，支持无线烧录的固件 230400
  * @note   接蓝牙模块，是手机 APP 遥控、在线调参的通道
  *         抢占优先级 3，低于 USART3、高于 USART1
  */
void UART4_Init(u32 bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    //对应引脚、对应串口时钟开启
    ENABLE_UART4_TX_PIN_CLOCK;
    ENABLE_UART4_RX_PIN_CLOCK;
    ENABLE_UART4_CLOCK;

    //AF初始化
    GPIO_PinAFConfig(UART4_TX_PORT,UART4_TX_Soure,GPIO_AF_UART4);   // 注意是 UART4 不是 USART4
    GPIO_PinAFConfig(UART4_RX_PORT,UART4_RX_Soure,GPIO_AF_UART4);

    //对应引脚端口初始化
    GPIO_InitStructure.GPIO_Pin = UART4_TX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART4_TX_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = UART4_RX_PIN;
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(UART4_RX_PORT, &GPIO_InitStructure);

    //UsartNVIC配置
    NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
    //抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= 3;
    //子优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    //IRQ通道使能
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    
    //根据指定的参数初始化VIC寄存器
    NVIC_Init(&NVIC_InitStructure);

    //USART 初始化设置
    USART_InitStructure.USART_BaudRate = bound; //串口波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; //字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1; //一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; //无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
    USART_Init(UART4, &USART_InitStructure);      //初始化串口4
	
	USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);   //开启串口接受中断（UART4 只收不发，发送靠 printf）
	
    USART_Cmd(UART4, ENABLE);                     //使能串口4
}


/**
  * @brief  USART2 初始化（PA2=TX / PA3=RX）
  * @param  bound 波特率，本工程传 115200
  * @note   专门对接 K210 视觉模块，接收 C10B 格式的巡线/测距数据。
  *         本函数没有用 uartx.h 里的宏，引脚是写死的，改进时建议统一成宏。
  */
void USART2_Init(u32 bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    //对应引脚、对应串口时钟开启
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2,ENABLE);   // USART2 在 APB1 上

    //AF初始化
    GPIO_PinAFConfig(GPIOA,GPIO_PinSource2,GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA,GPIO_PinSource3,GPIO_AF_USART2);

    //对应引脚端口初始化
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;   // PA2 = TX
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;   // PA3 = RX
    GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    //UsartNVIC配置
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    //抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= 3;
    //子优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    //IRQ通道使能
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    
    //根据指定的参数初始化VIC寄存器
    NVIC_Init(&NVIC_InitStructure);

    //USART初始化设置
    USART_InitStructure.USART_BaudRate = bound; //串口波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; //字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1; //一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; //无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
    USART_Init(USART2, &USART_InitStructure);      //初始化串口2（原注释笔误写成串口4）
	
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);   //开启串口接受中断
	
    USART_Cmd(USART2, ENABLE);                     //使能串口2（原注释笔误）
}


/**************************************************************************
函数功能：串口4发送数据
入口参数：要发送的数据
返 回 值：无
**************************************************************************/
/**
  * @brief  UART4 发送 1 字节（阻塞方式）
  * @param  data 要发送的字节
  */
void uart4_send(u8 data)
{
    UART4->DR = data;
    while((UART4->SR&0x40)==0);   // 等 TC 置位，确保发送完成
}
