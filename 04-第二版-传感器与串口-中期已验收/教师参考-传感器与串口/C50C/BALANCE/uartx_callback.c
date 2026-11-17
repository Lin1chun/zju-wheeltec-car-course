/**
  ******************************************************************************
  * @file    uartx_callback.c
  * @brief   串口中断服务与协议解析实现
  *
  * 说明：本文件是整车的"串口通信大脑"，四个串口的中断服务函数都在这里，
  *       是上位机/遥控端 到 小车主控之间数据链路的接收端。
  *
  * 串口资源分配（引脚与波特率见 uartx.h / system.c）：
  *   串口    引脚        波特率    用途
  *   USART1  PA9 / PA10  115200    上位机/ROS 控制 + printf 调试
  *   USART3  PB10 / PB11 115200    ROS 端控制（默认主控口）
  *   UART4   PC10 / PC11 9600      蓝牙 APP 遥控 + 无线烧录
  *                       或 230400 （由 VECT_TAB_OFFSET 决定）
  *   USART2  PA2 / PA3   115200    K210 视觉模块（C10B 协议）
  *
  * 两种通信协议：
  *   1) 运动控制帧（11 字节，0x7B 帧头 / 0x7D 帧尾 / BCC 异或校验）
  *      USART1、USART3 走这一套，见 UartxControll_Callback()
  *   2) K210 视觉帧（C10B 协议，0xCC 0xDD 双帧头 / BCC 校验）
  *      USART2 专用，见 USART2_IRQHandler()
  ******************************************************************************
  */

#include "uartx_callback.h"
#include "data_task.h"

// 串口控制指令接收缓冲区（全局，供 UartxControll_Callback 逐字节填充）
RECEIVE_DATA Receive_Data;

/**
  * @brief  通用 BCC 校验和计算（逐字节异或）
  * @param  data   待校验数据首地址
  * @param  length 参与校验的字节数
  * @retval 异或结果
  * @note   BCC = data[0] 与 data[1] ... 一直到 data[length-1] 逐字节异或
  *         发送端与接收端必须用同一段数据、同一长度计算，结果才能对上。
  */
unsigned char calculateBCC(const unsigned char *data, uint16_t length) {
    unsigned char bcc = 0;
	  uint16_t i =0;
    for (i = 0; i < length; i++) {
        bcc ^= data[i];
    }
    return bcc;
}

/**************************************************************************
函数功能：接收串口命令用于控制机器人运动
入口参数：哪一个串口，接收到的数据
返回  值：无
**************************************************************************/
/**
  * @brief  运动控制帧解析（逐字节状态机）
  * @param  USARTx        数据来自哪个串口（USART1 或 USART3）
  * @param  Usart_Receive 本次收到的 1 个字节
  * @note   帧格式（共 11 字节）：
  *          字节索引   0     1      2     3~4     5~6     7~8     9     10
  *          含义      帧头  功能码  保留  Vx速度  Vy速度  Vz速度  BCC   帧尾
  *          取值      0x7B  0~3         高字节在前、小端                  0x7D
  *
  *         校验 = buffer[2] 到 buffer[8] 共 9 字节的异或；
  *         速度单位为 mm/s，高低字节拼成 short 后除以 1000 得到 m/s。
  *
  *         buffer[1] 功能码含义：
  *           0 表示普通运动控制（手动遥控 / ROS 速度指令）
  *           1 表示上层导航控制（开启自动回充，导航状态由标志位判断）
  *           2 表示阿克曼车型的导航控制
  *           3 表示红外对接控制（回充桩对接阶段的精细速度）
  */
static void UartxControll_Callback(USART_TypeDef* USARTx,uint8_t Usart_Receive)
{
	// Count     ：当前已收字节数（即帧内偏移）
	// Last_Uartx：上一次处理数据的串口，用于判断是否切换了数据源
	static uint16_t Count = 0;
	static USART_TypeDef* Last_Uartx;
	
	//禁止多串口同时共用函数,一个时间只能有一个接口对机器人进行控制.
	//说明：USART1 与 USART3 共用这一个解析器，若中途换了串口，
	//      原来的半帧数据就作废（清 Count），避免两个口的数据拼成一帧。
	if( USARTx != Last_Uartx && Count!=0 )
	{
		Count = 0;
	}
	Last_Uartx = USARTx;
	
	//串口数据填入数组（先存后判断，因为 Count 还未自增）
	Receive_Data.buffer[Count]=Usart_Receive;

	// 确保数组第一个数据为FRAME_HEADER
	// 帧同步逻辑：只有收到 0x7B 才认为一帧开始（Count 为 0 时）；
	// 已在帧内（Count>0）则不管内容是什么都继续收，最后靠帧尾 + 校验兜底。
	if(Usart_Receive == FRAME_HEADER||Count>0)
		Count++;
	else
		Count=0;

	if (Count == 11) //验证数据包的长度
	{
		Count=0; //为串口数据重新填入数组做准备

		// 第 1 关：帧尾校验
		if(Receive_Data.buffer[10] == FRAME_TAIL) //验证数据包的帧尾
		{
			//数据异或位校验计算，模式0是发送数据校验
			// 第 2 关：BCC 校验（buffer[9] 存的是 buffer[2] 到 buffer[8] 的异或结果，共 9 字节）
			if(Receive_Data.buffer[9] ==Check_BCC(Receive_Data.buffer,9))
			{	
				//串口、CAN控制命令丢失计数清零
				//有合法控制帧进来，说明通信正常，超时丢帧计数归零
				robot_control.command_lostcount = 0;

				if(Receive_Data.buffer[1]==0)
				{
					//根据串口的不同来确定是什么控制方式
					// 功能码 0：普通速度控制，按串口来源切换控制模式
					       if(USARTx==USART1) Set_Control_Mode(_USART_Control);  // 上位机串口控制
					else if( USARTx==USART3 ) Set_Control_Mode(_ROS_Control);     // ROS 端控制
					
					charger.AllowRecharge = 0;  // 收到手动速度指令，说明人在遥控，关闭自动回充

					// 从串口数据求三轴目标速度， 单位m/s
					// 每轴 2 字节（高字节在前），拼成 16bit 有符号数后换算成 m/s
					robot_control.Vx = XYZ_Target_Speed_transition(Receive_Data.buffer[3],Receive_Data.buffer[4]);
					robot_control.Vy = XYZ_Target_Speed_transition(Receive_Data.buffer[5],Receive_Data.buffer[6]);
					robot_control.Vz = XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
					
					#if defined AKM_CAR 
					// 阿克曼车型将Z轴速度转换为阿克曼左前轮转角,最终再输入到运动学逆解中控制小车.
					// 阿克曼车不能原地转向，Z 轴角速度需先折算成前轮转角
					robot_control.Vz = Akm_Vz_to_Angle( robot_control.Vx , robot_control.Vz );
					#endif
				}
				else if( Receive_Data.buffer[1]==1 || Receive_Data.buffer[1]==2 )
				{
					//开启自动回充
					// 功能码 1 或 2：上层导航接管，允许自动回充
					charger.AllowRecharge = 1;
					
					//阿克曼机器人通过标志位判断导航控制
					#if defined AKM_CAR
						// 阿克曼：功能码 2 表示导航行走，1 表示非导航
						if(Receive_Data.buffer[1]==2) charger.NavWalk=1; 
						else charger.NavWalk=0;
					
					//普通车型通过红外标志位判断是否使用导航控制
					#else
						// 其他车型：功能码 1 且未检测到红外信号（RED_STATE 为 0）才进入导航行走
						if(Receive_Data.buffer[1]==1 && charger.RED_STATE==0) charger.NavWalk = 1; 
					#endif
					
					//从串口数据求三轴目标速度，单位m/s
					// 注意：这里写入的是 charger.Up_ 系列（导航目标速度），不是 robot_control
					charger.Up_MoveX = XYZ_Target_Speed_transition(Receive_Data.buffer[3],Receive_Data.buffer[4]);
					charger.Up_MoveY = XYZ_Target_Speed_transition(Receive_Data.buffer[5],Receive_Data.buffer[6]);
					charger.Up_MoveZ = XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
					
					#if defined AKM_CAR 
					//阿克曼车型将Z轴速度转换为阿克曼左前轮转角,最终再输入到运动学逆解中控制小车.
					charger.Up_MoveZ = Akm_Vz_to_Angle( charger.Up_MoveX , charger.Up_MoveZ );
					#endif

				}
				else if( Receive_Data.buffer[1]==3 )
				{
					// 设置红外对接的速度大小，单位m/s
					// 功能码 3：回充桩对接阶段用，单独存到 Dock_ 系列变量里
					charger.Dock_MoveX = XYZ_Target_Speed_transition(Receive_Data.buffer[3],Receive_Data.buffer[4]);
					charger.Dock_MoveY = XYZ_Target_Speed_transition(Receive_Data.buffer[5],Receive_Data.buffer[6]);
					charger.Dock_MoveZ = XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
				}
			}
		}
	}
}

//============================================================================
//                          K210 视觉模块通信（USART2）
//============================================================================

// 解析完成后的 K210 数据（供 balance_task / show_task 使用）
C10B_Recvmsg c10b_recv={0};
// 一帧的固定长度，由结构体大小决定（#pragma pack(1) 保证不带填充，共 12 字节）
const uint8_t c10b_datalen = sizeof(C10B_Recvmsg);
// 接收过程中的原始字节缓存
uint8_t c10b_buffer[c10b_datalen];
// 通信超时计数：每进一次 balance_task 就加 1，收到合法帧就清零
uint32_t c10b_active_cnt = 0;
// 数据有效标志：1 表示最近收到过合法帧（未被判定为掉线）
uint8_t c10b_active_flag=0;
volatile uint8_t check1=0;
volatile uint8_t check2=0;

/**
  * @brief  USART2 中断服务函数：接收 K210 视觉模块数据（C10B 协议）
  * @note   协议格式（12 字节，小端序，见 uartx_callback.h 的 C10B_Recvmsg）：
  *         [0]0xCC [1]0xDD   双字节帧头
  *         [2]      k210_alive   K210 存活标志
  *         [3~4]    k210_cx      目标中心 X 坐标（uint16）
  *         [5~6]    k210_size    目标框大小     （uint16）
  *         [7~8]    distance     测距值         （uint16，mm）
  *         [9~10]   temperature  温度           （short）
  *         [11]     BCC 校验（前 11 字节异或）
  *
  *         实现方式：两状态状态机
  *           sm 为 0 表示找帧头（要求连续两字节 0xCC、0xDD）
  *           sm 为 1 表示顺序填满缓冲区，长度到了再校验
  */
void  USART2_IRQHandler(void)
{
    u8 Usart_Receive;
	static uint8_t Last_Recv;   // 上一个字节，用于识别双字节帧头
	static uint8_t recv_cnt=0;  // 当前帧已收字节数
	static uint8_t sm = 0;      // 状态机状态：0-找帧头 1-收数据
	
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
    {
        Usart_Receive = USART_ReceiveData(USART2);//Read the data //读取数据
        // 读 DR 即自动清除 RXNE 标志，无需手动清

		switch( sm )
		{
			case 0:
				// 要求"上一字节是 0xCC、本字节是 0xDD"才认为帧头成立，
				// 这样能滤掉数据区里偶然出现的单个 0xCC
				if( Usart_Receive==C10B_HEAD2 && Last_Recv==C10B_HEAD1 )
				{
					sm=1;
					c10b_buffer[0]=C10B_HEAD1;
					c10b_buffer[1]=C10B_HEAD2;
					recv_cnt=2;
				}
				break;
			case 1:
				// 顺序填充缓冲区
				c10b_buffer[recv_cnt++] = Usart_Receive;
				if( recv_cnt == c10b_datalen )   // 整帧收齐
				{
					sm=0;   // 回到找帧头状态，准备下一帧
					// 校验最后一字节是否为前面数据的 BCC
					if( c10b_buffer[c10b_datalen-1] == calculateBCC(c10b_buffer,c10b_datalen-1) )
					{
						c10b_active_cnt=0;      // 收到合法帧，超时计数清零
						c10b_active_flag=1;     // 标记数据有效
						//拷贝：整体拷到 c10b_recv，业务层直接按字段取值
						memcpy(&c10b_recv,c10b_buffer,c10b_datalen);
					}
				}
				break;
		}
		Last_Recv = Usart_Receive;  // 记录本次字节供下次识别帧头
    }
}

/**************************************************************************
函数功能：串口1接收中断
入口参数：无
返 回 值：无
**************************************************************************/
/**
  * @brief  USART1 接收中断：上位机 / ROS 速度控制入口
  * @note   流程：读字节 -> 启动保护期判断 -> 交给统一的帧解析器
  */
int USART1_IRQHandler(void)
{
    u8 Usart_Receive;

    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
    {
        Usart_Receive = USART_ReceiveData(USART1);//Read the data //读取数据
		
		// Data is not processed until 25 seconds after startup
		//上电 CONTROL_DELAY 前不处理数据
		// 作用：开机自检/参数初始化期间屏蔽上位机指令，防止小车乱动
		// 注意：SysVal.Time_count 单位是 ms，CONTROL_DELAY 见 USER/system.h
        if(SysVal.Time_count<CONTROL_DELAY)
            return 0;	//前期不处理中断

		//交给串口控制回调函数解析
        UartxControll_Callback(USART1,Usart_Receive);
    }
    return 0;
}
/**************************************************************************
函数功能：串口4接收中断
入口参数：无
返 回 值：无
**************************************************************************/
// K210 视觉 PID 相关参数（由 APP 调试界面在线修改）
extern uint16_t K210_MoveX ;
extern uint16_t K210_Kp ;
extern uint16_t K210_Kd ;
extern uint16_t K210_target ;
extern uint16_t K210_aviod;

/**
  * @brief  UART4 接收中断：蓝牙 APP 遥控 + 无线烧录指令 + APP 在线调参
  * @note   这是最"重"的一个中断，一共承担四件事：
  *         1. 识别 "reset" 字符串，软复位跳 BootLoader，配合无线烧录
  *         2. 抓取蓝牙模块的 AT 上报（+CONNECTED 等）并丢弃，不当作控制指令
  *         3. 解析 APP 按键（0x41~0x48 摇杆、0x58/0x59 加减速等）
  *         4. 解析 {...} 包裹的 APP 调参帧，在线改速度/PID/偏置系数
  */
int UART4_IRQHandler(void)
{
    int Usart_Receive;
    if(USART_GetITStatus(UART4, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
    {
        // Flag_PID：调参帧状态 0-空闲 1-正在采集 2-收到结束符开始解析
        // i：采集到的字节数；j：解析循环变量
        // Receive[]：APP 调参帧原始字节缓存
        // Last_Usart_Receive：上一字节，用于识别"连按两次"动作
        // Data：解析出来的数值
        static u8 Flag_PID,i,j,Receive[50],Last_Usart_Receive;
        static float Data;

        Usart_Receive=UART4->DR; //Read the data //读取数据（读 DR 顺带清 RXNE）
		
		// 软件复位上位机系统,用于BootLoader烧录程序
		// 收到完整的 "reset" 五个字符就 NVIC_SystemReset()
        _System_Reset_(Usart_Receive);


		//上电 10 秒前不处理数据（屏蔽开机阶段蓝牙模块的初始化输出）
        if(SysVal.Time_count<CONTROL_DELAY)
            return 0;
		
		// 过滤APP连接和断开时的AT指令,防止误判
		// 蓝牙模块会在连接/断开时主动吐 "+CONNECTED\r\n" 之类的字符串，
		// 这里返回 1 表示"这一字节属于 AT 上报"，直接 return，不参与后续解析
        if(AT_Command_Capture(Usart_Receive)) return 1;

		//The APP controls the flag position 1 and the other flag position 0
		//上电10秒之后，按下APP前进键进入APP控制模式
		// 连续收到两个 0x41（前进键）且当前不是 APP 模式，才切入 APP 控制
        if(Usart_Receive==0x41&&Last_Usart_Receive==0x41&&(Get_Control_Mode(_APP_Control))==0)
            Set_Control_Mode(_APP_Control);

        Last_Usart_Receive=Usart_Receive;

        //进入APP转向控制界面
        // 0x4B 为进入转向页；0x49 / 0x4A 为返回摇杆页
        if(Usart_Receive==0x4B)
            appkey.TurnPage = 1;
        else if(Usart_Receive==0x49||Usart_Receive==0x4A)
            appkey.TurnPage = 0;

        if( 0 == appkey.TurnPage )
        {
            // APP摇杆控制界面命令
            // 0x41~0x48 是八个方向键，减 0x40 后得到 1~8 的方向编号
            if(Usart_Receive>=0x41&&Usart_Receive<=0x48)
            {
                appkey.DirectionFlag=Usart_Receive-0x40;
            }
            else	if(Usart_Receive<=8)   // 兼容直接下发 1~8 编号的版本
            {
                appkey.DirectionFlag=Usart_Receive;
            }
            else  appkey.DirectionFlag=0;   // 其他字节视为松开摇杆
        }
        else if( 1 == appkey.TurnPage )
        {
            // APP转向控制界面命令
            // 转向页只有左转/右转两个动作，外加前进后退
            if     (Usart_Receive==0x43) appkey.TurnFlag = 2; //Right rotation //向右转
            else if(Usart_Receive==0x47) appkey.TurnFlag = 1; //Left rotation  //向左转
            else                         appkey.TurnFlag = 0;

            if     (Usart_Receive==0x41||Usart_Receive==0x45) appkey.DirectionFlag=Usart_Receive-0x40;
            else  appkey.DirectionFlag=0;
        }

        if(Usart_Receive==0x58)  robot_control.rc_speed+=100; //Accelerate the keys, +100mm/s //加速按键，+100mm/s
        if(Usart_Receive==0x59)  robot_control.rc_speed-=100; //Slow down buttons,   -100mm/s //减速按键，-100mm/s

        //下面是和APP调试界面通讯
        // 0x7B 是 '{' 调参帧起始，0x7D 是 '}' 结束，中间是 ASCII 明文
        if(Usart_Receive==0x7B) Flag_PID=1;   //The start bit of the APP parameter instruction //APP参数指令起始位
        if(Usart_Receive==0x7D) Flag_PID=2;   //The APP parameter instruction stops the bit    //APP参数指令停止位
		
		// 单字符快捷操作
        if( Usart_Receive=='b' ) charger.AllowRecharge = !charger.AllowRecharge;   // b：自动回充开关
		else if( Usart_Receive=='a' )                                             // a：K210 与 APP 模式切换
		{
			static uint8_t flag=0;
			flag=!flag;
			if( flag ) Set_Control_Mode(_K210_Control);
			else Set_Control_Mode(_APP_Control);
		}			
        else if(Usart_Receive=='m'  )                                             // m：OLED 翻页
        {
            oled.page++;
            if(oled.page>oled.MAX_PAGE) oled.page=1;
        }

        if(Flag_PID==1) //Collect data //采集数据
        {
            // 注意：这里把 0x7B 也一起存了，所以 Receive[0] 固定是 '{'
            Receive[i]=Usart_Receive;
            i++;
        }
        if(Flag_PID==2) //Analyze the data //解析数据
        {
            if(Receive[3]==0x50) 	 appkey.ParamSendflag = 1; //发送数据到app显示
            else if( Receive[3]==0x57 ) appkey.ParamSaveFlag = 1; //保存参数到stm32 flash

            // ---------- 单参数调参帧：形如 {P10} 这种格式 ----------
            // Receive[1] 是参数标识符，Receive[3] 起是 ASCII 数字
            else  if(Receive[1]!=0x23)
            {
                // 把 "123" 这类 ASCII 数字串按位累加成数值
                // pow(10, i-j) 实现按位加权：从高位往低位
                // 例：收了 {、K、1、0、} 五个字节（i 为 5），j 从 5 递减到 4，
                //     分别取 Receive[4]、Receive[3]，权重 10 的 1 次方、10 的 0 次方
                for(j=i; j>=4; j--)
                {
                    Data+=(Receive[j-1]-48)*pow(10,i-j);
                }
                // Receive[1] 决定改哪个参数
                switch(Receive[1])
                {
					case 0x30: robot_control.rc_speed = Data ; break; //修改机器人的遥控速度
					//PID参数设置
					case 0x31:
						Set_Robot_PI_Param(Data,-1);/* 使用-1表示这个参数不修改 */
						break;
					case 0x32:
						Set_Robot_PI_Param(-1,Data);/* 使用-1表示这个参数不修改 */
						break;
					
					case 0x33: K210_MoveX = Data ; break; 
					case 0x34: K210_Kp = Data ;  break;         
					case 0x35: K210_Kd = Data;  break;        
					case 0x36: K210_target = Data; break;                
					case 0x37: K210_aviod = Data;break;                
					case 0x38: robot_control.LineDiffParam = Data; break;       
                }
            }
            // ---------- 批量调参帧：形如 {#a:b:c:...}，一次下发全部参数 ----------
            else if( Receive[1]==0x23 ) //APP上点击"发送数据"，批量下发
            {
                float num;
                u8 dataIndex=0;
                float dataArray[9];

                if( i<=50 ) //数据在可接受范围
                {
                    Receive[i]='}'; //补上帧尾，保证下面的循环一定能找到结束标志

                    // 逐字符扫描：数字累加成 num，遇到 ':' 就把 num 存进数组并清零
                    for(u8 kk=0; Receive[kk]!='}'; kk++)
                    {
                        if( Receive[kk]>='0' && Receive[kk]<='9' )
                        {
                            num = num*10 + ( Receive[kk] - '0' );
                        }
                        else if( Receive[kk]==':' )
                        {
                            dataArray[dataIndex++] = num;
                            num = 0;
                        }

                    }
                    //存入最后一个参数（最后一段后面没有 ':'）
                    dataArray[dataIndex] = num;

                    //数据赋值
                    robot_control.rc_speed = dataArray[0];

                    //kp和ki
                    Set_Robot_PI_Param(dataArray[1],dataArray[2]);
					
					//K210巡线参数
                    K210_MoveX = dataArray[3];
                    K210_Kp = dataArray[4];
                    K210_Kd = dataArray[5];
                    K210_target = dataArray[6];
					K210_aviod = dataArray[7];
					
					//偏置系数
					robot_control.LineDiffParam = dataArray[8];
					
                    //告诉APP把修改后的数据显示出来
                    appkey.ParamSendflag=1;
                }
            }

            //相关标志位清零
            // 注意：清零放在这里，意味着每收到一个帧尾都会触发一次解析收尾
            Flag_PID=0;
            i=0;
            j=0;
            Data=0;
            memset(Receive, 0, sizeof(u8)*50); //Clear the array to zero//清空数组
        }
		
		// 把遥控调速的值限制在最小值和最大值之间
		// 每收一个字节都做一次限幅，保证 rc_speed 始终合法
		robot_control.rc_speed = target_limit_float(robot_control.rc_speed,0,robot_control.limt_max_speed*1000);
		
		//控制偏置在范围内（0~100）
		robot_control.LineDiffParam = robot_control.LineDiffParam > 100 ? 100 : robot_control.LineDiffParam;
    }
    return 0;
}
/**************************************************************************
函数功能：串口3接收中断
入口参数：无
返 回 值：无
**************************************************************************/
/**
  * @brief  USART3 接收中断：ROS 端控制入口
  * @note   与 USART1 逻辑完全一致，只是控制模式标记为 _ROS_Control
  */
int USART3_IRQHandler(void)
{
    u8 Usart_Receive;

    if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
    {
        Usart_Receive = USART_ReceiveData(USART3);//Read the data //读取数据

		//上电10秒前不处理数据
        if(SysVal.Time_count<CONTROL_DELAY)
            return 0;

		//交给串口控制回调函数解析
        UartxControll_Callback(USART3,Usart_Receive);
    }
    return 0;
}

/**************************************************************************
函数功能：将两个8位数据的高8位和低8位组合成一个short类型数据后，再按单位还原
入口参数：8位高、8位低
返回  值：机器人X/Y/Z轴的目标速度
**************************************************************************/
/**
  * @brief  速度字节还原：2 字节(mm/s) 转成 浮点(m/s)
  * @param  High 高字节
  * @param  Low  低字节
  * @retval 目标速度，单位 m/s
  * @note   transition 定义为 short（有符号），这样负速度（后退）也能正确还原：
  *         ((High<<8)+Low) 先拼成 16 位，用 short 接收时按补码解释符号。
  *         单位换算是手工拆的：整数部分 + 小数部分，避开浮点除法。
  *         约定：发送端把 m/s 乘 1000 转成 mm/s 再发送。
  */
static float XYZ_Target_Speed_transition(u8 High,u8 Low)
{
    //Data conversion intermediate variable
    //数据转换的中间变量
    // 注意必须是有符号 short，否则 0xFFxx 会被当成 65407 这种大正数
    short transition;

    //高8位和低8位整合成一个16位的short数据
    //The high 8 and low 8 bits are integrated into a 16-bit short data
    transition=((High<<8)+Low);
    return
        transition/1000+(transition%1000)*0.001; //Unit conversion, mm/s->m/s //单位转换, mm/s->m/s
}


//过滤AT指令抓包，防止指令干扰正常的串口数据通讯
/**
  * @brief  蓝牙 AT 上报过滤（匹配 "+..." 开头的模块主动上报）
  * @param  uart_recv 本次收到的字节
  * @retval 1 表示该字节属于 AT 上报、应丢弃；0 表示正常数据、放行
  * @note   背景：HM-10/JDY 之类的蓝牙串口模块在连接、断开、可配对时会
  *         主动往串口吐字符串，这些字符如果按 ASCII 去解控制指令，
  *         极容易误触发（比如 a、b、m 都在下面的快捷指令表里）。
  *
  *         实现思路：用"指针 + 行号"逐字符比对上报表，匹配成功就吞掉；
  *         不匹配立刻复位，把这一字节当正常数据处理。
  */
static u8 AT_Command_Capture(u8 uart_recv)
{
    /*
    蓝牙连接时发送的字符串00:11:22:33:44:55为蓝牙的MAC地址
    +CONNECTING<<00:11:22:33:44:55\r\n
    +CONNECTED\r\n
    共44个字符

    蓝牙断开时发送的字符串
    +DISC:SUCCESS\r\n
    +READY\r\n
    +PAIRABLE\r\n
    共34个字符
    \r 对应 0x0D
    \n 对应 0x0A
    */

    static u8 pointer = 0; //接收数据时指针记录
    static u8 bt_line = 0; //表示现在在第几行
    static u8 disconnect = 0;  // 断开报文已匹配的字符数
    static u8 connect = 0;     // 连接报文已匹配的字符数

    //断开数据
    static char* BlueTooth_Disconnect[3]= {"+DISC:SUCCESS\r\n","+READY\r\n","+PAIRABLE\r\n"};

    //初始化数据（MAC 地址位用 0 占位，实际地址各不相同）
    static char* BlueTooth_Connect[2]= {"+CONNECTING<<00:00:00:00:00:00\r\n","+CONNECTED\r\n"};


    //如果标识符是开始的（使用时需要减 1）
    // 加号是所有上报报文的第一个字符：一旦收到它就进入抓包模式，
    // 并把断开、连接报文的匹配计数各加 1
    if(uart_recv=='+')
    {
        bt_line++,pointer=0; //收到加号则表示切换了报文的行
        disconnect++,connect++;
        return 1;//抓包成功，禁止后续处理
    }

    if(bt_line!=0)
    {
        pointer++;

        //开始追踪数据是否符合断开的报文（先试断开，因为 DISC 报文优先级更高）
        if(uart_recv == BlueTooth_Disconnect[bt_line-1][pointer])
        {
            disconnect++;
            // 累计到 34 个字符：断开报文完整匹配，复位所有状态
            if(disconnect==34) disconnect=0,connect=0,bt_line=0,pointer=0;
            return 1;//抓包成功，禁止后续处理
        }

        //追踪连接报文 (bt_line==1&&connect>=13)表示已经匹配到MAC地址部分，
        // 因为每块模块的MAC地址不同，所以直接跳过去不比对
        else if(uart_recv == BlueTooth_Connect[bt_line-1][pointer] || (bt_line==1&&connect>=13) )
        {
            connect++;
            // 累计到 44 个字符：连接报文完整匹配，复位
            if(connect==44) connect=0,disconnect=0,bt_line=0,pointer=0;
            return 1;//抓包成功，禁止后续处理
        }

        //在抓包期间收到其他数据，停止抓包
        // 匹配失败说明刚才的加号只是普通数据，立即复位并把本字节放行
        else
        {
            disconnect = 0;
            connect = 0;
            bt_line = 0;
            pointer = 0;
            return 0;//不是禁止数据，可以接收
        }
    }

    return 0;//不是禁止数据，可以接收
}



//软件复位，BootLoader跳转
/**
  * @brief  软复位指令识别（收到 "reset" 五个字符即复位）
  * @param  uart_recv 本次收到的字节
  * @note   典型用途：配合 BootLoader 做无线升级，上位机先发 "reset"，
  *         MCU 软复位后由 BootLoader 接管，再通过蓝牙把新固件传下来。
  *
  *         实现：固定 5 字节滑窗，第一个字节必须是字符 r，后面依次填满再整体比对。
  */
static void _System_Reset_(u8 uart_recv)
{
    static u8 res_buf[5];
    static u8 res_count=0;

    res_buf[res_count]=uart_recv;

    // 只有看到字符 r 才开始计数（res_count 从 0 起步）
    if( uart_recv=='r'||res_count>0 )
        res_count++;
    else
        res_count = 0;

    if(res_count==5)
    {
        res_count = 0;
        //如果收到的是复位字符串"reset"，则执行软件复位
        if( res_buf[0]=='r'&&res_buf[1]=='e'&&res_buf[2]=='s'&&res_buf[3]=='e'&&res_buf[4]=='t' )
        {
            NVIC_SystemReset();//软件重启复位，复位后执行 BootLoader 程序
        }
    }
}

