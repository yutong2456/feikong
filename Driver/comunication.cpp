#include "comunication.h"
#include "main.h"


openlog_c<16> oplog;
bool isACKProcessed    = false;
bool ackReceivedByUser = false;
DJI::OSDK::ACK::ErrorCode waitForACK();
static void DMA_Config(DMA_Stream_TypeDef *DMA_Streamx,u32 chx,u32 par,u32 mar,u16 ndtr);
#define RxBufSize 10
u8 Usart3RxData[RxBufSize];


//static void Ano_Usart_Config()
//{
//    GPIO_InitTypeDef GPIO_InitStructure;
//    USART_InitTypeDef USART_InitStructure;
//	
//    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
//    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
//    
//    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
//    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
//    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
//    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
//    GPIO_Init(GPIOC, &GPIO_InitStructure);

//    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_USART3);
//    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_USART3);

//		USART_InitStructure.USART_BaudRate   = 115200;
//		USART_InitStructure.USART_WordLength = USART_WordLength_8b;
//		USART_InitStructure.USART_StopBits   = USART_StopBits_1;
//		USART_InitStructure.USART_Parity     = USART_Parity_No;
//		USART_InitStructure.USART_HardwareFlowControl =
//		USART_HardwareFlowControl_None;
//		USART_InitStructure.USART_Mode = USART_Mode_Rx;

//		USART_Init(USART3, &USART_InitStructure);
// 
//		USART_Cmd(USART3, ENABLE);

//		while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) != SET)
//			;	
//	  DMA_Config(DMA1_Stream1,DMA_Channel_1,(u32)&USART3->DR,(u32)Usart3RxData,RxBufSize);
//	  USART_DMACmd(USART3,USART_DMAReq_Rx,ENABLE);
//}


static void Uart4_Gpio_Config(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;

		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

		GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
		GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
		GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
		GPIO_Init(GPIOC, &GPIO_InitStructure);

		GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4); // tx
		GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4); // rx
}


static void Usart3_Gpio_Config(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;

		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

		GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
		GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
		GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
		GPIO_Init(GPIOB, &GPIO_InitStructure);

		GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3); // tx
		GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3); // rx
	
}
static void Usart6_Gpio_Config(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;

		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

		GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
		GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
		GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
		GPIO_Init(GPIOC, &GPIO_InitStructure);

		GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6); // tx
		GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6); // rx
}

//串口四用于单片机与N3飞控通讯
static void Uart4_Config(void)
{
		Uart4_Gpio_Config();

		RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
		USART_InitTypeDef USART_InitStructure;

		USART_InitStructure.USART_BaudRate   = 230400;
		USART_InitStructure.USART_WordLength = USART_WordLength_8b;
		USART_InitStructure.USART_StopBits   = USART_StopBits_1;
		USART_InitStructure.USART_Parity     = USART_Parity_No;
		USART_InitStructure.USART_HardwareFlowControl =
			USART_HardwareFlowControl_None;
		USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

		USART_Init(UART4, &USART_InitStructure);
		USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);

		USART_Cmd(UART4, ENABLE);

		while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) != SET)
			;
}


static void Usart3_Config(void)
{
		Usart3_Gpio_Config();

		USART_InitTypeDef USART_InitStructure;
		RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

		USART_InitStructure.USART_BaudRate   = 115200;
		USART_InitStructure.USART_WordLength = USART_WordLength_8b;
		USART_InitStructure.USART_StopBits   = USART_StopBits_1;
		USART_InitStructure.USART_Parity     = USART_Parity_No;
		USART_InitStructure.USART_HardwareFlowControl =
			USART_HardwareFlowControl_None;
		USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
		USART_Init(USART3, &USART_InitStructure);
		#if USE_OPENLOG
			USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);
			DMA_Config(DMA1_Stream1,DMA_Channel_1,(u32)&USART3->DR,(u32)Usart3RxData,RxBufSize);
		#elif USE_UPPERMONITOR
			USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
		#endif
	
		USART_Cmd(USART3, ENABLE);
	

		while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) != SET)
			;
}

//串口六用于调试
static void Usart6_Config(void)
{
		Usart6_Gpio_Config();

		USART_InitTypeDef USART_InitStructure;
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);

		USART_InitStructure.USART_BaudRate   = 460800;
		USART_InitStructure.USART_WordLength = USART_WordLength_8b;
		USART_InitStructure.USART_StopBits   = USART_StopBits_1;
		USART_InitStructure.USART_Parity     = USART_Parity_No;
		USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
		USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

		USART_Init(USART6, &USART_InitStructure);
		USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);//接收中断

		USART_Cmd(USART6, ENABLE);
		while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) != SET)
			;
}
void UsartConfig()
{
		Uart4_Config();   //单片机与N3飞控
		Usart3_Config();  
		Usart6_Config();  //调试
}


#ifdef __cplusplus
extern "C" {
#endif 

void UART4_IRQHandler(void)
{
  if (USART_GetFlagStatus(UART4, USART_FLAG_RXNE) == SET)
  {
		USART_ClearFlag(UART4, USART_FLAG_RXNE);
		USART_ClearITPendingBit(UART4, USART_IT_RXNE);
    isACKProcessed = false;
    isFrame = v->protocolLayer->byteHandler(USART_ReceiveData(UART4));
    if (isFrame == true)
    {
		rFrame = v->protocolLayer->getReceivedFrame();
			
      //! Trigger default or user defined callback
      v->processReceivedData(rFrame);

      //! Reset
      isFrame        = false;
      isACKProcessed = true;
    }
  }       
	if (USART_GetFlagStatus(UART4, USART_FLAG_ORE) != RESET)
	{
		  USART_ReceiveData(UART4);
		  USART_ClearFlag(UART4, USART_FLAG_ORE);
	}	
}
#ifdef __cplusplus
}
#endif //__cplusplus
/**
 * @brief  启用DMA1流。
 * 
 * 此函数禁用指定的DMA流，等待其禁用，设置要传输的数据项数，清除传输完成标志，启用传输完成中断，然后重新启用DMA流。
 * 
 * @param  DMA_Streamx: 指向要配置的DMA流的指针。
 * @param  ndtr: 要传输的数据项数。
 * 
 * @note   此函数假定DMA流为DMA1_Stream1。如果使用不同的流，需要相应地修改函数。
 */
void DMA1_Enable(DMA_Stream_TypeDef *DMA_Streamx, u16 ndtr)
{
	// 禁用DMA流
	DMA_Cmd(DMA_Streamx, DISABLE);                     
	
	// 等待DMA流禁用
	while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE){}    
		
	// 设置要传输的数据项数
	DMA_SetCurrDataCounter(DMA_Streamx, ndtr);         
 
	// 清除传输完成标志
	DMA_ClearFlag(DMA1_Stream1, DMA_FLAG_TCIF1);
	// 启用传输完成中断
	DMA_ITConfig(DMA1_Stream1, DMA_IT_TC, ENABLE);
	// 启用DMA流
	DMA_Cmd(DMA_Streamx, ENABLE);                     
}    
/**
 * @brief 配置具有指定参数的DMA流。
 * 
 * 此函数初始化并配置DMA流以进行内存到外设的数据传输。它设置DMA通道、外设基地址、内存基地址、数据方向、缓冲区大小、增量模式、数据大小、传输模式、优先级、FIFO模式、FIFO阈值和突发配置。
 * 
 * @param DMA_Streamx: 指向要配置的DMA流的指针。
 * @param chx: 要使用的DMA通道。
 * @param par: 外设基地址。
 * @param mar: 内存基地址。
 * @param ndtr: 要传输的数据项数。
 * 
 * @note 此函数假定在调用此函数之前DMA时钟已启用且DMA流已禁用。
 * 
 * @retval 无
 */
static void DMA_Config(DMA_Stream_TypeDef *DMA_Streamx,u32 chx,u32 par,u32 mar,u16 ndtr)
{
	DMA_InitTypeDef DMA_InitStructure;
	
	// 启用DMA1时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

	// 复位DMA流
	DMA_DeInit(DMA_Streamx);
	
	// 等待DMA流禁用
	while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE){}    

	// 配置DMA通道
	DMA_InitStructure.DMA_Channel = chx;  
	// 设置外设基地址
	DMA_InitStructure.DMA_PeripheralBaseAddr = par;
	// 设置内存基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mar;
	// 设置数据传输方向为内存到外设
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
	// 设置要传输的数据项数
	DMA_InitStructure.DMA_BufferSize = ndtr;
	// 禁用外设地址增量模式
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	// 启用内存地址增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	// 设置外设数据宽度为字节
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	// 设置内存数据宽度为字节
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
	// 设置DMA模式为普通模式
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; 
	// 设置DMA优先级为中等
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
	// 禁用FIFO模式
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;         
	// 设置FIFO阈值为满
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	// 设置内存突发传输为单次传输
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
	// 设置外设突发传输为单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
	
	// 初始化DMA流
	DMA_Init(DMA_Streamx, &DMA_InitStructure);
	
	// 启用DMA流
	DMA1_Enable(DMA_Streamx, RxBufSize);
}




/**
 * @brief 通过UART6发送字节数组，阻塞阻塞式发送。
 *
 * 此函数从缓冲区发送指定数量的字节数据，通过UART6发送。
 * 它在发送每个字节之前等待传输完成标志位。
 *
 * @param buf 指向包含要发送的数据的缓冲区的指针。
 * @param len 要从缓冲区发送的字节数。
 * @return 实际发送的字节数。
 *
 * @note 如果缓冲区指针为空，函数返回0。
 */
uint32_t Uart6_Transmit(uint8_t* buf, uint16_t len)
{
    // 将传入的缓冲区指针转换为字符指针
    char* p = (char*)buf;

    // 如果缓冲区指针为空，返回0
    if (NULL == buf)
    {
        return 0;
    }

    // 记录已发送的字节数
    int sent_byte_count = 0;

    // 循环发送缓冲区中的每一个字节
    while (len--)
    {
        // 等待直到USART6的传输完成标志位被置位
        while (USART_GetFlagStatus(USART6, USART_FLAG_TC) == RESET);

        // 通过USART6发送当前字节
        USART_SendData(USART6, *p++);
        
        // 递增已发送字节计数
        ++sent_byte_count;
    }

    // 返回实际发送的字节数
    return sent_byte_count;
}
void OpenLogInit()
{
	
	int LogNum = v->protocolLayer->getDriver()->getTimeStamp();
	
	oplog.user_tx_register(Uart6_Transmit);
	uint8_t rx[4] = "12>";
	oplog.OP_RXcallback(rx,4);
	oplog.cd("LOG");
	oplog.Send();
	oplog.new_file("Log_%d.csv",LogNum);
	oplog.Send();
	oplog.write_file(0,"Log_%d.csv",LogNum);	//鍥犱负鏄柊寤虹殑锛岀洿鎺ヨ鐩栧啓
	oplog.Send();
	oplog.record("P_X_Cur,P_X_Tar,P_Y_Cur,P_Y_Tar,P_Z_Cur,P_Z_Tar,S_X_Cur,S_Y_Cur");
}
