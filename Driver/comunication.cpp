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

		USART_InitStructure.USART_BaudRate   = 115200;
		USART_InitStructure.USART_WordLength = USART_WordLength_8b;
		USART_InitStructure.USART_StopBits   = USART_StopBits_1;
		USART_InitStructure.USART_Parity     = USART_Parity_No;
		USART_InitStructure.USART_HardwareFlowControl =
			USART_HardwareFlowControl_None;
		USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

		USART_Init(USART6, &USART_InitStructure);
		USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);//接收中断

		USART_Cmd(USART6, ENABLE);
		while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) != SET)
			;
}
void UsartConfig()
{
		Uart4_Config();
		Usart3_Config();
		Usart6_Config();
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
void DMA1_Enable(DMA_Stream_TypeDef *DMA_Streamx,u16 ndtr)
{
 
	DMA_Cmd(DMA_Streamx, DISABLE);                     
	
	while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE){}	
		
	DMA_SetCurrDataCounter(DMA_Streamx,ndtr);         
 
	 
	DMA_ClearFlag(DMA1_Stream1 , DMA_FLAG_TCIF1);
	DMA_ITConfig(DMA1_Stream1 , DMA_IT_TC , ENABLE);
	DMA_Cmd(DMA_Streamx, ENABLE);                     
}	
static void DMA_Config(DMA_Stream_TypeDef *DMA_Streamx,u32 chx,u32 par,u32 mar,u16 ndtr)
{
	DMA_InitTypeDef DMA_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1,ENABLE);

    DMA_DeInit(DMA_Streamx);
	
	while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE){}	

	DMA_InitStructure.DMA_Channel            = chx;  
	DMA_InitStructure.DMA_PeripheralBaseAddr = par;
	DMA_InitStructure.DMA_Memory0BaseAddr    = mar;
	DMA_InitStructure.DMA_DIR                = DMA_DIR_MemoryToPeripheral;
	DMA_InitStructure.DMA_BufferSize         = ndtr;
	DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
	DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
	DMA_InitStructure.DMA_Mode               = DMA_Mode_Normal; 
	DMA_InitStructure.DMA_Priority           = DMA_Priority_Medium;
	DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;         
	DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
	DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
	DMA_Init(DMA_Streamx, &DMA_InitStructure);
		
	DMA1_Enable(DMA_Streamx,RxBufSize);
}



uint32_t Uart6_Transmit(uint8_t* buf, uint16_t len)
{
	char* p = (char*)buf;

	if (NULL == buf)
	{
		return 0;
	}

	int sent_byte_count = 0;
	while (len--)
	{
		while (USART_GetFlagStatus(USART6, USART_FLAG_TC) == RESET)
		;
		USART_SendData(USART3, *p++);
		++sent_byte_count;
	}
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
