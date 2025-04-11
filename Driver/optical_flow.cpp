#include "optical_flow.h"
#include "main.h"
#include "data_fusion.h"
#include "SecondButterworthLPF.h"


_Flow  Flow;
float flow_time;
float TIME=0;
float debug_x_dt;
float debug_y_dt;
float debug_x_klaman;
float debug_y_klaman;


static uint8_t rx_data[RX_BUF_NUM];

#define v3 0
#define v32 0
#define v4 1

MeanFilter<5> height_filter; //高度滤波器
SecondOrderButterworthLPF vx_lpf(20, 250); //x方向光流速度滤波器，截止频率15Hz，采样频率250Hz
SecondOrderButterworthLPF vy_lpf(20, 250); //y方向光流速度滤波器，截止频率15Hz，采样频率250Hz

void Optical_Usart_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
	DMA_InitTypeDef   DMA_InitStructure;
	
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
    
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9 , GPIO_AF_USART1); // tx
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1); // rx

	USART_InitStructure.USART_BaudRate            = 500000;
	USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits            = USART_StopBits_1;
	USART_InitStructure.USART_Parity              = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;

	USART_Init(USART1, &USART_InitStructure);
	
	USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
	
	USART_DMACmd(USART1 , USART_DMAReq_Rx , ENABLE);
 
    DMA_DeInit(DMA2_Stream5);
    DMA_InitStructure.DMA_Channel            = DMA_Channel_4;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t) & (USART1->DR);
	DMA_InitStructure.DMA_Memory0BaseAddr    = (uint32_t)rx_data;
	DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralToMemory;
	DMA_InitStructure.DMA_BufferSize         = RX_BUF_NUM;
	DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
	DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Circular;
   	DMA_InitStructure.DMA_Priority           = DMA_Priority_VeryHigh;
	DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
	DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(DMA2_Stream5 , &DMA_InitStructure);
 
    DMA_ClearFlag(DMA2_Stream5 , DMA_FLAG_TCIF5);
	DMA_ITConfig(DMA2_Stream5 , DMA_IT_TC , ENABLE);
	DMA_Cmd(DMA2_Stream5 , ENABLE);
	USART_Cmd(USART1, ENABLE);
}


//�������ݽ��պ����  ���忴�����������ֲ�
#if v3
static void optical_data_analysis(uint8_t *data_buf , uint8_t num)
{
    int8_t	Length = num;
	  uint8_t sum = 0;
	  static uint8_t receiver_flow_flag = 0;
	  static uint8_t _data_len = 0;
	  static uint64_t last_time = 0;
	  
	  while(Length > 0)
		{
			  switch(receiver_flow_flag)
				{
				case 0:	
					  if (data_buf[num - Length] == 0xAA && receiver_flow_flag == 0)
						{
						    receiver_flow_flag = 1;
                Length -= 1;							
						}
						else
						{
							  receiver_flow_flag = 0;
						    Length = 0;	
						}
				    break;
				case 1:		
					  if (data_buf[num - Length] == 0x22 && receiver_flow_flag == 1)
						{
							  receiver_flow_flag = 2;
							  Length -= 1;
						}
						else
						{
							  receiver_flow_flag = 0;
						    Length = 0;	
						}
						break;
				case 2:
					  if (receiver_flow_flag == 2)
						{
							  receiver_flow_flag = 3;
							  Length -= 1;
						}					  
            break;
        case 3:
					  if (data_buf[num - Length] == 0X51 && receiver_flow_flag == 3)
						{
							  receiver_flow_flag = 4;  
						}
						else if (data_buf[num - Length] == 0X52 && receiver_flow_flag == 3)
						{
						    receiver_flow_flag = 5;	
						}
						Length -= 1;
            break;
				case 4:
						_data_len = data_buf[num - Length];	
						for (uint8_t i = num - Length	- 4 ; i < num - Length	+ 16 ; i++)
						{
								 sum += data_buf[i];
						}					
						if (!(sum == data_buf[num - Length + _data_len + 1]))		return;	
						Flow.OF_DX2 = (int16_t)((data_buf[num - Length + 3] << 8)| data_buf[num - Length + 4]);	
						Flow.OF_DY2 = (int16_t)((data_buf[num - Length + 5] << 8)| data_buf[num - Length + 6]);	
						Flow.OF_DX2FIX = (int16_t)((data_buf[num - Length + 7] << 8)| data_buf[num - Length + 8]);	
						Flow.OF_DY2FIX = (int16_t)(data_buf[num - Length + 9] << 8| data_buf[num - Length + 10]);	
						Flow.OF_QUALITY = data_buf[num - Length + 15];
						Flow.DIS_X=(int16_t)(data_buf[num - Length + 11] << 8| data_buf[num - Length + 12]);	
						Flow.DIS_Y=(int16_t)(data_buf[num - Length + 13] << 8| data_buf[num - Length + 14]);	
						flow_time = (v->protocolLayer->getDriver()->getTimeStamp() - last_time) * 0.001f;
						last_time = v->protocolLayer->getDriver()->getTimeStamp();
						Flow.DISTANCE_X += flow_time * Flow.OF_DX2FIX;
						Flow.DISTANCE_Y += flow_time * Flow.OF_DY2FIX;                								
						Length -= _data_len + 2;
						receiver_flow_flag = 0;
            break;						
				case 5:		
						_data_len = data_buf[num - Length];	
						if (data_buf[num - Length + 1] == 0)
						{
								static uint8_t length = 0;
							  //����ʷ����߶����ݣ���仯��
								Flow.OF_ALT = (uint16_t)(data_buf[num - Length + 2]|data_buf[num - Length + 3]);		
								Flow.HISTORY_OF_ALT[length] = Flow.OF_ALT;
								length ++;
								if (length == HISTORY_DATA_LENGTH)
										length = 0;
								Flow.ALT_RATE_OF_CHANGE = abs(Flow.OF_ALT	- Flow.HISTORY_OF_ALT[length]);										
						}
						else if (data_buf[num - Length + 1] == 1)
						{
								Flow.OF_ALT2 = (uint16_t)(data_buf[num - Length + 2]|data_buf[num - Length + 3]);	
						}
						Length -= _data_len + 2;
						receiver_flow_flag = 0;								
            break;
        default:
					  receiver_flow_flag = 0;
				    Length = 0;
            break;					
				} 				
	  }
}


extern "C" void USART1_IRQHandler(void)
{
	  static uint8_t buff_length = 0;
	  if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
	  {
		    USART_ReceiveData(USART1);
		    USART_ClearFlag(USART1, USART_FLAG_ORE);
	  }
	  if (USART_GetITStatus(USART1 , USART_IT_IDLE) != RESET)
		{
			  DMA_Cmd(DMA2_Stream5 , DISABLE);
			  DMA_ClearFlag(DMA2_Stream5 , DMA_FLAG_TCIF5); 
        buff_length = RX_BUF_NUM - DMA_GetCurrDataCounter(DMA2_Stream5);
			  optical_data_analysis(rx_data , buff_length-1);
			  DMA_SetCurrDataCounter(DMA2_Stream5 , 50);
			  DMA_Cmd(DMA2_Stream5 , ENABLE);
        USART_ReceiveData(USART1);			
		}	
}
#endif
#if v32
static uint8_t _datatemp[50];
_ano_of_st ano_of;
static float check_time_ms[3];


void AnoOF_GetOneByte(uint8_t data)
{
	static u8 _data_len = 0,_data_cnt = 0;
	static u8 rxstate = 0;
	
	if(rxstate==0&&data==0xAA)
	{
		rxstate=1;
		_datatemp[0]=data;
	}
	else if(rxstate==1)
	{
		rxstate=2;
		_datatemp[1]=data;
	}
	else if(rxstate==2)
	{
		rxstate = 3;
		_datatemp[2]=data;
	}
	else if(rxstate==3&&data<250)
	{
		rxstate = 4;
		_datatemp[3]=data;
		_data_len = data;
		_data_cnt = 0;
	}
	else if(rxstate==4&&_data_len>0)
	{
		_data_len--;
		_datatemp[4+_data_cnt++]=data;
		if(_data_len==0)
		rxstate = 5;
	}
	else if(rxstate==5)
	{
		rxstate = 6;
		_datatemp[4+_data_cnt++]=data;
	}
	else if(rxstate==6)
	{
		rxstate = 0;
		_datatemp[4+_data_cnt]=data;
		optical_data_analysis(_datatemp,_data_cnt+5);//
	}
	else
	{
		rxstate = 0;
	}

}

static void optical_data_analysis(uint8_t *data , uint8_t len)
{
	u8 check_sum1 = 0,check_sum2 = 0;
	static uint64_t last_time = 0;
	if(*(data+3) != (len-6))	//�ж����ݳ����Ƿ���ȷ
		return;
    for(u8 i=0; i<len-2; i++)
	{
        check_sum1 += *(data+i);
		check_sum2 += check_sum1;
	}
	if((check_sum1 != *(data+len-2)) || (check_sum2 != *(data+len-1)))	//�ж�sumУ��
        return;	
	//================================================================================
	
	if(*(data+2)==0X51)//������Ϣ
	{
		if(*(data+4)==0)//ԭʼ������Ϣ
		{
//			ano_of.of0_dx  		= *(data+6);
//			ano_of.of0_dy 		= *(data+7);
//			ano_of.of_quality  	= *(data+8);

		}
		else if(*(data+4)==1)//�߶��ںϺ������Ϣ
		{
			Flow.OF_DX		= *((s16*)(data+6)) ;
			Flow.OF_DY		= *((s16*)(data+8)) ;
			Flow.OF_QUALITY  	= *(data+10);
			//
			check_time_ms[1] = 0;			
			ano_of.of_update_cnt++;
		}
		else if(*(data+4)==2)//�ߵ��ںϺ������Ϣ
		{
			Flow.OF_DX2		= *((s16*)(data+6)) ;
			Flow.OF_DY2		= *((s16*)(data+8)) ;
			Flow.OF_DX2FIX	= *((s16*)(data+10)) ;
			Flow.OF_DY2FIX	= *((s16*)(data+12)) ;			
			Flow.DISTANCE_X0  = *((s16*)(data+14)) ;
			Flow.DISTANCE_Y0  = *((s16*)(data+16)) ;
			flow_time = (v->protocolLayer->getDriver()->getTimeStamp() - last_time) * 0.001f;
			last_time = v->protocolLayer->getDriver()->getTimeStamp();
			Flow.DISTANCE_X += flow_time * Flow.OF_DX2FIX;
			Flow.DISTANCE_Y += flow_time * Flow.OF_DY2FIX;
			//

		}
	}
	else if(*(data+2)==0X34)//�߶���Ϣ
	{
		Flow.OF_ALT = *((u32*)(data+7)) ;
		Flow.OF_ALT2 = *((u32*)(data+7)) ;
//		if(*((u32*)(data+7)) == 0xFFFFFFFF)
//		{
//			//
//		}
		static uint8_t length = 0;
		Flow.HISTORY_OF_ALT[length] = Flow.OF_ALT;
		length ++;
		if (length == HISTORY_DATA_LENGTH)
				length = 0;
		Flow.ALT_RATE_OF_CHANGE = abs(Flow.OF_ALT	- Flow.HISTORY_OF_ALT[length]);
								
		check_time_ms[2] = 0;
		ano_of.alt_update_cnt++;
	}
	else if(*(data+2)==0X01)//��������
	{
		ano_of.acc_data_x = *((s16*)(data+4)) ;
		ano_of.acc_data_y = *((s16*)(data+6)) ;
		ano_of.acc_data_z = *((s16*)(data+8)) ;
		ano_of.gyr_data_x = *((s16*)(data+10)) ;
		ano_of.gyr_data_y = *((s16*)(data+12)) ;
		ano_of.gyr_data_z = *((s16*)(data+14)) ;
		//shock_sta+16

	}
	else if(*(data+2)==0X04)//��̬��Ϣ
	{
		//��Ԫ����ʽ
		ano_of.quaternion[0] = (*((s16*)(data+4))) *0.0001f ;
		ano_of.quaternion[1] = (*((s16*)(data+6))) *0.0001f ;
		ano_of.quaternion[2] = (*((s16*)(data+8))) *0.0001f ;
		ano_of.quaternion[3] = (*((s16*)(data+10)))*0.0001f ;
	}
}

extern "C" void USART1_IRQHandler(void)
{
	  static uint8_t buff_length = 0;
	  if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
	  {
		    USART_ReceiveData(USART1);
		    USART_ClearFlag(USART1, USART_FLAG_ORE);
	  }
	  if (USART_GetITStatus(USART1 , USART_IT_IDLE) != RESET)
		{
			  DMA_Cmd(DMA2_Stream5 , DISABLE);
			  DMA_ClearFlag(DMA2_Stream5 , DMA_FLAG_TCIF5); 
        buff_length = RX_BUF_NUM - DMA_GetCurrDataCounter(DMA2_Stream5);
//			  optical_data_analysis(rx_data , buff_length-1);
				if(buff_length>1){
					for(int i = 0; i < buff_length ;i++){
						AnoOF_GetOneByte(rx_data[i]);
					}
				}else{
					AnoOF_GetOneByte(*rx_data);
				}
				
			  DMA_SetCurrDataCounter(DMA2_Stream5 , 50);
			  DMA_Cmd(DMA2_Stream5 , ENABLE);
        USART_ReceiveData(USART1);			
		}	
}

#endif
#if v4
void optical_data_analysis(uint8_t *data , uint8_t len)
{				

	int16_t num=0;
	uint8_t sumcheck = 0;
	uint8_t addcheck = 0;
	static uint64_t last_time = 0;

	
	int16_t j=1;
	int y=data[3];
	for(int16_t k=0;k<y+4;k++)
	{
		sumcheck += data[k];		
		addcheck += sumcheck;		
	}
	if(sumcheck != data[y+4] || addcheck != data[y+5])
	{
		return ;
	}

    while(num<5)
    {
	if (num==0)
	{
		if(data[num]==0xAA)
		{	
			num=1;
		}
	else 
	  return;
	}
	if (num==1)
	{
		if (data[num]==0xFF)
			num=2;
	else
	 return;
	}
	if (num==2)
	{
		if (*(data+num)==0x51)  
		{
			num=3;
		}
		else if(data[2]==0x34)
			{num=4;}
		else if((data[2]!=0x51)&&(data[num]!=0x34))
			{return;}
	}
	
	if (num==3)
	{
		switch(data[4])
		{
			case 0:
				Flow.DX_0 = (int16_t)data[6];	
				Flow.DY_0 = (int16_t)data[7];	
				Flow.QUALITY=data[8];
				break;
			case 1:
				Flow.DX_1 = (int16_t)(data[6]);	
				Flow.DY_1 = (int16_t)(data[7]);	
				Flow.QUALITY=data[8];
				break;
			case 2:
				if(data[5]==1)
				{
					
					//获取原始数据
					Flow.DX_2 = (int16_t)((data[6+j]<<8)|data[5+j]);						
					Flow.DY_2 = (int16_t)((data[8+j]<<8)|data[7+j]);

					// Flow.DX=(float)Flow.DX_2;
					// Flow.DY=(float)Flow.DY_2;

					
					Flow.DX_FIX =  (int16_t)((data[10+j]<<8)|data[9+j]);
					Flow.DY_FIX =(int16_t)((data[12+j]<<8)|data[11+j]);

					//滤波赋值给DX,DY
					// Flow.DX=vx_lpf.f((float)Flow.DX_FIX);
					// Flow.DY=vy_lpf.f((float)Flow.DY_FIX);
					Flow.DX=(float)Flow.DX_FIX;
					Flow.DY=(float)Flow.DY_FIX;
 
					Flow.DIS_X = (int16_t)((data[14+j]<<8)|data[13+j]);
					Flow.DIS_Y = (int16_t)((data[16+j]<<8)|data[15+j]);
															
					flow_time = (v->protocolLayer->getDriver()->getTimeStamp() - last_time) * 0.001f; //ms->s
					last_time = v->protocolLayer->getDriver()->getTimeStamp();
                    
					
				    /* 数据融合效果一般，先注释掉 */
					// //水平方向数据融合
					// Flow.V_fusion_x=data_fusion_x.update_velocity(Flow.DX_FIX,accel_ground.x,flow_time);
					// Flow.V_fusion_y=data_fusion_y.update_velocity(Flow.DY_FIX,-accel_ground.y,flow_time);
					// //高度方向数据融合
					// Flow.fusion_height = data_fusion_z.update_velocity(Flow.ALT,a3height,flow_time);	
					// static float param_R = 0;
					// static float v_mode = 0;
					// static float r_min = 1;
					// static float r_max = 1500;
					// v_mode = powf(Flow.DX_FIX,2) + powf(Flow.DY_FIX,2);
					// v_mode = sqrtf(v_mode);
					// param_R = 10 * v_mode*v_mode + 1;       //平方，系数为10或15
				

					// param_R = std_lib::constrain<float>(param_R,r_min,r_max);
					// data_fusion_x.chagne_R(param_R);
					// data_fusion_y.chagne_R(param_R);
					
					//按照光流修正数据进行积分，用DX_2, DY_2做速度环控制，速度数据源不一样，
					Flow.DISTANCE_X += flow_time * Flow.DX_FIX;
					Flow.DISTANCE_Y += flow_time * Flow.DY_FIX;

					//改用DX_2, DY_2滤波之后的速度DX，DY来做积分和速度环控制
					// Flow.DISTANCE_X += flow_time * Flow.DX;
					// Flow.DISTANCE_Y += flow_time * Flow.DY;

					Flow.INTEG_Y  += flow_time * Flow.DY_0; 
					
					TIME+= flow_time;
					Flow.QUALITY=data[18];
			
			}					
				break;
			
			default:
				break;
			}
				num=5;
			}
	if (num==4)
	{
				
		static uint8_t length = 0;
		//限制范围在0~5米
		uint32_t temp=((data[10]<<24)|(data[9]<<16)|(data[8]<<8)|data[7]);
		if((temp<500&&(temp>0)))
		{
			Flow.ALT=(uint32_t) temp; 
		}
		num=5;
        Flow.ALT = height_filter.f(Flow.ALT);
        
		Flow.HISTORY_ALT[length] = Flow.ALT;
	    length ++;
		if (length == HISTORY_DATA_LENGTH)
		{
			length = 0;
		}

		Flow.ALT_RATE_OF_CHANGE = abs(Flow.ALT	- Flow.HISTORY_ALT[length]);
        
		vz_kalman_filter.process(Flow.ALT,flow_time); //更新卡尔曼滤波器
		Flow.Vz=vz_kalman_filter.GetVelocity(); //获取垂直速度

        // uint8_t last_alt_index = (length + HISTORY_DATA_LENGTH - 2) % HISTORY_DATA_LENGTH; //计算上一次高度值索引	
	}
			
	}

}
/*保存历史50次的数据，新数据放在数组第一位*/
void input(int16_t New_Data_x,int16_t New_Data_y)
{   
	//将历史数据向后移动1位
	for(int i=49;i>0;i--)
	{
		last_current_x[i]=last_current_x[i-1];
		last_current_y[i]=last_current_y[i-1];
	}
	//将新数据放入数组第一位
	last_current_x[0]=New_Data_x;
	last_current_y[0]=New_Data_y;
}


extern "C" void USART1_IRQHandler(void)
{
	  static uint8_t buff_length = 0;
	  if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
	  {
		    USART_ReceiveData(USART1);
		    USART_ClearFlag(USART1, USART_FLAG_ORE);
	  }
	  if (USART_GetITStatus(USART1 , USART_IT_IDLE) != RESET)
		{
			DMA_Cmd(DMA2_Stream5 , DISABLE);
			DMA_ClearFlag(DMA2_Stream5 , DMA_FLAG_TCIF5); 

			buff_length = RX_BUF_NUM - DMA_GetCurrDataCounter(DMA2_Stream5);
			optical_data_analysis(rx_data , buff_length-1);

			DMA_SetCurrDataCounter(DMA2_Stream5 , RX_BUF_NUM);
			DMA_Cmd(DMA2_Stream5 , ENABLE);
        	USART_ReceiveData(USART1);			
		}	
}
#endif


