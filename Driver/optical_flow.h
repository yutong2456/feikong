#ifndef __OPTICAL_FLOW_H
#define __OPTICAL_FLOW_H
#include "stm32f4xx.h"


extern void Optical_Usart_Init(void);
extern float flow_time;

#ifndef __DRV_ANO_OF_H
#define __DRV_ANO_OF_H





typedef struct
{
	//
	u8 of_update_cnt;//�������ݸ��¼�����
	u8 alt_update_cnt;//�߶����ݸ��¼�����
	//
	u8 link_sta;//����״̬��0��δ���ӡ�1�������ӡ�
	u8 work_sta;//����״̬��0���쳣��1������
	//
	u8 of_quality;
	//
	u8 of0_sta;
	s8 of0_dx;
	s8 of0_dy;
	//
	u8 of1_sta;
	s16 of1_dx;
	s16 of1_dy;	
	//
	u8 of2_sta;
	s16 of2_dx;
	s16 of2_dy;	
	s16 of2_dx_fix;
	s16 of2_dy_fix;
	s16 intergral_x;
	s16 intergral_y;
	//
	u32 of_alt_cm;
	//
	float quaternion[4];
	//
	s16 acc_data_x;
	s16 acc_data_y;
	s16 acc_data_z;
	s16 gyr_data_x;
	s16 gyr_data_y;
	s16 gyr_data_z;

}_ano_of_st;

//�ɿ�״̬


//==��������
extern _ano_of_st ano_of;
//==��������
//static
static void optical_data_analysis(uint8_t *data,uint8_t len);
void AnoOF_GetOneByte(uint8_t data);
void input(int16_t New_Data_x,int16_t New_Data_y);
#endif

#endif 
