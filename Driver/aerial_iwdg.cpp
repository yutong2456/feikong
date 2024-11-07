#include "aerial_iwdg.h"

void iwdg_init(void)
{
    
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);

    while(!IWDG_GetFlagStatus(IWDG_FLAG_PVU))
    {
        IWDG_SetPrescaler(IWDG_Prescaler_128);
    }

    while(!IWDG_GetFlagStatus(IWDG_FLAG_RVU))
    {
        IWDG_SetReload(4000);
    }    
		
		IWDG_Enable();
}




