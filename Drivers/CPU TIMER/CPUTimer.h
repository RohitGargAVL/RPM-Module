/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    CPUTimer.c
|
|  Description:
|   Insert Description here
|
|-----------------------------------------------------------------------------
|               C O P Y R I G H T
|-----------------------------------------------------------------------------
| Copyright (c)  AMS     All rights reserved.
|-----------------------------------------------------------------------------
|               A U T H O R   I D E N T I T Y
|-----------------------------------------------------------------------------
| Initials     Name                      Company
| --------     ---------------------     -------------------------------------
| AM           Akshay Mehrotra            AMS
|-----------------------------------------------------------------------------
|               R E V I S I O N   H I S T O R Y
|-----------------------------------------------------------------------------
|  Date       Version  Author  Description
| ----------  -------  ------  -----------------------------------------------
| 1/02/2024  1.00.00  AM      - First Draft
|*****************************************************************************/
#ifndef DRIVERS_CPU_TIMER_INC_CPUTIMER_H_
#define DRIVERS_CPU_TIMER_INC_CPUTIMER_H_

//includes
//
#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "stdbool.h"

extern volatile Uint32 g_msTicks;

// Globals
//
//struct CPUTIMER_VARS CpuTimer0;
//struct CPUTIMER_VARS CpuTimer1;
//struct CPUTIMER_VARS CpuTimer2;

//Function Prototype
//
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);

struct TIMER_1ms{
   volatile Uint32 startTime;
   volatile Uint32 currentTime;
            Uint32 endTime;
   volatile bool timeout;
};

typedef struct TIMER_1ms Timer1ms;


void setTimeout(Timer1ms *timer, Uint32 duration);
bool checkTimeout(Timer1ms *timer);
void clearTimeout(Timer1ms *timer);

void InitCpuTimers(void);
void ConfigCpuTimer(struct CPUTIMER_VARS *Timer, float Freq, float Period);
void TimerInit();
void ConfigCpuTimer_Dint(struct CPUTIMER_VARS *Timer, float Freq, float Period);

#endif /* DRIVERS_CPU_TIMER_INC_CPUTIMER_H_ */
