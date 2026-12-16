/*
 * application.c
 *
 *  Created on: 23-Feb-2024
 *      Author: akshay.mehrotra
 */

#include "application.h"
#include "button.h"
#include "RPM_Display.h"

#define FFT_TASK_DELAY      256
//#define DISPLAY_TASK_DELAY  150
#define RPM_TASK_DELAY      1
#define READ_BUTTON_DELAY   10
#define DISPLAY_RESET_DELAY 30
#define TTL_PULSE_DELAY     2

extern button_t *pButton;

Uint16 RPM_4wheel = 0;
Uint16 DISPLAY_TASK_DELAY = 150;

Uint32 CALCTIME = 0;
Uint32 STATESELECTTIME = 0;
Uint32 RESETTIME = 0;
Uint32 DISPLAYTIME = 0;

void TaskScheduler()
{
    static Uint32 lastBtn = 0, lastReset = 0, lastDisp = 0;
    Uint32 now;

    DISPLAY_TASK_DELAY = (RPM_4wheel >= 500) ? 500 : 150;

    CalculationButtonStateMachine();             // every pass
    now = CpuTimer0.InterruptCount;

    if ((now - lastBtn)   >= READ_BUTTON_DELAY)    { lastBtn   = now; ButtonPressStateMachine(pButton); }
    if ((now - lastReset) >= DISPLAY_RESET_DELAY)  { lastReset = now; RpmDisplayReset(); }
    if ((now - lastDisp)  >= DISPLAY_TASK_DELAY)   { lastDisp  = now; DisplayButtonStateMachine(); }
}



//void TaskScheduler()
//{
//
//   static Uint32 CALCTIME_S = 0;
//   static Uint32 STATESELECTTIME_S = 0;
//   static Uint32 RESETTIME_S = 0;
//   static Uint32 DISPLAYTIME_S = 0;
//
//   if (RPM_4wheel >= 500)
//   {
//       DISPLAY_TASK_DELAY = 500;
//   }
//   else
//   {
//       DISPLAY_TASK_DELAY = 150;
//   }
//
//    if((0 == CpuTimer0.InterruptCount % RPM_TASK_DELAY)  )
//    {
//        CALCTIME_S = CpuTimer0.InterruptCount;
//        CalculationButtonStateMachine();
//        CALCTIME = CpuTimer0.InterruptCount - CALCTIME_S;
//    }
//    if(0 == CpuTimer0.InterruptCount % READ_BUTTON_DELAY)
//    {
//        STATESELECTTIME_S = CpuTimer0.InterruptCount;
//        ButtonPressStateMachine(pButton);
//        STATESELECTTIME = CpuTimer0.InterruptCount - STATESELECTTIME_S;
//    }
//
//    if(0 == CpuTimer0.InterruptCount % DISPLAY_RESET_DELAY)
//    {
//        RESETTIME_S = CpuTimer0.InterruptCount;
//        RpmDisplayReset();
//        RESETTIME = CpuTimer0.InterruptCount - RESETTIME_S;
//    }
//    if(0 == CpuTimer0.InterruptCount % DISPLAY_TASK_DELAY)
//    {
//        DISPLAYTIME_S = CpuTimer0.InterruptCount;
//        DisplayButtonStateMachine();
//        DISPLAYTIME= CpuTimer0.InterruptCount - DISPLAYTIME_S;
//    }
//}



