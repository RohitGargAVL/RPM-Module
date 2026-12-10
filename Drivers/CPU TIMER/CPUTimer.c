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
| Copyright (c)  AMS    All rights reserved.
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
// Included Files
#include "CPUTimer.h"
#include "ECAP.h"
#include "button.h"

volatile Uint32 g_msTicks = 0;
//
// Globals
//
struct CPUTIMER_VARS CpuTimer0;
struct CPUTIMER_VARS CpuTimer1;
struct CPUTIMER_VARS CpuTimer2;

extern volatile Uint16  Sensor_count ;
extern button_t *pButton;
extern void buttonDebounceNstate();
extern bool RPM_CALC_FLAG;
Timer1ms ttlPulseTimer;
Timer1ms rpmInitTimer;
Timer1ms rpmCountdownTo0;
//
// InitCpuTimers - This function initializes all three CPU timers to a known
// state.
//


void
InitCpuTimers(void)
{
    //
    // CPU Timer 0
    //
    CpuTimer0.RegsAddr = &CpuTimer0Regs;   // Initialize address pointers to respective timer registers

    CpuTimer0Regs.PRD.all  = 0xFFFFFFFF;  // Initialize timer period to maximum

    CpuTimer0Regs.TPR.all  = 0;    // Initialize pre-scale counter to divide by 1 (SYSCLKOUT)

    CpuTimer0Regs.TPRH.all = 0;

    CpuTimer0Regs.TCR.bit.TSS = 1;    // Make sure timer is stopped

    CpuTimer0Regs.TCR.bit.TRB = 1;    // Reload all counter register with period value

    // Reset interrupt counters
    CpuTimer0.InterruptCount = 0;

    // Initialize address pointers to respective timer registers
    CpuTimer1.RegsAddr = &CpuTimer1Regs;
    CpuTimer2.RegsAddr = &CpuTimer2Regs;

    //
    // Initialize timer period to maximum
    CpuTimer1Regs.PRD.all  = 0xFFFFFFFF;
    CpuTimer2Regs.PRD.all  = 0xFFFFFFFF;

    // Initialize pre-scale counter to divide by 1 (SYSCLKOUT)
    CpuTimer1Regs.TPR.all  = 0;
    CpuTimer1Regs.TPRH.all = 0;
    CpuTimer2Regs.TPR.all  = 0;
    CpuTimer2Regs.TPRH.all = 0;

    // Make sure timers are stopped
    CpuTimer1Regs.TCR.bit.TSS = 1;
    CpuTimer2Regs.TCR.bit.TSS = 1;

    // Reload all counter register with period value
    CpuTimer1Regs.TCR.bit.TRB = 1;
    CpuTimer2Regs.TCR.bit.TRB = 1;

    // Reset interrupt counters
    CpuTimer1.InterruptCount = 0;
    CpuTimer2.InterruptCount = 0;
}

//
// ConfigCpuTimer - This function initializes the selected timer to the period
// specified by the "Freq" and "Period" parameters. The "Freq" is entered
// as "MHz" and the period in "uSeconds". The timer is held in the stopped
// state after configuration.
//
void
ConfigCpuTimer(struct CPUTIMER_VARS *Timer, float Freq, float Period)
{
    Uint32  PeriodInClocks;
    //
    // Initialize timer period
    Timer->CPUFreqInMHz = Freq;
    Timer->PeriodInUSec = Period;
    PeriodInClocks = (Uint32) (Freq * Period);

    Timer->RegsAddr->PRD.all = PeriodInClocks - 1;     // Counter decrements PRD+1 times each period

    Timer->RegsAddr->TPR.all  = 0;     // Set pre-scale counter to divide by 1 (SYSCLKOUT)

    Timer->RegsAddr->TPRH.all  = 0;

    //
    // Initialize timer control register
    // 1 = Stop timer, 0 = Start/Restart Timer
    //
    Timer->RegsAddr->TCR.bit.TSS = 1;
    Timer->RegsAddr->TCR.bit.TRB = 1;      // 1 = reload timer
    Timer->RegsAddr->TCR.bit.SOFT = 0;
    Timer->RegsAddr->TCR.bit.FREE = 0;     // Timer Free Run Disabled

    Timer->RegsAddr->TCR.bit.TIE = 1;      // 0 = Disable/ 1 = Enable Timer Interrupt

    Timer->InterruptCount = 0;    // Reset interrupt counter
}

void
ConfigCpuTimer_Dint(struct CPUTIMER_VARS *Timer, float Freq, float Period)
{
    Uint32  PeriodInClocks;
    //
    // Initialize timer period
    Timer->CPUFreqInMHz = Freq;
    Timer->PeriodInUSec = Period;
    PeriodInClocks = (Uint32) (Freq * Period);

    Timer->RegsAddr->PRD.all = PeriodInClocks - 1;     // Counter decrements PRD+1 times each period

    Timer->RegsAddr->TPR.all  = 0;     // Set pre-scale counter to divide by 1 (SYSCLKOUT)
//
    Timer->RegsAddr->TPRH.all  = 0;
//
//    //
//    // Initialize timer control register
//    // 1 = Stop timer, 0 = Start/Restart Timer
//    //
    Timer->RegsAddr->TCR.bit.TSS = 1;
    Timer->RegsAddr->TCR.bit.TRB = 1;      // 1 = reload timer
    Timer->RegsAddr->TCR.bit.SOFT = 0;
    Timer->RegsAddr->TCR.bit.FREE = 0;     // Timer Free Run Disabled
//
    Timer->RegsAddr->TCR.bit.TIE = 0;      // 0 = Disable/ 1 = Enable Timer Interrupt
//
    Timer->InterruptCount = 0;    // Reset interrupt counter
}

void TimerInit()
{
    EALLOW;  // This is needed to write to EALLOW protected registers
    PieVectTable.ECAP2_INT = &ecap2_isr;
    PieVectTable.TINT0 = &cpu_timer0_isr;
    PieVectTable.TINT1 = &cpu_timer1_isr;
    PieVectTable.TINT2 = &cpu_timer2_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers

    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every second:
    // 80MHz CPU Freq, 1 second Period (in uSeconds)
      ConfigCpuTimer(&CpuTimer0, 90, 1000);
      ConfigCpuTimer(&CpuTimer1, 90, 1000);
      ConfigCpuTimer(&CpuTimer2, 90, 500000);

    //
    // To ensure precise timing, use write-only instructions to write to the
    // entire register. Therefore, if any of the configuration bits are changed
    // in ConfigCpuTimer and InitCpuTimers (in F2806x_CpuTimers.h), the below
    // settings must also be updated.

    // Use write-only instruction to set TSS bit = 0
    CpuTimer0Regs.TCR.all = 0x4000;

//    // Use write-only instruction to set TSS bit = 0
    CpuTimer1Regs.TCR.all = 0x4000;

//    // Use write-only instruction to set TSS bit = 0
    CpuTimer2Regs.TCR.all = 0x4000;

    //
    // Step 5. User specific code, enable interrupts
    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2
    //
    IER |= M_INT1;
    IER |= M_INT13;
//    IER |= M_INT14;
    IER |= M_INT4;//ecap

    // Enable TINT0 in the PIE: Group 1 interrupt 7
//    PieCtrlRegs.PIECTRL.bit.ENPIE = 1;   // Enable the PIE block
    EALLOW;
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
    PieCtrlRegs.PIEIER4.bit.INTx2 = 1;//ecap group 4
    EDIS;
}

void setTimeout(Timer1ms *timer, Uint32 duration)
{
timer->startTime = CpuTimer0.InterruptCount;
timer->currentTime = 0;
timer->endTime = timer->startTime + duration;
timer->timeout = false;
}

 bool checkTimeout(Timer1ms *timer)
{
    int32 T_difference = 0;
    timer->currentTime = CpuTimer0.InterruptCount;
    T_difference = timer->currentTime - timer->startTime;
    if(T_difference >= timer->endTime - timer->startTime )
    {
        return timer->timeout = true;
    }
    return timer->timeout = false;
}

void clearTimeout(Timer1ms *timer)
{
    timer->startTime = 0;
    timer->currentTime = 0;
    timer->endTime = 0;
    timer->timeout = false;
}

// cpu_timer0_isr -
__interrupt void
cpu_timer0_isr(void)
{
//    // 1. Get ADXL359 sample IMMEDIATELY (1ms fixed)
//    AdxlBufferTick();
//
//    // 2. Increment global buffer counter
//    Sensor_count++;
//
//    // 3. Flag for TaskScheduler to process the FFT
//    // Update every 128 samples to keep the display snappy
//    if (Sensor_count % 128 == 0)
//    {
//        RPM_CALC_FLAG = true;
//    }
//
//    // 4. Wrap around buffer
//    if (Sensor_count >= 1024)
//    {
//        Sensor_count = 0;
//    }
    CpuTimer0.InterruptCount++;
    g_msTicks++;
    RPM_CALC_FLAG =true;
    buttonDebounceNstate();
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
    EDIS;
}

// cpu_timer1_isr -
__interrupt void
cpu_timer1_isr(void)
{
    CpuTimer1.InterruptCount++;
    EDIS;
}

//// cpu_timer2_isr -
////
__interrupt void
cpu_timer2_isr(void)
{
    EALLOW;
    CpuTimer2.InterruptCount++;

    //
    // The CPU acknowledges the interrupt.
    //
    EDIS;
}

//
// End of File
//




