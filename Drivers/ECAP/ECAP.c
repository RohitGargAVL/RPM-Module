/*
 * ECAP.c
 *
 *  Created on: 01-Feb-2024
 *      Author: akshay.mehrotra
 */

#include "ECAP.h"
#include "SCI.h"

//Uint16 PeriodOut=0;
double  ECap2Val[MAX_COUNT]={0};
Uint16  count=0,count2=0,count3=0;
const Uint32 RPMtoFrequency = 120;

extern Uint16 RPM_2wheel;
void
InitECap1Gpio(void)
{
    EALLOW;
    //
    // Enable internal pull-up for the selected pins
    // Pull-ups can be enabled or disabled by the user.
    // This will enable the pullups for the specified pins.
    // Comment out other unwanted lines.
    //
    GpioCtrlRegs.GPAPUD.bit.GPIO5 = 1;      // Disable pull-up on GPIO5 (CAP1)
    // Inputs are synchronized to SYSCLKOUT by default.
    // Comment out other unwanted lines.
    //
    GpioCtrlRegs.GPAQSEL1.bit.GPIO5 = 0;    // Synch to SYSCLKOUT GPIO5 (CAP1)

    //
    // Configure eCAP-1 pins using GPIO regs
    // This specifies which of the possible GPIO pins will be eCAP1 functional
    // pins.
    // Comment out other unwanted lines.
    //
    GpioCtrlRegs.GPAMUX1.bit.GPIO5 = 3;     // Configure GPIO5 as CAP1

    EDIS;
}
void
InitECap2Gpio(void)
{
    EALLOW;

    //
    // Enable internal pull-up for the selected pins
    // Pull-ups can be enabled or disabled by the user.
    // This will enable the pullups for the specified pins.
    // Comment out other unwanted lines.
    GpioCtrlRegs.GPAPUD.bit.GPIO25 = 1;   // Disable pull-up on GPIO25 (CAP2)
    //
    // Inputs are synchronized to SYSCLKOUT by default.
    // Comment out other unwanted lines.
    GpioCtrlRegs.GPAQSEL2.bit.GPIO25 = 0; // Synch to SYSCLKOUT GPIO25 (CAP2)
    //
    // Configure eCAP-2 pins using GPIO regs
    // This specifies which of the possible GPIO pins will be eCAP2 functional
    GpioCtrlRegs.GPAMUX2.bit.GPIO25 = 1;     // Configure GPIO25 as CAP2

    EDIS;
}

void
ECaptureInit()
{
    ECap2Regs.ECEINT.all = 0x0000;          // Disable all capture interrupts
    ECap2Regs.ECCLR.all = 0xFFFF;           // Clear all CAP interrupt flags
    ECap2Regs.ECCTL1.bit.CAPLDEN = 0;       // Disable CAP1-CAP4 register loads
    ECap2Regs.ECCTL2.bit.TSCTRSTOP = 0;     // Make sure the counter is stopped

    // Configure peripheral registers
    //
    //returnval = ECAP1Configure(EC_CONTINUOUS, EC_RISING, EC_DELTA_MODE);

   // ECap2Regs.ECCTL2.bit.STOP_WRAP = 3;     // Stop at 4 events
    ECap2Regs.ECCTL1.bit.CAP1POL = 1;       // Falling edge//shweta
    ECap2Regs.ECCTL1.bit.CAP2POL = 1;       // Rising edge
    ECap2Regs.ECCTL1.bit.CAP3POL = 1;       // Falling edge
    ECap2Regs.ECCTL1.bit.CAP4POL = 1;       // Rising edge

    ECap2Regs.ECCTL1.bit.CTRRST1 = 1;       // Difference operation  (0-(ABS_MODE)1-delta MODE
    ECap2Regs.ECCTL1.bit.CTRRST2 = 1;       // Difference operation  (0-(ABS_MODE)
    ECap2Regs.ECCTL1.bit.CTRRST3 = 1;       // Difference operation  (0-(ABS_MODE)
    ECap2Regs.ECCTL1.bit.CTRRST4 = 1;       // Difference operation  (0-(ABS_MODE)
    ECap2Regs.ECCTL1.bit.FREE_SOFT = 3;       //DEBUG FOR TSCTR-error count removed

    ECap2Regs.ECCTL1.bit.CAPLDEN = 1;       // Enable capture units
    ECap2Regs.ECCTL1.bit.PRESCALE= 0;       //divider 2 earlier - 0

    ECap2Regs.ECCTL2.bit.CAP_APWM = 0;      //Capture mode-0
    ECap2Regs.ECCTL2.bit.CONT_ONESHT = 0;   // continuous mode
    ECap2Regs.ECCTL2.bit.SYNCI_EN = 0;      // Enable sync in(SYNC OFF)
    ECap2Regs.ECCTL2.bit.SYNCO_SEL = 0;     // Pass through
    ECap2Regs.ECCTL2.bit.STOP_WRAP = 3;     // Wrap after Capture Event 1 in continuous mode.
    ECap2Regs.ECCTL2.bit.TSCTRSTOP = 1;     // Start Counter
    //returnval1 = ECAP1_Start(EC_ON,EC_ON,EC_ON);
   // ECap2Regs.ECCTL2.bit.REARM = 1;         // arm one-shot
    //ECap2Regs.ECCTL1.bit.CAPLDEN = 1;       // Enable CAP1-CAP4 register loads
    ECap2Regs.ECEINT.bit.CEVT1 =1;
    ECap2Regs.ECEINT.bit.CEVT2 = 1;
    ECap2Regs.ECEINT.bit.CEVT3 = 1;
    ECap2Regs.ECEINT.bit.CEVT4 = 1;
    // 4 events = interrupt
   // ECap2Regs.ECEINT.bit.CNTOVF= 1;
   {
   int i=0;
   for( i=0;i<100;i++)
       {
           ECap2Val[i]=0;
          // ECap1Val[i]=0;
       }
   }


}

void ECaptureAPWMInit()
{
     /* Setup APWM mode on CAP1, set period and compare registers*/
     ECap1Regs.ECCTL2.bit.CAP_APWM = 1;      // Enable APWM mode
     ECap1Regs.ECCLR.all = 0x0FF;            // Clear pending interrupts
     ECap1Regs.ECEINT.bit.CTR_EQ_CMP = 1;    // enable Compare Equal Int

     /* Start counters*/
        ECap1Regs.ECCTL2.bit.TSCTRSTOP = 1;
     //
     //
}
__interrupt void ecap2_isr(void)
{
    Uint32 val = ECap2Regs.CAP3;

        if(count>100){
            count=0;
        }
        //
        if (val >= 120000)
            {
        ECap2Val[count]=ECap2Regs.CAP3;
        count++;
            }

    // Calculate frequency of the peak

    ECap2Regs.ECCLR.bit.CEVT4 = 1;
    ECap2Regs.ECCLR.bit.CEVT1 = 1;
    ECap2Regs.ECCLR.bit.CEVT2 = 1;
    ECap2Regs.ECCLR.bit.CEVT3 = 1;
    ECap2Regs.ECCLR.bit.INT = 1;
    //
    // Acknowledge this interrupt to receive more interrupts from group 4
    //
    EALLOW;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP4;
    EDIS;
}

Uint32 calculatePeriod(Uint32 rpm)
{
    Uint32 period = ((9000 * RPMtoFrequency) / rpm)*10000;

      return period;
}

void RpmTtlPulse(Uint16 rpm)
{

//    rpm = 500;
    if(rpm == 0)
    {
        ECaptureAPWMInit();
        ECap1Regs.ECCTL2.bit.TSCTRSTOP = 0;
    }
    // Calculate the period value based on the RPM value
    else
    {
        ECap1Regs.ECCTL2.bit.TSCTRSTOP = 1;

        Uint32 period = calculatePeriod(rpm);


        // Set the duty cycle to 50%
        const Uint32 compareValue = period / 2;

        // Set the period value
        ECap1Regs.CAP3 = period;

        // Set the compare value for 50% duty cycle
        ECap1Regs.CAP2 = compareValue;
    }
}

