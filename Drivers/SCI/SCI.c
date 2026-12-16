/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    SCI.c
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

#include "SCI.h"
#include "CPUTimer.h"
#include "RPMcalculation.h"
#include "RPM_ADXL.h"

extern Uint16 g_frameCount;
extern Uint32 TotalFftTime;

volatile uint16_t g_log_enable = 0;   // 0 = stop, 1 = star

Uint16 Temp = 0;

void InitSci(void)
{
    // Initialize SCI-A/B:
}

void InitSciGpio()
{
    EALLOW;

    GpioCtrlRegs.GPAPUD.bit.GPIO15 = 0; // Enable pull-up for GPIO15 (SCIRXDB)
    GpioCtrlRegs.GPAPUD.bit.GPIO14 = 0; // Enable pull-up for GPIO14 (SCITXDB)

    GpioCtrlRegs.GPAQSEL1.bit.GPIO15 = 3;  // Asynch input GPIO15 (SCIRXDB)

    GpioCtrlRegs.GPAMUX1.bit.GPIO15 = 2;
    GpioCtrlRegs.GPAMUX1.bit.GPIO14 = 2;

    EDIS;
}

//void SciaInit()
//{
//
//    ScibRegs.SCICCR.all =0x0007;
//    ScibRegs.SCICTL1.all =0x0003;
//    ScibRegs.SCICTL2.bit.TXINTENA = 0;
//    ScibRegs.SCICTL2.bit.RXBKINTENA = 0;
//
//    // 9600 baud @LSPCLK = 22.5MHz (90 MHz SYSCLK)
////    ScibRegs.SCIHBAUD    =0x0000;
////    ScibRegs.SCILBAUD    =0x0042;//0x42
//    ScibRegs.SCIHBAUD    =0x0001;
//    ScibRegs.SCILBAUD    =0x0024;//0x42
//
//    ScibRegs.SCICTL1.all =0x0023;  // Relinquish SCI from Reset
//}

// scia_fifo_init - Initalize the SCI FIFO
void SciaFifoInit()
{
    ScibRegs.SCIFFTX.all=0xE040;
    ScibRegs.SCIFFRX.all=0x2044;
    ScibRegs.SCIFFCT.all=0x0;
}

// scia_xmit - Transmit a character from the SCI
void SciaXmit(int a)
{
    while (ScibRegs.SCIFFTX.bit.TXFFST != 0)
    {

    }
    ScibRegs.SCITXBUF=a;
}

// scia_msg -
void SciaMsg(char * msg)
{
    int i;
    i = 0;
    while(msg[i] != '\0')
    {
        SciaXmit(msg[i]);
        i++;
    }
}

void SciaVal(Uint16 val)
{
    int index = 0;
    int i = 0;
    char buffer[7]={0};
    int k=0;
    if(val == 0)
    {
        for(k=0; k<7;k++)
            buffer[index++] = '0';
    }
    else
    {
        do
        {
            buffer[index++] = '0'+ (val % 10);
            val /= 10;
        }
        while(val!=0);
    }
    buffer[index] = '\0';
    for(i = index - 1; i>=0; --i)
    {
        SciaXmit(buffer[i]);
    }
}

void SciaDisplayValue(float value)
{
    int integerPart = (int)value;
    int decimalPart = (int)((value - integerPart) * 1000); // Assuming 3 decimal places

    // Handle negative values
    if (value < 0) {
        SciaXmit('-');
        value = -value;
        integerPart = -integerPart;
        decimalPart = -decimalPart;
    }

    // Display the integer part
    SciaVal(integerPart);

    // Display the decimal point
    SciaXmit('.');

    // Display the decimal part
    SciaVal(decimalPart);
}

/*-----------------------------------------------------------------------------------------------------------------------
 * --------- new section added ------------------------------------------------------------------------------------------
 * ---------------------------------------------------------------------------------------------------------------------*/

// ===== SCI baud setup =====
// SCI baud formula (TI): Baud = LSPCLK / ((BRR+1)*8) and BRR = (LSPCLK/(Baud*8))-1 (1-76de69)
void SciInit_115200(uint32_t sysclk_hz)
{
    uint32_t brr;
    uint16_t lospcp = SysCtrlRegs.LOSPCP.bit.LSPCLK;
    uint32_t lspclk_div = (lospcp == 0U) ? 1U : (uint32_t)lospcp * 2U;
    uint32_t lspclk_hz  = sysclk_hz / lspclk_div;

    // Calculate BRR from LSPCLK and desired baud.
    // BRR = (LSPCLK/(baud*8)) - 1  (1-76de69)
//    brr = (lspclk_hz / ((uint32_t)SCI_BAUD * 8UL)) - 1UL;
    /*---- added to avoid truncation error, which shifts the actual baud rate ----*/
    uint32_t denom = (uint32_t)SCI_BAUD * 8UL;
    brr = ((lspclk_hz + (denom/2U)) / denom) - 1UL;


#if SCI_USE_SCIB
    // 8N1, async, idle-line
    ScibRegs.SCICCR.all  = 0x0007;
    ScibRegs.SCICTL1.all = 0x0003;

    // No interrupts (polling/foreground TX)
    ScibRegs.SCICTL2.bit.TXINTENA   = 0;
    ScibRegs.SCICTL2.bit.RXBKINTENA = 0;

    // Set baud
    ScibRegs.SCIHBAUD = (brr >> 8) & 0xFF;
    ScibRegs.SCILBAUD = (brr >> 0) & 0xFF;

    // Release from reset (SWRESET=1, TX/RX enabled)
    ScibRegs.SCICTL1.all = 0x0023;
#else
    // If later you want SCIA version, mirror the same with SciaRegs.
#endif
}

void SciHelloTask_1s(void)
{
    static uint32_t lastTick = 0;
    uint32_t now = g_msTicks;   // 1ms tick
    int i = 0;

    if (!g_log_enable)
        return;

    if ((now - lastTick) >= LOG_EVERY_TICKS)
    {
        lastTick = now;
        static Uint32 lastN = 0, lastNow = 0;
        static Uint16 lastF = 0;
        Uint32 n = AdxlGetSampleCount();
        SciaMsg("R , ");
        SciaVal((Uint16)(n - lastN));            SciaMsg(" , ");   // samples in interval
        SciaVal((Uint16)(now - lastNow));        SciaMsg(" , ");   // elapsed ms
        SciaVal(g_drdyDropped);                  SciaMsg(" , ");   // dropped DRDY
        SciaVal((Uint16)(g_frameCount - lastF)); SciaMsg(" , ");   // FFT frames in interval
        SciaVal((Uint16)TotalFftTime);                             // last frame time, ms
        SciaMsg("\r\n");
        lastN = n; lastNow = now; lastF = g_frameCount;
//        SciaMsg("HELLO\r\n");
        if (Mode == 4)
        {
            SciaMsg("S , ");
            SciaVal((Uint16)(finalOutput));         SciaMsg(" , ");
            SciaVal((Uint16)(peakIndex));           SciaMsg(" , ");
            SciaVal((Uint16)(RPM_4wheel_X));        SciaMsg(" , ");
            SciaVal((Uint16)(smoothedRPM + 0.5f));  SciaMsg(" , ");
            SciaVal((Uint16)(RPM[0]));              SciaMsg(" , ");
            SciaVal((Uint16)(RPM[1]));              SciaMsg(" , ");
            SciaVal((Uint16)(RPM[2]));              SciaMsg(" , ");
            SciaVal((Uint16)(RPM[3]));              SciaMsg(" , ");
            SciaVal((Uint16)(RPM[4]));
            SciaMsg("\r\n");
        }
        if (Mode == 3)
        {
            SciaMsg("S , ");
            SciaVal((Uint16)(finalOutput));     SciaMsg(" , ");
			SciaVal((Uint16)(Noise_Floor*100));      SciaMsg(" , ");
			SciaVal((Uint16)(k_crank));      SciaMsg(" , ");
            SciaVal((Uint16)(B1.k + 0.5f));     SciaMsg(" , ");
            SciaVal((Uint16)(B1max+0.5f));    SciaMsg(" , ");
            SciaVal((Uint16)(B15.k+0.5f));    SciaMsg(" , ");
            SciaVal((Uint16)(B15max+0.5f));   SciaMsg(" , ");
            SciaVal((Uint16)(B05.k+0.5f));    SciaMsg(" , ");
            SciaVal((Uint16)(B05max+0.5f));   SciaMsg(" , ");
            SciaVal((Uint16)(B066.k+0.5f));   SciaMsg(" , ");
            SciaVal((Uint16)(B066max+0.5f));  SciaMsg(" , ");
            SciaVal((Uint16)(B3.k+0.5f));     SciaMsg(" , ");
            SciaVal((Uint16)(B3max+0.5f));
            SciaMsg("\r\n");
        }
        if (Temp == 200)
        {
            SciaMsg("BX , ");
            for (i=0; i<200; i++)
            {
                SciaVal((Uint16)(MagX[i] + 0.5f));
                if (i != 199) SciaMsg(" , ");
            }
            SciaMsg("\r\n");
        }
        else if (Temp == 300)
        {
            SciaMsg("BY , ");
            for (i=0; i<200; i++)
            {
                SciaVal((Uint16)(MagY[i] + 0.5f));
                if (i != 199) SciaMsg(" , ");
            }
            SciaMsg("\r\n");
        }
        else if (Temp == 400)
        {
            SciaMsg("BZ , ");
            for (i=0; i<200; i++)
            {
                SciaVal((Uint16)(MagZ[i] + 0.5f));
                if (i != 199) SciaMsg(" , ");
            }
            SciaMsg("\r\n");
        }
        else
        {
            SciaMsg("BC , ");
            for (i=0; i<200; i++)
            {
                SciaVal((Uint16)(CombinedMag[i] + 0.5f));
                if (i != 199) SciaMsg(" , ");
            }
            SciaMsg("\r\n");
        }
    }
}

static inline uint16_t SciRxAvailable(void)
{
    return (ScibRegs.SCIFFRX.bit.RXFFST > 0);
}

static inline char SciRxReadChar(void)
{
    return (char)(ScibRegs.SCIRXBUF.all & 0x00FF);
}

void SciCmdTask_StartStop(void)
{
    while (SciRxAvailable())
    {
        char c = SciRxReadChar();

        if (c == 's' || c == 'S')
        {
            g_log_enable = 1;
            Temp = 100;
            SciaMsg("\r\nLOG START Combined Axis\r\n");
        }
        else if (c == 'x' || c == 'X')
        {
            g_log_enable = 1;
            Temp = 200;
            SciaMsg("\r\nLOG START X Axis\r\n");
        }
        else if (c == 'y' || c == 'Y')
        {
            g_log_enable = 1;
            Temp = 300;
            SciaMsg("\r\nLOG START Y Axis\r\n");
        }
        else if (c == 'z' || c == 'Z')
        {
            g_log_enable = 1;
            Temp = 400;
            SciaMsg("\r\nLOG START Z Axis\r\n");
        }
        else if (c == 'e' || c == 'E')
        {
            g_log_enable = 0;
            SciaMsg("\r\nLOG STOP\r\n");
        }
    }
}

