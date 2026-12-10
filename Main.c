#include "application.h"
#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "string.h"
#include "ECAP.h"
#include "i2cLib_FIFO_polling.h"
#include "button.h"
#include "RingBuff.h"
#include "adxl359.h"
#include "SPI.h"
#include "SCI.h"
#include "CPUTimer.h"
#include "RPM_Display.h"
#include "RPM_ADXL.h"
#include "filterFIR.h"
//#include "RPMcalculation.h"

//Defines
//Ram driven Time Dependent Functions
#pragma CODE_SECTION(DSP28x_usDelay, "ramfuncs");
#pragma CODE_SECTION(cpu_timer0_isr, "ramfuncs");
#pragma CODE_SECTION(cpu_timer1_isr, "ramfuncs");
#pragma CODE_SECTION(ecap2_isr, "ramfuncs");
#pragma CODE_SECTION(AdxlBufferTick, "ramfuncs");
#pragma CODE_SECTION(FpuFftTick, "ramfuncs");
#pragma CODE_SECTION(FpuFftTick_3Cyl, "ramfuncs");

/*Globals*/
Uint16  Sensor_count= 0 ;

extern Uint16 RPM[5];
extern Uint16 sampleDiff[1024];
extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadEnd;
extern Uint16 RamfuncsRunStart;
extern Uint16 RamfuncsLoadSize;

extern button_t *pButton;
float test_inputX[1024];
float test_inputY[1024];
float test_inputZ[1024];


extern float firBuffer[1024];
float firBufX[NUM_TAPS], firBufY[NUM_TAPS], firBufZ[NUM_TAPS];
extern float fir_coefficient[NUM_TAPS+1] ;

extern SensorRingBuffer ADXL_ringBuffer_X;
extern SensorRingBuffer ADXL_ringBuffer_Y;
extern SensorRingBuffer ADXL_ringBuffer_Z;

FIRFilter lowPassFilter, lpfX, lpfY, lpfZ;
HPF_Filter hpfX, hpfY, hpfZ;

// Global
void MainInit();
void ApplicationInitialize();

void main(void)
{
    /*Initialize System Control*/
    MainInit();

    /*Disable CPU interrupts and clear all CPU interrupt flags*/
    DINT;

    ApplicationInitialize();

    /*Enable Global interrupt INTM*/
    EINT;
    /*Enable Global realtime interrupt DBGM*/
    ERTM;
    /*Infinite Loop*/
    if(!GpioDataRegs.GPADAT.bit.GPIO23)
    {
        while(1){
            if(0 == CpuTimer0.InterruptCount % 500)
            {
                AdxlBufferTick(); //moved to timer0_isr
                RpmRawVibrationData();
            }
        }
    }
    /*RAW data of vibration*/
    while(1)
    {
        TaskScheduler();
//        SciLogger_Task_MainLoop();
        SciCmdTask_StartStop();  // listens for 's' and 'x'
        SciHelloTask_1s();
    }
}

void MainInit()
{
    /*Initialize system control*/
    InitSysCtrl();
    /*Initialize MCU pin for SCI*/
    InitSciGpio();
    SciInit_115200(90000000UL);

    /*Initialize MCU pin for ECAP*/
    InitECap2Gpio();
    InitECap1Gpio();

    /*Initialize MCU pin for SPI*/
    InitSpiaGpio();

    /*Initialize MCU pin for I2C*/
    InitI2CGpio();

    /*Initialize MCU pin for Button Input*/
    InitGpioButton();
}

void ApplicationInitialize()
{
    /* Call Flash Initialization to setup flash waitstates
           This function must reside in RAM*/
    InitPieCtrl();

    IER = 0x0000;
    IFR = 0x0000;

    InitPieVectTable();

    memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, (Uint32)&RamfuncsLoadSize);

    /*ECapture initialization*/
    ECaptureInit();
    ECaptureAPWMInit();

    /*I2C A initialization*/
    I2CAInit();

    /*Initialize the SPI and SPI FIFO*/
    SpiInit();
    SpiFifoInit();

    /*Initialize SCI and SCI FIFO*/
//    SciaInit();

    SciaFifoInit();
//    SciaMsg("HELLO\r\n");

    /*Initializing the Flash Memory*/
    InitFlash();

    /*Initialize GPIO pin for push button to switch between 2 wheeler and 4 Wheeler*/
    InitButton(pButton);

    /*Initialize ADXL Vibration Sensor*/
    AdxlInit();

    /*Initialize LCD Display*/
    RpmDisplayInit();

    /*Initialize Ring Buffer to store sensor data*/
    AdxlBufferInit(&ADXL_ringBuffer_X, (float*)test_inputX, 1024);
    AdxlBufferInit(&ADXL_ringBuffer_Y, (float*)test_inputY, 1024);
    AdxlBufferInit(&ADXL_ringBuffer_Z, (float*)test_inputZ, 1024);

    /*Initialize Timers*/
    TimerInit();
    FIRFilterInit(&lowPassFilter,fir_coefficient,firBuffer,NUM_TAPS);
    FIRFilterInit(&lpfX,fir_coefficient,firBufX,NUM_TAPS);
    FIRFilterInit(&lpfY,fir_coefficient,firBufY,NUM_TAPS);
    FIRFilterInit(&lpfZ,fir_coefficient,firBufZ,NUM_TAPS);

    HPF_Init(&hpfX, 0.960f);
    HPF_Init(&hpfY, 0.960f);
    HPF_Init(&hpfZ, 0.960f);

//    memset(fir_coefficient,0,sizeof(fir_coefficient));

    memset(RPM, 0 ,sizeof(RPM));

    memset(sampleDiff, 0 ,sizeof(sampleDiff));
//    DesignBandpassFilterCoeff(fir_coefficient,SAMPLING_TIME,FREQ_MIN,FREQ_MAX,NUM_TAPS);

}

void HPF_Init(HPF_Filter *filt, float alpha)
{
    filt->x_prev = 0.0f;
    filt->y_prev = 0.0f;
    filt->alpha  = alpha;
}


/*End of File*/

