/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:   RPMcalculation.c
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

/*
 * RPMcalculation.c
 *
 *  Created on: 17-Jan-2024
 *      Author: akshay.mehrotra
 */

//#include "../../AMS_Drivers/RpmCALC/RPMcalculation.h"
#include "RPM_ADXL.h"
#include "RingBuff.h"
#include "stdbool.h"
#include "CPUTimer.h"
#include "button.h"
#include "filterFIR.h"
#include "../../AMS_Drivers/RpmADXL/RPM_ADXL.h"
#include "math.h"
#include <float.h>
#include "RPMcalculation.h"
#define MIN_FREQUENCY_HZ    1
#define NO_RPM_FREQUENCY_HZ 0.5
#define MIN_FREQUENCY_VALUE    30.0
#define MAX_FREQUENCY_VALUE     870.0
#define CPU_FREQUENCY       90
#define TIMER_PRESCALER     1
#define MIN_MAGNITUDE_4WHEELER     10


#define SYSCLK_PERIOD_FACTOR 11.05   // 1/SYSCLK
#define NANOSECOND_CONV_FACTOR 1000000  //in Nanosecond

#define RPM_COUNTS  5
float maxMagnitudeX = 0.0f;
float maxMagnitudeY = 0.0f;
float maxMagnitudeZ = 0.0f;
Uint16 RPM[RPM_COUNTS]= {0} ;
Uint32 TotalFftTime = 0;
Uint16 FirstRPM = 0;
static double TimeperiodInMs=0;
double CountOfTimperiod=0;
Uint16 sampleDiff[1024];
Uint16 RPM_4wheel_X = 0;
Uint16 RPM_4wheel_Y = 0;
Uint16 RPM_4wheel_Z = 0;
extern button_t *pButton;
extern bool RPM_CALC_FLAG;
extern Timer1ms ttlPulseTimer;
extern Timer1ms rpmCountdownTo0;
extern double ECap2Val[100];
extern Uint16  Sensor_count ;
extern FIRFilter lowPassFilter;
extern FIRFilter lpfX, lpfY, lpfZ;
extern float firBuffer[1024];
extern Uint16 x_data_3;
extern Uint16 y_data_3;
extern Uint16 z_data_3;
extern bool DISPLAY_RESET_FLAG ;

extern Uint16 peakIndex = 0;
Uint16 Peakbin = 0;
Uint16 k_fire = 0;

float Noise_Floor = 0;
Uint16 min_init_rpm = 600;
Uint16 max_init_rpm = 1500;
Uint16 min_k_crank_pred = 0;
Uint16 max_k_crank_pred = 0;
float k_crank = 0;
float f_crank = 0;
float rpm_crank=0;
float smooth_rpm_crank=0;
float smooth_k_crank=0;
float PrevCrank=0, Proc_crank=0;
#define FFT_HALF_SIZE   (RFFT_SIZE / 2)
static float RFFTmagAccum[FFT_HALF_SIZE];
static Uint16 fftFrameCount = 0;
static Uint16 useAccum = 0;

float k_refined=0, k15_refined=0, k2_refined=0, k1_refined, dist=0;

SensorAxis_e MountingAxis;


static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 RPM);
Uint16 RpmCaliberation(Uint16 rpm);
float calculateNyquistFrequency(float samplingFrequency);

float RFFTinBuff[RFFT_SIZE];
float CombinedMag[RFFT_SIZE/2];   // final fused spectrum
float MagX[RFFT_SIZE/2];
float MagY[RFFT_SIZE/2];
float MagZ[RFFT_SIZE/2];
extern HPF_Filter hpfX, hpfY, hpfZ;
static Uint16 rfftTwiddleInitDone = 0;
float energyX = 0, energyY = 0, energyZ = 0;

//void ProcessAxis(float *axisInput, float *MagOut);
void ProcessAxis(float *axisInput, float *MagOut, HPF_Filter *hpf, FIRFilter *lpf);
float HPF_Update(HPF_Filter *filt, float x);
void RFFT_TwiddleInitOnce(void);


float HPF_Update(HPF_Filter *filt, float x)
{
    // y[n] = alpha * ( y[n-1] + x[n] - x[n-1] )
    float y;
    y = filt->alpha * (filt->y_prev + x - filt->x_prev);
    filt->x_prev = x;
    filt->y_prev = y;
    return y;
}

void CalculationButtonStateMachine()
{
    static Uint16 temp1=0;
    static Uint16 LastCount=0;
    switch(pButton->state)
    {
    case FOUR_WHEELER_MODE :
        if(RPM_CALC_FLAG == true)
        {
            if(Sensor_count != LastCount)
            {
                if(temp1 == 0)
                {
                    temp1 =CpuTimer0.InterruptCount;
                }
                sampleDiff[Sensor_count] = CpuTimer0.InterruptCount - temp1;
                temp1 = CpuTimer0.InterruptCount;
                LastCount = Sensor_count;
            }

            AdxlBufferTick(); //moved to timer0_isr

            if((Sensor_count > RFFT_SIZE) && RPM_4wheel <= 500)
            {
                Rpm4WheelCalcTask();
                Sensor_count = 0;
            }
            else if((Sensor_count % 256 == 0) && RPM_4wheel > 500)
            {
                Rpm4WheelCalcTask();
            }
            if(Sensor_count>RFFT_SIZE)
            {
                Sensor_count = 0;
            }
            RPM_CALC_FLAG =false;
        }
        break;

    case TWO_WHEELER_MODE :
        if(pButton->subState2 == TWO_WHEELER_SINGLE_PULSE || pButton->subState2 == TWO_WHEELER_DEFAULT_STATE )
        {
            Rpm2WheelCalcTask(PULSE_SINGLE);
        }
        else if (pButton->subState2 == TWO_WHEELER_DOUBLE_PULSE)
        {
            Rpm2WheelCalcTask(PULSE_DOUBLE);
        }
        break;

    default:
        break;
    }
}

void ProcessAxis(float *axisInput, float *MagOut, HPF_Filter *hpf, FIRFilter *lpf)
{
    Uint16 i;
    // -------- FILTER + COPY ----------
    for(i = 0; i < RFFT_SIZE; i++)
    {
//        float hpOut = HPF_Update(hpf, axisInput[i]);
//        RFFTinBuff[i] = FIRFilterUpdate(lpf, hpOut);
        RFFTinBuff[i] = FIRFilterUpdate(&lowPassFilter, axisInput[i]);
    }
    // -------- FILTER + COPY ----------
    RFFT_f32_win(&RFFTinBuff[0], (float *)&fftWindow, RFFT_SIZE);

    // -------- FFT SETUP ----------
    hnd_rfft->FFTSize   = RFFT_SIZE;
    hnd_rfft->FFTStages = RFFT_STAGES;
    hnd_rfft->InBuf     = &RFFTinBuff[0];
    hnd_rfft->OutBuf    = &RFFToutBuff[0];
    hnd_rfft->MagBuf    = &RFFTmagBuff[0];
    hnd_rfft->CosSinBuf = &RFFTF32Coef[0];

    // -------- CLEAR BUFFERS ----------
    for (i = 0; i < RFFT_SIZE; i++)
        RFFToutBuff[i] = 0;

    for (i = 0; i < RFFT_SIZE/2; i++)
        RFFTmagBuff[i] = 0;

    // -------- FFT ----------
    RFFT_f32(hnd_rfft);
    RFFT_f32_mag(hnd_rfft);

    for (i = 2; i < RFFT_SIZE/2; i++)
    {
        MagOut[i] = RFFTmagBuff[i];
    }
}

Uint16 FpuFftTick(Uint8 cylinder)
{
    GpioDataRegs.GPATOGGLE.bit.GPIO12 = 1;
    RFFT_TwiddleInitOnce();
    static Uint32 rpmSum = 0;          // running sum for moving average
    static float smoothedRPM = 0.0f;

    // Locals
    Uint16 peakIndex = 0;
    float fft_size = RFFT_SIZE;
    float avgSampleT = 0;
    float  frequencyX = 0;
    maxMagnitudeX = 0.0f;
    maxMagnitudeY = 0.0f;
    maxMagnitudeZ = 0.0f;
    SensorAxis_e MountingAxis;

    static Uint32 fftTimeStart = 0;
    static float MagPerFreqRatio = 0;
    static Uint16 RPMreset=0;
    static Uint16 j=0;
    fftTimeStart = CpuTimer0.InterruptCount;
    MountingAxis = AxisSelection(x_data_3, y_data_3, z_data_3);

    Uint16 i=0;
    for(i=0; i < RFFT_SIZE; i++)
    {
        RFFTin1Buff[i]=  FIRFilterUpdate(&lowPassFilter,test_inputX[i]);
    }

    avgSampleT=2.01; //2.01

    hnd_rfft->FFTSize   = RFFT_SIZE;
    hnd_rfft->FFTStages = RFFT_STAGES;
    hnd_rfft->InBuf     = &RFFTin1Buff[0];  //Input buffer
    hnd_rfft->OutBuf    = &RFFToutBuff[0];  //Output buffer
    hnd_rfft->MagBuf    = &RFFTmagBuff[0];  //Magnitude buffer
    hnd_rfft->CosSinBuf = &RFFTF32Coef[0];  //Twiddle factor buffer
//    RFFT_f32_sincostable(hnd_rfft);         //Calculate twiddle factor


    for (i=0; i < RFFT_SIZE; i++)
    {
        RFFToutBuff[i] = 0;               //Clean up output buffer
    }

    for (i=0; i <= RFFT_SIZE/2; i++){
        RFFTmagBuff[i] = 0;                //Clean up magnitude buffer
    }

    RFFT_f32_win(&RFFTin1Buff[0], (float *)&fftWindow, fft_size);

    RFFT_f32(hnd_rfft);                     //Calculate real FFT
    RFFT_f32_mag(hnd_rfft);                 //Calculate magnitude

    for (i =2; i <= RFFT_SIZE/2; ++i)
    {
        if ((RFFTmagBuff[i] > maxMagnitudeX) )//
        {
            maxMagnitudeX = RFFTmagBuff[i];
            peakIndex = i;
        }
    }

    frequencyX = (avgSampleT * peakIndex * 1000) / (fft_size);

    MagPerFreqRatio =  frequencyX/maxMagnitudeX ;

    if(MagPerFreqRatio >= 0 &&  MagPerFreqRatio < 8 && frequencyX >40 && frequencyX <400)
    {
        RPM_4wheel_X= RpmValue(frequencyX,cylinder,RPM_4wheel_X);
    }
    if(maxMagnitudeX < MIN_MAGNITUDE_4WHEELER )
    {
        RPM_4wheel_X = 0;
    }
    if(RPMreset == 0)
    {
        setTimeout(&rpmCountdownTo0,1000);
    }
    else if(RPMreset > 7 && checkTimeout(&rpmCountdownTo0))
    {
        {
            int i=0;
            for(i = 0;i<RPM_COUNTS; i ++)
            {
                RPM[i]=0;
            }
        }
        rpmSum = 0;
        j=0;
        RPM_4wheel = 0;
        RPM_4wheel_X = 0;
        RPMreset = 0;
        DISPLAY_RESET_FLAG = true;
        checkTimeout(&rpmCountdownTo0);
        return 1;
    }
    if(frequencyX<40)
    {
        RPMreset++;
        if((frequencyX > MIN_FREQUENCY_VALUE && frequencyX < MAX_FREQUENCY_VALUE)  )
        {
            RPMreset=0;
        }
        else if(frequencyX > MAX_FREQUENCY_VALUE )
        {
            RPM_4wheel_X = RPM[j-1];
        }
    }

    Uint16 oldVal = RPM[j];
    Uint16 newVal = RPM_4wheel_X;
    rpmSum = (Uint32)((int32)rpmSum - oldVal + newVal);
    RPM[j] = newVal;
    RPM_4wheel = (Uint16)(rpmSum / RPM_COUNTS);
    j = (j + 1) % RPM_COUNTS;

    float dynamicAlpha = 0.25f;
    if (RPM_4wheel == 0) {
        smoothedRPM = 0;
    } else {
        smoothedRPM = (dynamicAlpha * (float)RPM_4wheel) + ((1.0f - dynamicAlpha) * smoothedRPM);
    }

    Uint16 finalOutput = (Uint16)(smoothedRPM + 0.5f); // Rounding

    if (finalOutput < 450)   RPM_4wheel = 0;
    else if (finalOutput > 6000)    RPM_4wheel = 0;
    else RPM_4wheel = finalOutput;

    TotalFftTime = CpuTimer0.InterruptCount - fftTimeStart;

    return 1;
}

Uint16 FpuFftTick_3Cyl(Uint8 cylinder)
{
    static Uint32 fftTimeStart = 0;
    fftTimeStart = CpuTimer0.InterruptCount;

    RFFT_TwiddleInitOnce();

    maxMagnitudeX = 0.0f;
    maxMagnitudeY = 0.0f;
    maxMagnitudeZ = 0.0f;

    MountingAxis = AxisSelection(x_data_3, y_data_3, z_data_3);

    int i=0;
    for (i = 0; i < RFFT_SIZE/2; i++)
    {
        CombinedMag[i] = 0.0f;
    }

    // Step 1: Process all axes
    ProcessAxis(test_inputX, MagX, &hpfX, &lpfX);
    ProcessAxis(test_inputY, MagY, &hpfY, &lpfY);
    ProcessAxis(test_inputZ, MagZ, &hpfZ, &lpfZ);

    // Step 2: Compute energy
    energyX = 0, energyY = 0, energyZ = 0;

//    for (i = 8; i < 250; i++) //most energy is in these bins only
//    {
//        energyX += MagX[i];
//        energyY += MagY[i];
//        energyZ += MagZ[i];
//    }
//
//    // Step 3: weights
//    float sumE = energyX + energyY + energyZ;
//    if (sumE < 1e-6f) sumE = 1e-6f;
//
//    float wx = energyX / sumE;
//    float wy = energyY / sumE;
//    float wz = energyZ / sumE;

    // Step 4: combine
    for (i = 0; i < RFFT_SIZE/2; i++)
    {
//        CombinedMag[i] = wx * MagX[i] + wy * MagY[i] + wz * MagZ[i];
        CombinedMag[i] = sqrtf(MagX[i]*MagX[i] + MagY[i]*MagY[i] + MagZ[i]*MagZ[i]);
    }

    //        int hasMeas = 0;
    //        AccumulateFFTMag(CombinedMag);
    //        if (fftFrameCount == 2 )
    //        {
    //            Uint16 k;
    //            /* Average the two frames */
    //            for (k = 0; k < FFT_HALF_SIZE; k++)
    //            {
    //                RFFTmagAccum[k] *= 0.5f;
    //            }
    //
    //            /* ---- USE ACCUMULATED MAGNITUDE ---- */
    //            k_crank = GetCrankPeak(RFFTmagAccum, RFFT_SIZE, smooth_rpm_crank);
    //
    //            /* Reset for next accumulation */
    //            fftFrameCount = 0;
    //            hasMeas = (k_crank > 0.0f);
    //        }
    //        else
    //        {
    //            hasMeas = 0;
    //        }

    /* ---------- Decide mode using TRACKED RPM ---------- */
    if (!useAccum && smooth_rpm_crank < 1800.0f)
    {
        useAccum = 1;
        fftFrameCount = 0;   // reset on mode entry
        //            memset(prevMag, 0, sizeof(prevMag));
    }
    else if (useAccum && smooth_rpm_crank > 2100.0f)
    {
        useAccum = 0;
        fftFrameCount = 0;   // reset on mode exit
    }

    /* ---------- LOW RPM: 2-FRAME ACCUMULATION ---------- */
    int hasMeas = 0;
    static float prevMag[FFT_HALF_SIZE];
    if (useAccum)
    {
        AccumulateFFTMag(CombinedMag);
        //            if (fftFrameCount == 0) fftFrameCount = 1;
        //            else fftFrameCount = 2;

        if (fftFrameCount == 2)
        {
            Uint16 k;
            for (k = 0; k < FFT_HALF_SIZE; k++)
            {
                RFFTmagAccum[k] = 0.5f * (prevMag[k] + CombinedMag[k]);
            }
            k_crank = GetCrankPeak(RFFTmagAccum, RFFT_SIZE, smooth_rpm_crank);
            fftFrameCount = 0;
            hasMeas = (k_crank > 0.0f);
            for (k = 0; k < FFT_HALF_SIZE; k++) prevMag[k] = CombinedMag[k];
        }
        else
        {
            Uint16 k = 0;
            for (k = 0; k < FFT_HALF_SIZE; k++) prevMag[k] = CombinedMag[k];
            k_crank = 0;   // explicitly signal "no new measurement yet"
            hasMeas = 0;
        }
    }
    /* ---------- HIGH RPM: SINGLE FRAME ---------- */
    else
    {
        k_crank = GetCrankPeak(CombinedMag, RFFT_SIZE, smooth_rpm_crank);
        hasMeas = (k_crank > 0.0f);
    }

    if(hasMeas){
        Proc_crank = k_crank;
    } else {
        Proc_crank = PrevCrank;           // if k_crank=0, proccrank = prevcrank
    }
    if (Noise_Floor < 50) Proc_crank = 0.0f;

    float a1 = 0.40, a2 = 0.20;
    smooth_k_crank = (a1 * (float)Proc_crank) + ((1.0f - a1) * smooth_k_crank);

    f_crank = (smooth_k_crank * 1000.0f ) / (RFFT_SIZE);
    rpm_crank = (f_crank*60.0f);

    float err = fabsf(rpm_crank - smooth_rpm_crank);
    a2 = 0.25f + 0.5f * (err / 600.0f);
    if (a2 > 0.7f) a2 = 0.7f;
    if (a2 < 0.25f) a2 = 0.25f;
    smooth_rpm_crank = (a2 * (float)rpm_crank) + ((1.0f - a2) * smooth_rpm_crank);

    if(hasMeas)
    {
        PrevCrank = k_crank;
    }

    Uint16 finalOutput = 0;
    finalOutput = (Uint16)(smooth_rpm_crank + 0.5f); // Rounding

    if (finalOutput < 450)   RPM_4wheel = 0;
    else if (finalOutput > 6000)    RPM_4wheel = 0;
    else RPM_4wheel = finalOutput;

    TotalFftTime = CpuTimer0.InterruptCount - fftTimeStart;

    return 1;
}

/*------------------original RpmValue code----------------------------------------------------------------
 * working fine with 4-cyl engine
 * -------------------------------------------------------------------------------------------------------*/
static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 RPM)
{
    float calculatedRPM = 0;
    int factor =cylinder;
    calculatedRPM = (peak_freq * 60)/(factor);

    if((calculatedRPM - (2 * RPM)) >= 0 && (calculatedRPM  < (3*RPM) ))
    {
        calculatedRPM = RPM/2;
    }

    if((calculatedRPM - (3 * RPM)) >= 0 && (calculatedRPM  < (4*RPM) ))
    {
        calculatedRPM = RPM/3;
    }

    if((calculatedRPM - (4 * RPM)) >= 0 && (calculatedRPM  < (5*RPM) ))
    {
        calculatedRPM = RPM/4;
    }

    return calculatedRPM;
}


/*-------------------------------------------------------------------------------------------------------*/
/* need to change avgsampleT = 1 or change 120 to 60 in rpm calculation
 * init will start from 1200 RPM, while the other says for 550RPM
 * but looks more stable, tested with 4-cyl engine
 * */
//static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 PrevRPM)
//{
//    float rpm = (peak_freq * 120.0f) / (float)cylinder;   // keep your existing mapping
//
//    if (PrevRPM < 200) {
//        return (Uint16)(rpm + 0.5f);
//    }
//
//    // Fix: divide the current estimate, not PrevRPM
//    if (rpm >= 2.0f * PrevRPM && rpm < 3.0f * PrevRPM) {
//        rpm *= 0.5f;                 // rpm /= 2
//    } else if (rpm >= 3.0f * PrevRPM && rpm < 4.0f * PrevRPM) {
//        rpm /= 3.0f;
//    } else if (rpm >= 4.0f * PrevRPM && rpm < 5.0f * PrevRPM) {
//        rpm /= 4.0f;
//    }
//
//    return (Uint16)(rpm + 0.5f);
//}

void Rpm4WheelCalcTask()
{
    ButtonSubState(pButton);
}

void Rpm2WheelCalcTask()
{
    static Uint32 temp1=0,temp2=0;
    static Uint32 currentPeriod = 0;
    if(currentPeriod != CpuTimer0.InterruptCount)
    {
        if(0 == CpuTimer0.InterruptCount % 502  )
        {
            if(temp1 !=ECap2Regs.CAP3)
            {
                temp2=0;
                temp1 = ECap2Regs.CAP3;
            }
            else
            {
                temp2++;
            }
            if(temp2 >= 5)
            {
                noRPM = true;
            }
            else
            {
                noRPM = false;
            }
        }
        currentPeriod = CpuTimer0.InterruptCount;
    }
    if(noRPM)
    {
        RPM_2wheel = 0;
    }
    else
    {
        Uint16 k=0;
        for(k=0;k<MAX_COUNT;k++)
        {
            CountOfTimperiod += ECap2Val[k];
        }
        /*Average of Timeperiod samples */
        CountOfTimperiod= CountOfTimperiod / k;

        double frequencyHz = 9000000.0 / CountOfTimperiod;

        /*Time period in ms */
        TimeperiodInMs = ((CountOfTimperiod*SYSCLK_PERIOD_FACTOR)/NANOSECOND_CONV_FACTOR);
        /*RPM calculate  and Check if frequency is above the minimum required * */
        //        if(TimeperiodInMs >1 && frequencyHz >= MIN_FREQUENCY_HZ)
        //        {


        RPM_2wheel = 2*(60000/TimeperiodInMs);// multiply by 2 for double pulse bikes

        //        }
        //        else if(frequencyHz < NO_RPM_FREQUENCY_HZ)
        //        {
        //            RPM_2wheel = 0;
        //            TimeperiodInMs = 0;
        //        }
        //        else
        //        {
        //            RPM_2wheel = 0;
        //        }
        /*RPM normalize */
        if(RPM_2wheel > 10000 || RPM_2wheel < 500)
        {
            RPM_2wheel = 0;
        }
    }
}

Uint16 RpmCaliberation(Uint16 rpm)
{
    Uint16 calRPM = 0;
    if(rpm>1950 && rpm<2050)
    {
        delta = rpm - 2000;
        if(delta>0)
        {
            calRPM = rpm-delta;
        }
        else
        {
            calRPM = rpm + (-delta);
        }
    }
    return calRPM;
}

float calculateNyquistFrequency(float samplingFrequency) {
    return samplingFrequency / 2.0;
}

// Function to calculate the absolute difference between two RPM values
Uint16 absoluteDifference(Uint16 current, Uint16 previous)
{
    return abs(current - previous);
}

float GetCrankPeak(const float *mag, Uint16 fftSize, float PrevRPM)
{
    // combined magnitude of all three axis is passed as mag varibale

    Uint16 k_lo, k_hi, low_rpm, high_rpm;
    float minCrankMag=0.0f;

    Noise_Floor = EstimateNoiseFloor(mag);              // getting avg noise floor

    //    if (PrevRPM < 2100) {                               // 0 to 2100 --> 1.5 x noise
    //        minCrankMag = 1.5f * Noise_Floor;
    //    } else if (PrevRPM < 2500) {    s                    // 2100 to 2500 --> 3 x noise
    //        minCrankMag = 3.0f * Noise_Floor;
    //    } else {                                            // above 2500  --> 3 x noise
    //        minCrankMag = 4.0f * Noise_Floor;
    //    }
    if (Noise_Floor > 50) {
        minCrankMag = 2.0f * Noise_Floor;  //ford = 1.5x //tigor(cng) 1.25x
    } else {
        return 0.0f;
    }


    //-----------------------------------------------------------------------------------------------------
    /*This is Whitening noise calculations, magW is the output buffer.
     * To use this mag needs to be replaces by magW in below statements*/

    //    static float magW[FFT_HALF_SIZE];                 // declaring output buffer
    //    WhitenMag_MA(mag, magW, (fftSize/2));             // calling function
    //    minCrankMag = 1.20f;                              // used with magW
    //-----------------------------------------------------------------------------------------------------

//    if (PrevRPM < (max_init_rpm - 100)) {               // high_rpm = 1.3 x (PrevRPM or max_init_rpm)
//        high_rpm = max_init_rpm*1.30f;
//    } else {
//        high_rpm = PrevRPM*1.30f;
//    }
//    if (min_init_rpm < (PrevRPM*0.7f)) {                // low_rpm = 0.7 x (PrevRPM or min_init_rpm)
//        low_rpm = PrevRPM*0.7f;
//    } else {
//        low_rpm = min_init_rpm;
//    }
    low_rpm = 600;
    high_rpm = 4500;
//    if (dist > 7) high_rpm = 4500;

    min_k_crank_pred = ((low_rpm/60.0f) * fftSize / (1000.0f));             // calculating min bin index
    k_lo = min_k_crank_pred ;

    max_k_crank_pred = ((high_rpm/60.0f) * fftSize / (1000.0f));            // calculating max bin index
    k_hi = max_k_crank_pred;

    BinCand B1  = FindBestPeak(mag, k_lo, k_hi, Noise_Floor, minCrankMag, (fftSize/2));             //capturing crank freq from array
    float B1max = Max3(mag, B1.k);

    float k15 = B1.k * 1.5f;                                                                        // capturing 1.5th harmonic of crank freq from array
    float k15_lo = k15*0.9f;
    float k15_hi = k15*1.1f;
    BinCand B15  = FindBestPeak(mag, k15_lo, k15_hi, Noise_Floor, minCrankMag, (fftSize/2));
    float B15max = Max3(mag, B15.k);

    float k2 = B1.k * 2.0f;                                                                         // capturing 2nd harmonic of crank freq from array
    float k2_lo = k2*0.9f;
    float k2_hi = k2*1.1f;
    BinCand B2  = FindBestPeak(mag, k2_lo, k2_hi, Noise_Floor, minCrankMag, (fftSize/2));
    float B2max = Max3(mag, B2.k);
//
//    float k3 = B1.k * 3.0f;                                                                         // capturing 2nd harmonic of crank freq from array
//    float k3_lo = k3*0.9f;
//    float k3_hi = k3*1.1f;
//    BinCand B3  = FindBestPeak(mag, k3_lo, k3_hi, Noise_Floor, minCrankMag, (fftSize/2));
//    float B3max = Max3(mag, B3.k);
//
//    float k05 = B1.k * 0.5f;                                                                         // capturing 2nd harmonic of crank freq from array
//    float k05_lo = k05*0.9f;
//    if (k05_lo < 10) k05_lo = 10;   // clamp of 600 rpm
//    float k05_hi = k05*1.1f;
//    BinCand B05  = FindBestPeak(mag, k05_lo, k05_hi, Noise_Floor, minCrankMag, (fftSize/2));
//    float B05max = Max3(mag, B05.k);
//
//    float k075 = B1.k * 0.75f;                                                                         // capturing 2nd harmonic of crank freq from array
//    float k075_lo = k075*0.9f;
//    if (k075_lo < 10) k075_lo = 10;   // clamp of 600 rpm
//    float k075_hi = k075*1.1f;
//    BinCand B075  = FindBestPeak(mag, k075_lo, k075_hi, Noise_Floor, minCrankMag, (fftSize/2));
//    float B075max = Max3(mag, B075.k);
//
//    float k066 = B1.k * 0.66f;                                                                         // capturing 2nd harmonic of crank freq from array
//    float k066_lo = k066*0.9f;
//    if (k066_lo < 10) k066_lo = 10;   // clamp of 600 rpm
//    float k066_hi = k066*1.1f;
//    BinCand B066  = FindBestPeak(mag, k066_lo, k066_hi, Noise_Floor, minCrankMag, (fftSize/2));
//    float B066max = Max3(mag, B066.k);

    /*
    Hypothesis-H1 (B1 is crank): expects 1.5×, 2×, 3× --> B15max, B2max, B3max
    Hypothesis-H2 (B1 is 2× crank): expects 0.5× (crank), 0.75× (1.5× crank) --> B05max, B075max
    Hypothesis-H3 (B1 is 1.5× crank): expects 2/3× (crank) --> B066max
     */

//    float eps = 1e-6f;
//    float r1   = B1max  / (B1max + eps);
//    float r15  = B15max / (B1max + eps);
//    float r2   = B2max  / (B1max + eps);
//    float r3   = B3max  / (B1max + eps);
//    float r05  = B05max / (B1max + eps);
//    float r075 = B075max/ (B1max + eps);
//    float r066 = B066max/ (B1max + eps);
//
//    float e1   = (B1.valid)  ? r1  : 0.0f;
//    float e15  = (B15.valid) ? r15  : 0.0f;
//    float e2   = (B2.valid)  ? r2   : 0.0f;
//    float e3   = (B3.valid)  ? r3   : 0.0f;
//    float e05  = (B05.valid) ? r05  : 0.0f;
//    float e075 = (B075.valid)? r075 : 0.0f;
//    float e066 = (B066.valid)? r066 : 0.0f;
//
//    float S1 = (B15.valid + B2.valid + B3.valid) + (e15 + e2 + e3);
//    float S2 = (B05.valid + B075.valid)          + (e05 + e075);
//    float S15= (B15.valid)                       + (e15);
//    float S  = (B1.valid)                        + (e1);
//
//    if (PrevRPM < 2100.0f && B1.valid)
//    {
//        if (S2 > S1) {
//            k1_refined = B1.k * 0.5f;
//            return B1.k * 0.5f;
//        } else {
//            k1_refined = B1.k;
//            return B1.k;
//        }
//    }
//    if (PrevRPM > 2100.0f && B1.valid && B15.valid)
//    {
//        if (S15 > S)
//            return B15.k / 1.5f;
//        else
//            return B1.k;
//    }

    const float MIN_SNR_1X = 1.1f;     // tune
    const float DOMINANCE  = 1.35f;    // tune (how much stronger to accept harmonic)
    // If 2× is detected strongly but 1× exists reasonably, choose 1×
    if (B2.valid && B1.valid && B1.snr >= MIN_SNR_1X) {
        // Even if p2 is stronger, keep 1× unless p1 is very weak
        if (B2.snr > DOMINANCE * B1.snr && PrevRPM > 2100.0f) {
            // at higher rpm, 2× might be acceptable (optional)
            return B2.k/2;
        } else {
            return B1.k;
        }
    }
//        if (PrevRPM < 2100.0f && B1.valid) {
//            k1_refined = B1.k;
//            return B1.k;
//        }
    if (PrevRPM < 2100.0f && !B1.valid && B2.valid) {
        k2_refined = B2.k * 0.5;
        return B2.k * 0.5f;
    }
    if (PrevRPM > 2100.0f && B1.valid && B15.valid) {
        if (B15.snr > 1.15f * B1.snr) {  //ford 1.15x //tigor(cng) 1.5x //1.5x is also okay on ford
            k15_refined = B15.k/1.5f;;
            return B15.k / 1.5f;
        } else {
            k_refined = B1.k;
            return B1.k;
        }
    }
    //    if (PrevRPM < 2100){
    //        return k_refined;
    //    } else {
    //        /* ---------------- Decision logic (VERY IMPORTANT) ---------------- */
    //        if (SNRk1 > 0.0f && SNRk15 > 0.0f) {
    //            /* Use firing order only if clearly dominant */
    //            if (SNRk15 > 1.1f * SNRk1) {
    //                return k15_refined / 1.5f;   // convert back to crank bin
    //            } else {
    //                return k_refined;
    //            }
    //        }
    //    }

    return 0.0f;  // no valid detection
}


//float GetCrankPeak(const float *mag, Uint16 fftSize, float PrevRPM)
//{
//    Uint16 k_lo, k_hi, low_rpm, high_rpm;
//    float minCrankMag=0.0f;
//
//    Noise_Floor = EstimateNoiseFloor(mag);              // getting avg noise floor
//    static float magW[FFT_HALF_SIZE];
//    WhitenMag_MA(mag, magW, (fftSize/2));
//
//    //    if (PrevRPM < 2100) {                               // 0 to 2100 --> 1.5 x noise
//    //        minCrankMag = 1.5f * Noise_Floor;
//    //    } else if (PrevRPM < 2500) {    s                    // 2100 to 2500 --> 3 x noise
//    //        minCrankMag = 3.0f * Noise_Floor;
//    //    } else {                                            // above 2500  --> 3 x noise
//    //        minCrankMag = 4.0f * Noise_Floor;
//    //    }
//    minCrankMag = 1.5f * Noise_Floor;  //ford = 1.5x //tigor(cng) 1.25x
////    minCrankMag = 1.20f; // used with magW
//
//    if (PrevRPM < (max_init_rpm - 100)) {               // high_rpm = 1.3 x (PrevRPM or max_init_rpm)
//        high_rpm = max_init_rpm*1.30f;
//    } else {
//        high_rpm = PrevRPM*1.30f;
//    }
//    //    if (min_init_rpm < (PrevRPM*0.7f)) {                // low_rpm = 0.7 x (PrevRPM or min_init_rpm)
//    //        low_rpm = PrevRPM*0.7f;
//    //    } else {
//    //        low_rpm = min_init_rpm;
//    //    }
//    low_rpm = 600;
//    if (dist > 7) high_rpm = 4500;
//    //    if (dist > 7) high_rpm = PrevRPM*1.30f + 300; // not tested
//
//    min_k_crank_pred = ((low_rpm/60.0f) * fftSize / (1000.0f));             // calculating min bin index
//    k_lo = min_k_crank_pred ;
//
//    max_k_crank_pred = ((high_rpm/60.0f) * fftSize / (1000.0f));            // calculating max bin index
//    k_hi = max_k_crank_pred;
//
//    /*
//     * If B1 is crank, it should have support at 1.5×, 2×, 3×.
//    If B1 is actually 2× crank, it should have support at 0.5× and 0.75×.
//    If B1 is actually 1.5× crank, it should have support at 2/3×.
//     */
//
//    BinCand B1  = FindBestPeak(mag, k_lo, k_hi, Noise_Floor, minCrankMag, (fftSize/2));             //capturing crank freq from array
//
//    float kA = B1.k;
//
//    float kB = FoldBack(mag, FFT_HALF_SIZE, kA);
//
//    // 6) Strong harmonic filtration: evaluate which candidate has a more consistent family
//    float sA = HarmonicFamilyScore3Cyl(mag, FFT_HALF_SIZE, kA);
//    float sB = HarmonicFamilyScore3Cyl(mag, FFT_HALF_SIZE, kB);
//
//    float kBest = (sB > sA) ? kB : kA;
//    float sBest = (sB > sA) ? sB : sA;
//
//    if (sBest < 4.5f) {
//        return 0.0f;
//    }
//
//    return kBest
//}

float EstimateNoiseFloor(const float *mag)
{
    float sum = 0.0f;
    int count = 0;
    int k = 0, start_bin=0, end_bin=0;

    start_bin = 175;
    end_bin = 220;

    for (k = start_bin; k < end_bin; k++)
    {   // low-frequency quiet region
        sum += mag[k];
        count++;
    }
    return (count > 0) ? (sum / count) : 0.0f;
}

void AccumulateFFTMag(const float *mag)
{
    Uint16 k;

    if (fftFrameCount == 0)
    {
        /* First frame: copy */
        for (k = 0; k < FFT_HALF_SIZE; k++)
        {
            RFFTmagAccum[k] = mag[k];
        }
        fftFrameCount = 1;
    }
    else
    {
        /* Second frame: accumulate */
        for (k = 0; k < FFT_HALF_SIZE; k++)
        {
            RFFTmagAccum[k] += mag[k];
        }
        fftFrameCount = 2;
    }
}

static BinCand FindBestPeak(const float *mag, Uint16 k_lo, Uint16 k_hi, float noise, float minMag, Uint16 fftHalf)
{
    // combined magnitude of all three axis is passed as mag varibale

    BinCand c = {0.0f, 0.0f, 0.0f, 0};

    if (k_lo < 2) k_lo = 2;
    if (k_hi > fftHalf - 2) k_hi = fftHalf - 2;
    if (k_lo >= k_hi) return c;

    Uint16 k=0;
    for (k = k_lo; k <= k_hi; k++)
    {
        if (mag[k] > minMag && mag[k] >= mag[k-1] && mag[k] >= mag[k+1])
        {
            float snr = mag[k] / noise;
            float num = mag[k-1]*(k-1) + mag[k]*k + mag[k+1]*(k+1);
            float den = mag[k-1] + mag[k] + mag[k+1];
            float k_ref = (den > 1e-12f) ? (num / den) : (float)k;
            // pick best SNR within band
            if (snr > c.snr)
            {
                c.snr = snr;
                c.k = k_ref;
                c.mag = mag[k];
                c.valid = 1;
            }
        }
    }
    return c;
}

static float FoldBack(const float *mag, Uint16 fftHalf, float kCand)
{
    // combined magnitude of all three axis is passed as mag varibale

    float kInt = (kCand + 0.5f);
    if (kInt < 2 || kInt > (int)fftHalf-2) return kCand;

    float p1 = Max3(mag, kInt);   // energy near candidate
    float p05 = Max3(mag, 0.5*kInt);
    float p075 = Max3(mag, 0.75*kInt);
    float p066 = Max3(mag, 0.66*kInt);

    // 2× lock evidence: both half and 0.75× should show support
    if (p05 > 0.35f*p1 && p075 > 0.25f*p1) {
        return 0.5f * kCand;
    }
    // 1.5× lock evidence: 2/3× should show support
    if (p066 > 0.35f*p1) {
        return (2.0f/3.0f) * kCand;
    }
    return kCand;
}


static float Max3(const float *mag, float kf)
{
    int k = (int)(kf + 0.5f);
    if (k < 2 || k >= FFT_HALF_SIZE - 2) return 0.0f;

    float a = mag[k-1];
    float b = mag[k];
    float c = mag[k+1];
    float m = (a > b) ? a : b;
    return (c > m) ? c : m;
}

static float Avg3(const float *mag, int k)
{
    float a = mag[k-1];
    float b = mag[k];
    float c = mag[k+1];
    float m = (a + b + c) / 3.0f;
    return m;
}

void RFFT_TwiddleInitOnce(void)
{
    if (rfftTwiddleInitDone) return;

    hnd_rfft->FFTSize   = RFFT_SIZE;
    hnd_rfft->FFTStages = RFFT_STAGES;
    hnd_rfft->CosSinBuf = &RFFTF32Coef[0];

    RFFT_f32_sincostable(hnd_rfft);

    rfftTwiddleInitDone = 1;
}

static void WhitenMag_MA(const float *mag, float *magW, int half)
{
    const int W = 6; // +/-6 bins => 13-bin baseline
    int k = 0;
    for (k = 0; k < half; k++)
    {
        float s = 0.0f; int c = 0; int i=0;
        for (i = k - W; i <= k + W; i++)
        {
            if (i >= 0 && i < half) { s += mag[i]; c++; }
        }
        float base = (c > 0) ? (s / (float)c) : 0.0f;
        magW[k] = mag[k] / (base + 1e-6f);
    }
}


//static float HarmonicFamilyScore3Cyl(const float *magW, int half, float kCrank)
//{
//    float e1  = Max3(mag, 1.0f*kCrank);
//    float e15 = Max3(mag, 1.5f*kCrank);
//    float e2  = Max3(mag, 2.0f*kCrank);
//    float e3  = Max3(mag, 3.0f*kCrank);
//
//    // Simple, mostly unweighted consistency sum:
//    // (3× is slightly downweighted because it can be structure/noise-heavy.)
//    return (e1 + e15 + e2 + 0.7f*e3);
//}

