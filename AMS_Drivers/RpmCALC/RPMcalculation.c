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

float RFFTinBuff[RFFT_SIZE];
float CombinedMag[RFFT_SIZE/2];   // final fused spectrum
float MagX[RFFT_SIZE/2];
float MagY[RFFT_SIZE/2];
float MagZ[RFFT_SIZE/2];
extern HPF_Filter hpfX, hpfY, hpfZ;
static Uint16 rfftTwiddleInitDone = 0;


void ProcessAxis(float *axisInput, float *MagOut, HPF_Filter *hpf, FIRFilter *lpf);
float HPF_Update(HPF_Filter *filt, float x);
void RFFT_TwiddleInitOnce(void);
static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 RPM);
Uint16 RpmCaliberation(Uint16 rpm);
float calculateNyquistFrequency(float samplingFrequency);


/*==========================================================================================================*/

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

Uint16 FpuFftTick(Uint8 cylinder)
{
    RFFT_TwiddleInitOnce();
    GpioDataRegs.GPATOGGLE.bit.GPIO12 = 1;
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

float HPF_Update(HPF_Filter *filt, float x)
{
    // y[n] = alpha * ( y[n-1] + x[n] - x[n-1] )
    float y;
    y = filt->alpha * (filt->y_prev + x - filt->x_prev);
    filt->x_prev = x;
    filt->y_prev = y;
    return y;
}

void ProcessAxis(float *axisInput, float *MagOut, HPF_Filter *hpf, FIRFilter *lpf)
{
    Uint16 i;
    // -------- FILTER + COPY ----------
    for(i = 0; i < RFFT_SIZE; i++)
    {
        float hpOut = HPF_Update(hpf, axisInput[i]);
        RFFTinBuff[i] = FIRFilterUpdate(lpf, hpOut);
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

    // -------- FUSION (MAX HOLD) ----------
    //    for (i = 0; i < RFFT_SIZE/2; i++)
    //    {
    //        if (RFFTmagBuff[i] > CombinedMag[i])
    //        {
    //            CombinedMag[i] = RFFTmagBuff[i];
    //        }
    //    }
}

Uint16 FpuFftTick_3Cyl(Uint8 cylinder)
{
    fftTimeStart = CpuTimer0.InterruptCount;

    RFFT_TwiddleInitOnce();
    static Uint32 fftTimeStart = 0;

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
    float energyX = 0, energyY = 0, energyZ = 0;

    for (i = 8; i < 250; i++) //most energy is in these bins only
    {
        energyX += MagX[i];
        energyY += MagY[i];
        energyZ += MagZ[i];
    }

    // Step 3: weights
    float sumE = energyX + energyY + energyZ + 1e-6f;

    float wx = energyX / sumE;
    float wy = energyY / sumE;
    float wz = energyZ / sumE;

    // Step 4: combine
    for (i = 0; i < RFFT_SIZE/2; i++)
    {
        CombinedMag[i] = wx * MagX[i] + wy * MagY[i] + wz * MagZ[i];
    }

    //        int hasMeas = 0;
    //        AccumulateFFTMag(RFFTmagBuff);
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
//        AccumulateFFTMag(CombinedMag);
        if (fftFrameCount == 0) fftFrameCount = 1;
        else fftFrameCount = 2;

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

    float a1 = 0.40, a2=0.20;

    if(hasMeas)
    {
        dist = fabsf(k_crank - PrevCrank);
        if (dist >= 50.0f) {
            Proc_crank = PrevCrank;
        } else {
            Proc_crank = k_crank;
        }
    }
    else
    {
        Proc_crank = PrevCrank;           // if k_crank=0, proccrank = prevcrank
    }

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
    CrankCand cc = CrankDetect3Cyl_Hybrid(mag, fftSize, PrevRPM, PrevCrank);
    if (!cc.valid) return 0.0f;
    return cc.k;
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
    BinCand c = {0.0f, 0.0f, 0.0f, 0};

    if (k_lo < 2) k_lo = 2;
    if (k_hi > fftHalf - 2) k_hi = fftHalf - 2;
    if (k_lo >= k_hi) return c;
    //    float noiseSafe = (noise > 1e-12f) ? noise : 1e-12f;
    //    const float MIN_SNR = 1.10f;   // tune
    Uint16 k=0;
    for (k = k_lo; k <= k_hi; k++)
    {
        // Plateau-friendly local peak: >= not >
        if (mag[k] > minMag && mag[k] >= mag[k-1] && mag[k] >= mag[k+1])
        {
            float snr = mag[k] / noise;
            //            if (snr < MIN_SNR) continue;
            // centroid refine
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


static inline float MagAtMax3(const float *m, float kf, int half)
{
    int k = (int)(kf + 0.5f);
    if (k < 2 || k >= half - 2) return 0.0f;

    float a = m[k-1], b = m[k], c = m[k+1];
    float mx = (a > b) ? a : b;
    return (c > mx) ? c : mx;
}

static CrankCand CrankDetect3Cyl_Comb(const float *mag, Uint16 fftSize, float prevRPM, float prevK)
{
    CrankCand out = {0.0f, 0.0f, 0};
    const int half = (int)(fftSize/2);
    const float Fs = 1000.0f;

    static float magW[FFT_HALF_SIZE];
    WhitenMag_MA(mag, magW, half);

    // Predict crank bin
    float k_pred;
    if (prevRPM > 300.0f) {
        k_pred = (prevRPM/60.0f) * ((float)fftSize/Fs);
    } else if (prevK > 2.0f) {
        k_pred = prevK;
    } else {
        k_pred = 25.0f; // ~1500 rpm guess
    }

    // Adaptive window
    float span = 0.30f * k_pred;
    if (span < 12.0f) span = 12.0f;
    if (span > 55.0f) span = 55.0f;

    int k_lo = (int)(k_pred - span);
    int k_hi = (int)(k_pred + span);
    if (k_lo < 4) k_lo = 4;
    if (k_hi > half - 4) k_hi = half - 4;
    if (k_lo >= k_hi) return out;

    // 3-cyl comb weights (tuned for your 2× dominance case)
    const float w1  = 0.70f;
    const float w15 = 1.00f;
    const float w2  = 0.85f;
    const float w3  = 0.55f;
    const float w45 = 0.25f;   // optional

    // Soft stability prior
    const float beta = 0.12f;

    float bestScore = 0.0f, secondScore = 0.0f;
    float bestK = 0.0f;

    for (int k = k_lo; k <= k_hi; k++)
    {
        float kk = (float)k;

        float s1  = MagAtMax3(magW, kk,        half);
        float s15 = MagAtMax3(magW, 1.5f*kk,   half);
        float s2  = MagAtMax3(magW, 2.0f*kk,   half);
        float s3  = MagAtMax3(magW, 3.0f*kk,   half);
        float s45 = MagAtMax3(magW, 4.5f*kk,   half);

        float comb = w1*s1 + w15*s15 + w2*s2 + w3*s3 + w45*s45;

        float err = fabsf(kk - prevK);
        float stab = 1.0f / (1.0f + beta*err);

        float score = comb * stab;

        if (score > bestScore) {
            secondScore = bestScore;
            bestScore = score;
            bestK = kk;
        } else if (score > secondScore) {
            secondScore = score;
        }
    }

    // Confidence = peakiness of score surface
    float ratio = (secondScore > 1e-6f) ? (bestScore/secondScore) : bestScore;

    // Reject ambiguous frame
    if (ratio < 1.08f) return out;

    // Explicit foldback eliminates 2× lock
    bestK = FoldBack3Cyl(magW, half, bestK);

    out.k = bestK;
    out.conf = ratio;
    out.valid = 1;
    return out;
}

static CrankCand CrankDetect3Cyl_SNR(const float *mag, Uint16 fftSize, float prevRPM, float prevK)
{
    CrankCand out = {0.0f, 0.0f, 0};
    const int half = (int)(fftSize/2);
    const float Fs = 1000.0f;

    static float magW[FFT_HALF_SIZE];
    WhitenMag_MA(mag, magW, half);

    // Band similar to your existing logic
    float high_rpm = (prevRPM < (float)(max_init_rpm - 100)) ? (max_init_rpm*1.30f) : (prevRPM*1.30f);
    float low_rpm  = 600.0f;

    int k_lo = (int)(((low_rpm/60.0f)  * (float)fftSize) / Fs);
    int k_hi = (int)(((high_rpm/60.0f) * (float)fftSize) / Fs);

    if (k_lo < 4) k_lo = 4;
    if (k_hi > half - 4) k_hi = half - 4;
    if (k_lo >= k_hi) return out;

    // In whitened domain, baseline ~1.0. Peaks > ~1.2 are meaningful.
    const float minMagW = 1.20f;

    float best = 0.0f;
    float bestK = 0.0f;

    for (int k = k_lo; k <= k_hi; k++)
    {
        if (magW[k] >= minMagW && magW[k] >= magW[k-1] && magW[k] >= magW[k+1])
        {
            if (magW[k] > best)
            {
                best = magW[k];
                // centroid refine
                float num = magW[k-1]*(k-1) + magW[k]*k + magW[k+1]*(k+1);
                float den = magW[k-1] + magW[k] + magW[k+1] + 1e-6f;
                bestK = num / den;
            }
        }
    }

    if (bestK <= 0.0f) return out;

    // foldback kills 2× lock
    bestK = FoldBack3Cyl(magW, half, bestK);

    out.k = bestK;
    out.conf = best;   // whitened peak height as confidence
    out.valid = 1;
    return out;
}

static CrankCand CrankDetect3Cyl_Hybrid(const float *mag, Uint16 fftSize, float prevRPM, float prevK)
{
    static Uint16 useSNR = 0;

    // hysteresis around your known good region
    if (!useSNR && prevRPM > 2100.0f) useSNR = 1;
    if ( useSNR && prevRPM < 1800.0f) useSNR = 0;

    CrankCand cComb = CrankDetect3Cyl_Comb(mag, fftSize, prevRPM, prevK);
    CrankCand cSnr  = CrankDetect3Cyl_SNR (mag, fftSize, prevRPM, prevK);

    // Low rpm: prefer comb strongly
    if (!useSNR)
    {
        if (cComb.valid) return cComb;
        if (cSnr.valid)  return cSnr;
        return (CrankCand){0.0f, 0.0f, 0};
    }

    // High rpm: prefer SNR (your proven region), comb as sanity fallback
    if (cSnr.valid && cComb.valid)
    {
        float diff = fabsf(cSnr.k - cComb.k);
        if (diff > 0.25f * cSnr.k && cComb.conf > 1.12f) return cComb;
        return cSnr;
    }
    if (cSnr.valid)  return cSnr;
    if (cComb.valid) return cComb;

    return (CrankCand){0.0f, 0.0f, 0};
}

static float FoldBack3Cyl(const float *magW, int half, float kCand)
{
    float P    = MagAtMax3(magW, kCand, half);
    float P05  = MagAtMax3(magW, 0.5f*kCand, half);         // crank if cand is 2×
    float P075 = MagAtMax3(magW, 0.75f*kCand, half);        // 1.5× if cand is 2×
    float P066 = MagAtMax3(magW, (2.0f/3.0f)*kCand, half);  // crank if cand is 1.5×

    // 2× lock evidence: both half and 0.75× should be present
    if (P05 > 0.35f*P && P075 > 0.25f*P) {
        return 0.5f*kCand;
    }

    // 1.5× lock evidence: 2/3× should be present
    if (P066 > 0.35f*P) {
        return (2.0f/3.0f)*kCand;
    }

    return kCand;
}
