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
#include <stdio.h>
#include "SCI.h"

#pragma CODE_SECTION(FpuFftTick, "ramfuncs");
#pragma CODE_SECTION(FpuFftTick_3Cyl, "ramfuncs");

Uint16 g_frameCount = 0;

extern SensorRingBuffer ADXL_ringBuffer_X;
extern SensorRingBuffer ADXL_ringBuffer_Y;
extern SensorRingBuffer ADXL_ringBuffer_Z;
extern FIRFilter lowPassFilter, lpfX, lpfY, lpfZ;

float smoothedRPM = 0.0f;

RFFT_F32_STRUCT rfft;
RFFT_F32_STRUCT_Handle hnd_rfft = &rfft;
const float fftWindow[RFFT_SIZE >> 1] = HANN1024;

Uint16 RPM_2wheel  = 0;
Uint16 finalOutput = 0;
Uint16 peakIndex   = 0;
Uint8  Mode = 0;
float RFFToutBuff[RFFT_SIZE];
float RFFTmagBuff[RFFT_SIZE/2+1] = {0};
float RFFTin1Buff[RFFT_SIZE];
float RFFTF32Coef[RFFT_SIZE];

#define MIN_FREQUENCY_HZ            1
#define NO_RPM_FREQUENCY_HZ         0.5
#define MIN_FREQUENCY_VALUE         30.0
#define MAX_FREQUENCY_VALUE         870.0
#define CPU_FREQUENCY               90
#define TIMER_PRESCALER             1
#define MIN_MAGNITUDE_4WHEELER      10
#define SYSCLK_PERIOD_FACTOR        11.05   // 1/SYSCLK
#define NANOSECOND_CONV_FACTOR      1000000  //in Nanosecond

#define JUMP_LIMIT                  500.0f                      // Allowed instantaneous jump
#define BAND                        50.0f                       // Candidate validation band
#define PERSIST_COUNT               3U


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

extern float firBuffer[1024];
extern Uint16 x_data_3;
extern Uint16 y_data_3;
extern Uint16 z_data_3;
extern bool DISPLAY_RESET_FLAG ;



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

SensorAxis_e MountingAxis;

float RFFTinBuff[RFFT_SIZE];
float CombinedMag[RFFT_SIZE/2];   // final fused spectrum
float MagX[RFFT_SIZE/2];
float MagY[RFFT_SIZE/2];
float MagZ[RFFT_SIZE/2];
extern HPF_Filter hpfX, hpfY, hpfZ;
static Uint16 rfftTwiddleInitDone = 0;

float energyX = 0, energyY = 0, energyZ = 0, max_w=0;
float B1max=0, B15max=0, B2max=0, B05max=0, B066max=0, B3max=0;
float k_refined=0, k15_refined=0, k2_refined=0, k1_refined=0, dist=0, k3_refined=0;
BinCand B1, B15, B05, B066, B2, B3;
char axis;

float  HPF_Update(HPF_Filter *filt, float x);
void   RFFT_TwiddleInitOnce(void);
static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 RPM);
Uint16 RpmCaliberation(Uint16 rpm);
float  calculateNyquistFrequency(float samplingFrequency);
Uint16 JumpFilter_Update(JumpFilter_t *filt, float sample);

JumpFilter_t RPM_Filter =
{
    .filtered = 0.0f,
    .candidate = 0.0f,
    .count = 0U,
    .firstSample = 1U
};

/*-----------------------------------------------------------------------------------------------------------------------------------------
 * --------------------------------------------------------------------------------------------------------------------------------------*/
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
    {
        static Uint32 lastFrame = 0;
        Uint32 n = AdxlGetSampleCount();
        static Uint32 lastN = 0, lastNTick = 0;
        if (n != lastN) { lastN = n; lastNTick = CpuTimer0.InterruptCount; }
        else if ((CpuTimer0.InterruptCount - lastNTick) > 200UL)   // no samples for 200 ms
        {
            RPM_4wheel   = 0;
            RPM_4wheel_X = 0;
        }
        if (n < lastFrame) lastFrame = 0;               // counter was reset by AdxlInit
//        Uint32 hop = (RPM_4wheel > 500) ? 128UL : (Uint32)RFFT_SIZE;
        Uint32 hop = 128;
        if (n >= RFFT_SIZE && (n - lastFrame) >= hop)
        {
            lastFrame = n;
            Rpm4WheelCalcTask();
        }
        break;
    }
//        if(RPM_CALC_FLAG == true) //true for each 1ms
//        {
//            if(Sensor_count != LastCount)
//            {
//                if(temp1 == 0)
//                {
//                    temp1 =CpuTimer0.InterruptCount;
//                }
//                sampleDiff[Sensor_count] = CpuTimer0.InterruptCount - temp1;
//                temp1 = CpuTimer0.InterruptCount;
//                LastCount = Sensor_count;
//            }
//
//            GpioDataRegs.GPASET.bit.GPIO12 = 1;
//            AdxlBufferTick();
//            GpioDataRegs.GPACLEAR.bit.GPIO12 = 1;
//
//            if((Sensor_count > RFFT_SIZE) && RPM_4wheel <= 500)
//            {
//                Rpm4WheelCalcTask();
//                Sensor_count = 0;
//            }
//            else if((Sensor_count % 128 == 0) && RPM_4wheel > 500)
//            {
//                Rpm4WheelCalcTask();
//            }
//            if(Sensor_count>RFFT_SIZE)
//            {
//                Sensor_count = 0;
//            }
//            RPM_CALC_FLAG =false;
//        }
//        break;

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

void ProcessAxis(float *axisInput, Uint32 oldest, float *MagOut, FIRFilter *lpf)
{
    Uint16 i;
    // -------- FILTER + COPY ----------
    for(i = 0; i < RFFT_SIZE; i++)
    {
        RFFTinBuff[i] = FIRFilterUpdate(lpf, axisInput[(oldest + i) & (RFFT_SIZE-1)]);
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

    MagOut[0] = 0.0f;
    MagOut[1] = 0.0f;
    for (i = 2; i < RFFT_SIZE/2; i++)
    {
        MagOut[i] = RFFTmagBuff[i];
    }
}

Uint16 FpuFftTick(Uint8 cylinder)
{
    Mode = 4;               // used for UART data to print
    static Uint32 fftTimeStart = 0;
    fftTimeStart = CpuTimer0.InterruptCount;
    RFFT_TwiddleInitOnce();
    static Uint32 rpmSum = 0;          // running sum for moving average
//    static float smoothedRPM = 0.0f;

    // Locals
    float fft_size = RFFT_SIZE;
    float avgSampleT = 2.01f;
    float frequencyX = 0.0f;
    maxMagnitudeX = 0.0f;
    maxMagnitudeY = 0.0f;
    maxMagnitudeZ = 0.0f;

    static float MagPerFreqRatio = 0;
    static Uint16 RPMreset=0;
    static Uint16 j=0;

    MountingAxis = AxisSelection(x_data_3, y_data_3, z_data_3);

    int i=0;
    for (i = 0; i < RFFT_SIZE/2; i++)
    {
        CombinedMag[i] = 0.0f;
    }

    // Step 1: Process all axes
    ProcessAxis(test_inputX, ADXL_ringBuffer_X.inData, MagX, &lpfX);   // MagX is the output buffer
    ProcessAxis(test_inputY, ADXL_ringBuffer_Y.inData, MagY, &lpfY);
    ProcessAxis(test_inputZ, ADXL_ringBuffer_Z.inData, MagZ, &lpfZ);

    for (i = 2; i < 256; i++)
    {
        float px = MagX[i] * MagX[i];
        float py = MagY[i] * MagY[i];
        float pz = MagZ[i] * MagZ[i];
        float p  = px + py + pz;                //float p  = wx*px + wy*py + wz*pz; (option-2)
        CombinedMag[i] = sqrtf(p);              // keep magnitude units if you want
    }

    for (i = 2; i <= RFFT_SIZE/2; ++i)
    {
        if ((CombinedMag[i] > maxMagnitudeX) )//
        {
            maxMagnitudeX = CombinedMag[i];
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
    if (rpmSum == 0 && newVal != 0)
    {
        Uint16 q;
        for (q = 0; q < RPM_COUNTS; q++) RPM[q] = newVal;
        rpmSum = (Uint32)newVal * RPM_COUNTS;
        smoothedRPM = (float)newVal;
        j = 0;
        oldVal = newVal;
    }
    rpmSum = (Uint32)((int32)rpmSum - oldVal + newVal);
    RPM[j] = newVal;
    RPM_4wheel = (Uint16)(rpmSum / RPM_COUNTS);
    j = (j + 1) % RPM_COUNTS;

    float dynamicAlpha = 0.50f;
    if (RPM_4wheel == 0) {
        smoothedRPM = 0;
    } else {
        smoothedRPM = (dynamicAlpha * (float)RPM_4wheel) + ((1.0f - dynamicAlpha) * smoothedRPM);
    }
    finalOutput = (Uint16)(smoothedRPM + 0.5f); // Rounding

//    finalOutput = JumpFilter_Update(&RPM_Filter, (Uint16)(smoothedRPM));

    if (finalOutput < 300)   RPM_4wheel = 300;
    else if (finalOutput > 6000)    RPM_4wheel = 6000;
    else RPM_4wheel = finalOutput;

    g_frameCount++;
    TotalFftTime = CpuTimer0.InterruptCount - fftTimeStart;

    return 1;
}

Uint16 FpuFftTick_3Cyl(Uint8 cylinder)
{
    Mode = 3;                                       // used for UART data to print
    bool accept           = true;
    const float dt        = 0.256f;                 // 256 ms update
    const float base_err  = 500.0f;                 // minimum tolerance
    const float gain      = 1.0f;                   // tune 0.7..1.5
    const float accel_max = 3000.0f;                // rpm/s (your change)
    const float delta_max = accel_max * dt;         // 768 rpm/update
    const float thr_cap   = base_err + delta_max;   // 1268 rpm absolute cap
    static float t_n=0, t_n1=0, t_n2=0, t_n3=0;
    static Uint16 t_valid = 0;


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
    ProcessAxis(test_inputX, ADXL_ringBuffer_X.inData, MagX, &lpfX);   // MagX is the output buffer
    ProcessAxis(test_inputY, ADXL_ringBuffer_Y.inData, MagY, &lpfY);
    ProcessAxis(test_inputZ, ADXL_ringBuffer_Z.inData, MagZ, &lpfZ);

    for (i = 2; i < 256; i++)
    {
        float px = MagX[i] * MagX[i];
        float py = MagY[i] * MagY[i];
        float pz = MagZ[i] * MagZ[i];
        float p  = px + py + pz;                //float p  = wx*px + wy*py + wz*pz; (option-2)
        CombinedMag[i] = sqrtf(p);              // keep magnitude units if you want
    }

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

    if(hasMeas){
        Proc_crank = k_crank;
    } else {
        Proc_crank = PrevCrank;                     // if k_crank=0, proccrank = prevcrank
    }
    if (Noise_Floor < 0.1f) Proc_crank = 0.0f;        // added to remove k_crank from calculation in case unplugged sensor, noise floor increased if sqrt not used

    float a1 = 0.40;
    smooth_k_crank = (a1 * (float)Proc_crank) + ((1.0f - a1) * smooth_k_crank);
    if(smooth_k_crank < 2) smooth_k_crank=0;

    f_crank = (smooth_k_crank * 1000.0f ) / (RFFT_SIZE);
    if (f_crank > 90.0f) {                                              // changed from 70 to 90 on 24-09-26 based on logs of Eco-sports on 4800RPM.
        rpm_crank = f_crank * (120.0f/(float)cylinder);
    } else {
        rpm_crank = (f_crank * 60.0f);
    }

    /*---- checking last 4 samples and reject one bad sample ------------------------------------------------------*/
    if (t_valid >= 4)
    {
        // Robust ramp indicator from trusted history
        float d0 = fabsf(t_n  - t_n1);
        float d1 = fabsf(t_n1 - t_n2);
        float d2 = fabsf(t_n2 - t_n3);
        float step = median3(d0, d1, d2);          // robust vs one bad sample

        // Dynamic threshold, capped by physics-based delta_max
        float thr = base_err + gain * step;
        if (thr < base_err) thr = base_err;
        if (thr > thr_cap)  thr = thr_cap;

        // Predict next RPM (constant-velocity model)
        float rpm_pred = 2.0f * t_n - t_n1;

        float e_pred = fabsf(rpm_crank - rpm_pred);

        // Distance to recent trusted values
        float e0 = fabsf(rpm_crank - t_n);
        float e1 = fabsf(rpm_crank - t_n1);
        float e2 = fabsf(rpm_crank - t_n2);
        float e3 = fabsf(rpm_crank - t_n3);

        float emin = e0;
        if (e1 < emin) emin = e1;
        if (e2 < emin) emin = e2;
        if (e3 < emin) emin = e3;

        // Reject only if far from BOTH prediction and history (spike signature)
        if ((e_pred > thr) && (emin > thr)) {
            accept = false;
        }
    }

    // Gate sample BEFORE smoothing to protect the averaging
    float rpm_in = accept ? rpm_crank : smooth_rpm_crank;  // freeze on reject
    /* to use this block in next section rpm_crank need to be changed with rpm_in*/
    /*---------------------------------------------------------------------------------------------------------*/

//    float err = fabsf(rpm_crank - smooth_rpm_crank);
//    a2 = 0.25f + 0.5f * (err / 600.0f);
//    if (a2 > 0.7f) a2 = 0.7f;
//    if (a2 < 0.25f) a2 = 0.25f;
//    smooth_rpm_crank = (a2 * (float)rpm_crank) + ((1.0f - a2) * smooth_rpm_crank);
//    finalOutput = (Uint16)(smooth_rpm_crank + 0.5f); // Rounding

    if(hasMeas) {
        PrevCrank = k_crank;
    }

//    finalOutput = JumpFilter_Update(&RPM_Filter, (Uint16)(rpm_crank+0.5f));
    finalOutput = (Uint16)(rpm_crank+0.5f);

    if (finalOutput < 300)   RPM_4wheel = 300;
    else if (finalOutput > 6000)    RPM_4wheel = 6000;
    else RPM_4wheel = finalOutput;

    g_frameCount++;
    TotalFftTime = CpuTimer0.InterruptCount - fftTimeStart;

    if (accept && hasMeas && (Noise_Floor >= 0.25f))
    {
        t_n3 = t_n2;
        t_n2 = t_n1;
        t_n1 = t_n;
        t_n  = smooth_rpm_crank;     // or rpm_crank if you prefer trusted-raw
        if (t_valid < 4) t_valid++;
    }

    return 1;
}

/*------------------original RpmValue code----------------------------------------------------------------
 * working fine with 4-cyl engine
 * -------------------------------------------------------------------------------------------------------*/
static Uint16 RpmValue(float peak_freq, Uint8 cylinder, Uint16 RPM)
{
    float calculatedRPM = 0;
    int factor = cylinder;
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

//static Uint16 RpmValue(float f, Uint8 cyl, Uint16 prev)
//{
//    float rpm = (f * 60.0f) / cyl;
//    Uint8 n;
//    if (prev > 0) {
//        for (n = 5; n >= 2; n--) {          // check 5x..2x
//            float cand = rpm / n;
//            if (fabsf(cand - prev) < 0.25f * prev) { rpm = cand; break; }
//        }
//    }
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
    bool noRPM = false;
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
    int16  delta = 0;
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

    if (Noise_Floor > 0.25f) {                             // doing the calculation only sensor is plugged. noise floor increased if sqrt not used
        minCrankMag = 5.0f * Noise_Floor;               //ford = 1.5x //tigor(cng) 1.25x
    } else {
        return 0.0f;
    }

    low_rpm = 600;
    high_rpm = 5500;
//    if (dist > 7) high_rpm = 4500;

    min_k_crank_pred = ((low_rpm/60.0f) * fftSize / (1000.0f));             // calculating min bin index
    k_lo = min_k_crank_pred ;

    max_k_crank_pred = ((high_rpm/60.0f) * fftSize / (1000.0f));            // calculating max bin index
    k_hi = max_k_crank_pred;

    B1  = FindBestPeak(mag, k_lo, k_hi, Noise_Floor, minCrankMag, (fftSize/2));             //capturing crank freq from array
    B1max = Max3(mag, B1.k);

    float k15    = B1.k * 1.5f;                                                                        // capturing 1.5th harmonic of crank freq from array
    float k15_lo = k15*0.9f;
    float k15_hi = k15*1.1f;
    if (k15_hi > 140) k15_hi = 140;
    B15  = FindBestPeak(mag, k15_lo, k15_hi, Noise_Floor, minCrankMag, (fftSize/2));
    B15max = Max3(mag, B15.k);

    float k066    = B1.k * 0.66f;//(1/1.5)                                                                       // capturing (1/1.5th) harmonic of crank freq from array
    float k066_lo = k066*0.9f;
    if (k066_lo < 8) k066_lo=8;
    float k066_hi = k066*1.1f;
    B066  = FindBestPeak(mag, k066_lo, k066_hi, Noise_Floor, minCrankMag, (fftSize/2));
    B066max = Max3(mag, B066.k);

    float k05    = B1.k * 0.5f;//(1/2)                                                                       // capturing (1/2nd) harmonic of crank freq from array
    float k05_lo = k05*0.9f;
    if (k05_lo < 8) k05_lo=8;
    float k05_hi = k05*1.1f;
    B05  = FindBestPeak(mag, k05_lo, k05_hi, Noise_Floor, minCrankMag, (fftSize/2));
    B05max = Max3(mag, B05.k);

//    float k2 = B1.k * 2.0f;                                                                         // capturing 2nd harmonic of crank freq from array
//    float k2_lo = k2*0.9f;
//    float k2_hi = k2*1.1f;
//    if (k2_hi > 75) k2_hi = 75;
//    B2  = FindBestPeak(mag, k2_lo, k2_hi, Noise_Floor, minCrankMag, (fftSize/2));
//    B2max = Max3(mag, B2.k);

    /*to check if B1.k is actually the second harmonic*/
    float k3_base = 0.0f, ratio_ref = 0.0f;
    /*11-05--> few peaks are skipped from detection, observed ratio - 0.52/0.59/0.54/0.59, need to try with 0.5. already tried with 0.4, wrong readings started
     * we can try with 0.5, another method is to limit the search band till 45 bins only. so this detection is not required at all*/
    if (B05.valid && (B05max >= B1max * 0.55f)) {
        k3_base = B05.k;
        ratio_ref = B05max;
    } else {
        k3_base = B1.k;
        ratio_ref = B1max;
    }

    float k3 = k3_base * 3.0f;                                                                         // capturing 2nd harmonic of crank freq from array
    float k3_lo = k3*0.9f;
    float k3_hi = k3*1.1f;
    if (k3_hi > 120) k3_hi = 120;
    B3  = FindBestPeak(mag, k3_lo, k3_hi, Noise_Floor, minCrankMag, (fftSize/2));
    B3max = Max3(mag, B3.k);

    /*
     * if 1.5x is locked - B1.valid, B066.valid, check B066max >= B1max*0.20 - return B1.k/1.5
     * if 2x is locked   - B1.valid, B05.valid, check B05max >= B1max*0.15   - return B1.k/2
     * if 1x is locked   - B1.valid, B15.valid, check B15max >= B1max*0.25   - return B1.k
     */
     /*
      * at idle B066max is only 2% of B1max, need to check if we can change the logic on this result.
      * this for sqrt(p), if using only p, values will change 0.2 --> 0.04
      * Engine type          Typical B066/B1 (1x / firing)     Typical B15/B1 (1.5x / 1x)
      * Petrol (NA)          0.15 – 0.35                       0.30 – 0.60
      * Diesel               0.08 – 0.18 (weaker 1x)           0.50 – 1.20 (very strong 1.5x)
      * CNG                  0.10 – 0.25                       0.25 – 0.50
      * Turbo petrol         0.20 – 0.40                       0.20 – 0.40 (smoother)
      *
      * */

    if (B1.valid)
    {
        if (B3.valid && (B3max >= ratio_ref * 1.01f)) {
            k3_refined = B3.k;
            return B3.k;
        }
//        if (!B3.valid && B05.valid && (B05max/B1max > 0.22)) {
//            k2_refined = B05.k;
//            return B05.k;
//        }]
        // Priority 1: Was B1 actually the firing frequency (1.5x), there should be a peak at 1/1.5th bin
        if (B066.valid && (B066max >= B1max * 0.10f))   //changed to 10% on 14th Dec 26 based on logs from Bolero. changed from 0.2 to 0.35 on 19-09 based on new reading of Eco-sports
        {
            k15_refined = B066.k;                                                                   //(equal to B1.k/1.5)
            return B066.k; // B066 is the real 1x crank
        }
        // Priority 2: Was B1 actually the 2nd harmonic (2x), there should be a peak at 1/2nd bin
//        else if (B05.valid && (B05max >= B1max * 0.15f)) {
//            k2_refined = B05.k;                                                                   // equal to B1.k/2
//            return B05.k;  // B05 is the real 1x crank
//        }
//        // Priority 3: Confirm B1 is 1x because its 1.5x buddy is there
//        else if (B15.valid && (B15max >= B1max * 0.04f)) {//0.25                                           // 0.1 is also a good number
//            k1_refined = B1.k;
//            return B1.k;   // Confirmed 1x
//        }
        k_refined = B1.k;
        return B1.k;
    }

    return 0.0f;  // no valid detection
}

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

static BinCand FindBestPeak(const float *mag, float k_lo_f, float k_hi_f, float noise, float minMag, Uint16 fftHalf)
{
    // combined magnitude of all three axis is passed as mag varibale

    BinCand c = {0.0f, 0.0f, 0.0f, 0};

    Uint16 k_lo = (Uint16)floorf(k_lo_f);
    Uint16 k_hi = (Uint16)ceilf(k_hi_f);

    if (k_lo < 2) k_lo = 2;
    if (k_hi > fftHalf - 2) k_hi = fftHalf - 2;
    if (k_lo >= k_hi) return c;

    Uint16 k=0;
    for (k = k_lo; k <= k_hi; k++)
    {
        if (mag[k] > minMag && mag[k] >= mag[k-1] && mag[k] >= mag[k+1])
        {
            float snr = mag[k] / noise;
//            float num = mag[k-1]*(k-1) + mag[k]*k + mag[k+1]*(k+1);
//            float den = mag[k-1] + mag[k] + mag[k+1];
//            float k_ref = (den > 1e-12f) ? (num / den) : (float)k;

            // parabolic interpolation
            float left   = mag[k - 1U];
            float center = mag[k];
            float right  = mag[k + 1U];
            float denominator = left - (2.0f * center) + right;
            float delta = 0.0f;
            if (fabsf(denominator) > 1.0e-12f) delta = 0.5f * (left - right) / denominator;
            if (delta > 0.5f) delta = 0.5f;
            else if (delta < -0.5f) delta = -0.5f;
            float k_ref = (float)k + delta;
            // Select strongest qualified local maximum within the search band.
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

void RFFT_TwiddleInitOnce(void)
{
    if (rfftTwiddleInitDone) return;

    hnd_rfft->FFTSize   = RFFT_SIZE;
    hnd_rfft->FFTStages = RFFT_STAGES;
    hnd_rfft->CosSinBuf = &RFFTF32Coef[0];

    RFFT_f32_sincostable(hnd_rfft);

    rfftTwiddleInitDone = 1;
}


static inline float median3(float a, float b, float c)
{
    // After these swaps, b ends up being the middle value
    if (a > b) { float t=a; a=b; b=t; }
    if (b > c) { float t=b; b=c; c=t; }
    if (a > b) { float t=a; a=b; b=t; }
    return b;   // median (middle value)
}

Uint16 JumpFilter_Update(JumpFilter_t *filt, float sample)
{
    float diff;

    /* First sample */
    if(filt->firstSample)
    {
        filt->filtered    = sample;
        filt->candidate   = sample;
        filt->count       = 0U;
        filt->firstSample = 0U;

        return filt->filtered;
    }

    /* Compare sample with current filtered value */
    diff = fabsf(sample - filt->filtered);

    if(diff <= JUMP_LIMIT)
    {
        /* Normal update */
        filt->filtered = sample;

        /* Reset candidate tracking */
        filt->count = 0U;
        filt->candidate = sample;
    }
    else
    {
        /* Large jump detected */

        /* Start candidate if first occurrence */
        if(filt->count == 0U)
        {
            filt->candidate = sample;
            filt->count = 1U;
        }
        else
        {
            /* Check if sample remains near candidate */
            if(fabsf(sample - filt->candidate) <= BAND)
            {
                filt->count++;

                if(filt->count >= PERSIST_COUNT)
                {
                    /* Accept new value after persistence */
//                    filt->filtered = filt->candidate;
                    filt->filtered = sample;

                    /* Reset tracking */
                    filt->candidate = sample;
                    filt->count = 0U;
                }
            }
            else
            {
                /* New candidate */
                filt->candidate = sample;
                filt->count = 1U;
            }
        }
    }

    return (Uint16)filt->filtered;
}


