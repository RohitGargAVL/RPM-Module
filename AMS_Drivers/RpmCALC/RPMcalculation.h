/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:   RPMcalculation.h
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

#ifndef AMS_DRIVERS_RPM_CALC_INC_RPMCALCULATION_H_
#define AMS_DRIVERS_RPM_CALC_INC_RPMCALCULATION_H_

#include "adxl359.h"
#include "fpu_rfft.h"
#include "math.h"
#include "DSP28x_Project.h"
#include "F2806x_Cla_typedefs.H"
#include "fpu_fft_hamming.h"
#include "fpu_fft_hann.h"
#include "filterFIR.h"
//*****************************************************************************
// globals
//*****************************************************************************

#define RPM_COUNTS                  5
#define RFFT_STAGES                 10
#define RFFT_STAGES_BIKE            9
#define RFFT_SIZE                   (1 << RFFT_STAGES)
#define RFFT_SIZE_BIKE              (1 << RFFT_STAGES_BIKE)
#define EPSILON                     0.01
#define MAX_COUNT                   100

extern Uint8  Mode;
extern Uint16 peakIndex;
extern Uint16 RPM_4wheel_X;
extern float smoothedRPM;
extern Uint16 RPM[RPM_COUNTS];
extern Uint16 finalOutput;
extern float Noise_Floor;
extern float k_crank;
extern float  RFFTmagBuff[RFFT_SIZE/2+1];


#ifdef __cplusplus
#pragma DATA_SECTION("RFFTdata1")
#else
#pragma DATA_SECTION(RFFTin1Buff,"RFFTdata1")
#endif //__cplusplus
//! \brief FFT Calculation Buffer
//! \note The input buffer needs to be aligned to a 4N word boundary
//! \note If the number of FFT stages is odd, the result of the FFT will
//! be written to this buffer
//!


#ifdef __cplusplus
#pragma DATA_SECTION("RFFTdata2")
#else
#pragma DATA_SECTION(RFFTmagBuff,"RFFTdata2")
#endif //__cplusplus
//! \brief Magnitude Calculation Buffer
//!


#ifdef __cplusplus
#pragma DATA_SECTION("RFFTdata3")
#else
#pragma DATA_SECTION(RFFToutBuff,"RFFTdata3")
#endif //__cplusplus
//! \brief FFT Calculation Buffer
//! \note If the number of FFT stages is even, the result of the FFT will
//! be written to this buffer
//!


#ifdef __cplusplus
#pragma DATA_SECTION("RFFTdata4")
#else
#pragma DATA_SECTION(RFFTF32Coef,"RFFTdata4")
#endif //__cplusplus



//! \brief Object of the structure RFFT_F32_STRUCT
//!
extern RFFT_F32_STRUCT rfft;

//! \brief Handle to the RFFT_F32_STRUCT object
//!
extern RFFT_F32_STRUCT_Handle hnd_rfft;
extern const float fftWindow[RFFT_SIZE >> 1];

//*****************************************************************************
// function definitions
//*****************************************************************************
//!
//! \brief main routine for the Real FFT example
//! \return returns a 1
//!
//! This program shows how to compute a real FFT and associated spectrum
//! magnitude and phase.  The input buffer must be aligned to a 2N word
//! boundary if using RFFT_f32.
//! Data section alignment (#pragma ...) is not necessary for RFFT_f32u
//! but necessary when running RFFT_f32.  However, using the unaligned version
//! will reduce cycle performance of the algorithm.
//!
//! The minimum number of stages is 3. When the number of stages is more
//! than 9, the quantization error would be significant and not recommended.
//! The results of the computation can be compared against MATLAB code under
//! 2837x_RFFT/matlab/RFFTforC28x.
//!
//! RFFT_F32_STRUCT is a structure defined as:
//!
//!    typedef struct {
//!      float  *InBuf;
//!      float  *OutBuf;
//!      float  *CosSinBuf;
//!      float  *MagBuf;
//!      float  *PhaseBuf;
//!      uint16_t FFTSize;
//!      uint16_t FFTStages;
//!    } RFFT_F32_STRUCT;
//!
//!  ASSUMPTIONS:
//!
//! -# FFTSize must be a power of 2 (32, 64, 128, etc)
//! -# FFTSize must be greater or equal to 32
//! -# FFTStages must be log2(FFTSize)
//! -# InBuf, OutBuf, CosSinBuf are FFTSize in length
//! -# Magnitude buffer is FFTSize/2+1 in length
//! -# Phase buffer is FFTSize/2 in length
//!
//!  Watch Variables:
//!
//! -# InBuf        Input buffer
//! -# OutBuf       Output buffer
//! -# CosSinBuf    Twiddle factor buffer
//! -# MagBuf       Magnitude buffer
//! -# PhaseBuf     Phase buffer
//!
//!--------------------------------------------------------------------------
//!  Input buffer structure:
//!     InBuf[0] = input[0]
//!     InBuf[1] = input[1]
//!     InBuf[2] = input[2]
//!     ………
//!     InBuf[N/2] = input[N/2]
//!     InBuf[N/2+1] = input[N/2+1]
//!     ………
//!     InBuf[N-3] = input[N-3]
//!     InBuf[N-2] = input[N-2]
//!     InBuf[N-1] = input[N-1]
//!
//

//
// Define the size of the buffers

// Globals
extern float test_inputX[1024] ;
extern float test_inputY[1024] ;
extern float test_inputZ[1024] ;

extern Uint16 RPM_2wheel;
extern Uint16 RPM_4wheel;
extern int16  delta;
//bool isCalibrated = false;
//bool   TTL_PULSE_FLAG =  false;

typedef struct {
    float prev_k;
    float prev_rpm;
    float prev_timestamp;
    Uint8 valid_peak_count;
    float historical_peaks[5];  // Store last 5 valid peaks
} PeakHistory;

typedef struct {
    float k;      // refined bin
    float snr;    // peak/noise
    float mag;    // raw mag at integer peak
    Uint16 valid;
} BinCand;

typedef struct
{
    float filtered;
    float candidate;
    uint16_t count;
    uint16_t firstSample;
} JumpFilter_t;

//*****************************************************************************
// Function Prototypes
//*****************************************************************************
static BinCand FindBestPeak(const float *mag, float k_lo_f, float k_hi_f, float noise, float minMag, Uint16 fftHalf);

float EstimateNoiseFloor(const float *mag);
static float Max3(const float *mag, float kf);
static float FoldBack(const float *mag, Uint16 fftHalf, float kCand);
static float HarmonicFamilyScore3Cyl(const float *magW, int half, float kCrank);

Uint16 FpuFFTTick(int cylinder);
Uint16 FpuFFTTick_3Cyl(Uint8 cylinder);
static inline float median3(float a, float b, float c);

static Uint16 PeakIndex3CylCorrect(const float *mag, Uint16 k_pick,Uint16 fftHalf, Uint16 prevRPM,float avgSampleT, Uint16 fftSize);
Uint16 GetFirePeakFromCrank(const float *mag, Uint16 k_crank, Uint16 fftSize);
float GetCrankPeak(const float *mag, Uint16 fftSize, float PrevRPM);

void AccumulateFFTMag(const float *mag);
float ValidateAndTrackPeak(float current_k, float current_rpm, float prev_rpm);
void ProcessAxis(float *axisInput, Uint32 oldest, float *MagOut, FIRFilter *lpf);


//static void WhitenMag_MA(const float *mag, float *magW, int half);
//static inline float MagAtMax3(const float *m, float kf, int half);
//static float FoldBack3Cyl(const float *magW, int half, float kCand);

//static CrankCand CrankDetect3Cyl_Comb(const float *mag, Uint16 fftSize, float prevRPM, float prevK);
//static CrankCand CrankDetect3Cyl_SNR (const float *mag, Uint16 fftSize, float prevRPM, float prevK);
//static CrankCand CrankDetect3Cyl_Hybrid(const float *mag, Uint16 fftSize, float prevRPM, float prevK);


Uint16 FpuFftTickBike(int cylinder);
void Rpm4WheelCalcTask();
void Rpm2WheelCalcTask();
Uint16 absoluteDifference(Uint16 current, Uint16 previous);
Uint16 findMinChangeAxis(Uint16 *RPM_X, Uint16 *RPM_Y, Uint16 *RPM_Z, Uint16 currentIdx);
#endif /* AMS_DRIVERS_RPM_CALC_INC_RPMCALCULATION_H_ */

