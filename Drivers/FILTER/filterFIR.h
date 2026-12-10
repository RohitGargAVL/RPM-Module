/*
 * filterFIR.h
 *
 *  Created on: 27-Mar-2024
 *      Author: akshay.mehrotra
 */

#ifndef DRIVERS_FILTER_FILTERFIR_H_
#define DRIVERS_FILTER_FILTERFIR_H_

#include "F2806x_Cla_typedefs.H"

#define NUM_TAPS 30//4
#define SAMPLING_TIME 1000
#define FREQ_MIN 40
#define FREQ_MAX 400

typedef struct {
    float out;
    float *coeff;
    float *buf;
    Uint8 order;
    Uint8 putIndex;
} FIRFilter ;

typedef struct {
    float x_prev;
    float y_prev;
    float alpha;
} HPF_Filter;


void HPF_Init(HPF_Filter *filt, float alpha);
void FIRFilterInit(FIRFilter *filt, float *coeff, float *buf, const Uint8 order);
float FIRFilterUpdate(FIRFilter *filt, float in);
void DesignBandpassFilterCoeff(float *coeff, float fs, float f1, float f2, Uint16 num_taps);



#endif /* DRIVERS_FILTER_FILTERFIR_H_ */
