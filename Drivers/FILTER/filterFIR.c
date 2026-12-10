/*
 * filterFIR.c
 *
 *  Created on: 27-Mar-2024
 *      Author: akshay.mehrotra
 */


#include "filterFIR.h"
#include <string.h>
#include "math.h"

//FIRFilter lowPassFilter;
//FIRFilter lpfX, lpfY, lpfZ;

float firBuffer[1024];


float fir_coefficient[NUM_TAPS+1] = { -0.000517,-0.000480,0.001251,0.002647,-0.001076,-0.009376,-0.011163,0.003418,
                                      0.022542,0.015322,-0.029598,-0.069115,-0.030329,0.111086,0.281439,0.358277,
                                      0.281439,0.111086,-0.030329,-0.069115,-0.029598,0.015322,0.022542,0.003418,
                                      -0.011163,-0.009376,-0.001076,0.002647,0.001251,-0.000480,-0.000517};
////57th order
//float fir_coefficient[NUM_TAPS+1]= {
//5.739625532e-18, 0.001330746803,-0.0001386075455,0.0001572322508, 0.003725698451,
// 0.002540813526, 0.000161065298, 0.006852284539, 0.008203606121,-0.001236140612,
// 0.004962707404,  0.01361177489,-0.005787787493, -0.01076151431,  0.01056342013,
// -0.01276340801, -0.04480700195,-0.009921649471,  -0.0149478158, -0.09051451832,
// -0.05522948876,  0.00801029522,   -0.130643636,  -0.1677698791,   0.2227692306,
//   0.5200231671,   0.2227692306,  -0.1677698791,   -0.130643636,  0.00801029522,
// -0.05522948876, -0.09051451832,  -0.0149478158,-0.009921649471, -0.04480700195,
// -0.01276340801,  0.01056342013, -0.01076151431,-0.005787787493,  0.01361177489,
// 0.004962707404,-0.001236140612, 0.008203606121, 0.006852284539, 0.000161065298,
// 0.002540813526, 0.003725698451,0.0001572322508,-0.0001386075455, 0.001330746803,
//5.739625532e-18
//};
void FIRFilterInit(FIRFilter *filt, float *coeff, float *buf, const Uint8 order)
{
    Uint8 n = 0;
    filt->out = 0.0f;

    filt->coeff = coeff;
    filt->buf   = buf;
    filt->order = order;
    filt->putIndex = 0;

    for (n = 0; n < order; n++) {
        filt->buf[n] = 0.0f;
    }
    memset(buf,0,sizeof(buf));
}
float FIRFilterUpdate(FIRFilter *filt, float in)
{
    Uint8 n = 0;
    /* Store newest input value in circular buffer */
    filt->buf[filt->putIndex] = in;

    /* Compute filter output */
    Uint8 getIndex = filt->putIndex;

    filt->out = 0.0f;
    for (n = 0; n < filt->order; n++) {
        filt->out = filt->out + filt->coeff[n] * filt->buf[getIndex];

        if (getIndex == 0) {
            getIndex = filt->order - 1;
        } else {
           getIndex--;
        }
    }

    /* Increment buffer index */
    filt->putIndex++;
    if (filt->putIndex == filt->order) {
        filt->putIndex = 0;
    }

    /* Return output */
    return filt->out;
}
void DesignBandpassFilterCoeff(float *coeff, float fs, float f1, float f2, Uint16 num_taps) {
    Uint16 m = num_taps / 2;
    float fc1 = f1 / fs;  // Normalized cutoff frequency 1
    float fc2 = f2 / fs;  // Normalized cutoff frequency 2
    {
    Uint16 n=0;
    for (n = 0; n < num_taps; n++)
    {
        if (n == m) {
            coeff[n] = 2 * (fc2 - fc1);
        } else {
            float arg1 = M_PI * (n - m) * fc2;
            float arg2 = M_PI * (n - m) * fc1;
            coeff[n] = (sin(arg1) - sin(arg2)) / (M_PI * (n - m));
        }
    }
    }
}
