/*
 * ECAP.h
 *
 *  Created on: 01-Feb-2024
 *      Author: akshay.mehrotra
 */

#ifndef DRIVERS_ECAP_ECAP_H_
#define DRIVERS_ECAP_ECAP_H_

#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#define MAX_COUNT       100


void ECaptureInit();
void InitECap2Gpio(void);


//__interrupt void ecap1_isr(void);
__interrupt void ecap2_isr(void);
void RpmTtlPulse(Uint16 rpm);
void ECaptureAPWMInit();


#endif /* DRIVERS_ECAP_ECAP_H_ */
