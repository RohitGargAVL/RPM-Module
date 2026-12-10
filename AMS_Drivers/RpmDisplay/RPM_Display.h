/*
 * LCDi2c.h
 *
 *  Created on: 01-Feb-2024
 *      Author: akshay.mehrotra
 */

#ifndef AMANTYA_DRIVERS_RPMDISPLAY_RPM_DISPLAY_H_
#define AMANTYA_DRIVERS_RPMDISPLAY_RPM_DISPLAY_H_

#include "DSP28x_Project.h"  // Device Headerfile and Examples Include File
#include "pcf8574.h"
#include "i2cLib_FIFO_polling.h"


// Function Prototypes
void RpmDisplayInit();
void RpmDisplayReset();
void RpmDisplay2Wheeler();
void RpmDisplay4Wheeler();
void DisplayButtonStateMachine();
void DisplayError();
void DisplayRegValue(Uint16 Register);


#endif /* AMANTYA_DRIVERS_RPMDISPLAY_RPM_DISPLAY_H_ */
