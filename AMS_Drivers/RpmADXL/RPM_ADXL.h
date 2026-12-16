/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    RPM_ADXL.h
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
//includes

#ifndef RPM_ADXL_H
#define RPM_ADXL_H

#include "adxl359.h"
#include "SPI.h"
#include "RingBuff.h"

#define X_RANGE_MIN 45
#define Y_RANGE_MIN 45
#define Z_RANGE_MIN 45
#define X_RANGE_MAX 45
#define Y_RANGE_MAX 45
#define Z_RANGE_MAX 45

extern volatile Uint16 g_drdyDropped;




typedef enum SensorOrientation
{
X_Plane,
Y_Plane,
Z_Plane,
XY_Plane,
YZ_Plane,
ZX_Plane
}SensorAxis_e;


void AdxlInit();
void AdxlBufferInit(SensorRingBuffer *ringBuffer,  float *const buffer, const Uint32 size);
Uint8  AdxlBufferTick();
void AdxlBufferReset(SensorRingBuffer *ringBuffer);
SensorAxis_e AxisSelection(Uint16 xdata3, Uint16 ydata3, Uint16 zdata3);
//static void AdxlTakeSample(void);
__interrupt void xint1_drdy_isr(void);
void AdxlDrdyInit(void);
void AdxlDrdyHold(void);
void AdxlDrdyRelease(bool run);
Uint32 AdxlGetSampleCount(void);
//static void AdxlTemp();
#endif
