/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    RingBuff.h
|
|  Description:
|   Insert Description here
|
|-----------------------------------------------------------------------------
|               C O P Y R I G H T
|-----------------------------------------------------------------------------
| Copyright (c) AMS     All rights reserved.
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

#ifndef __RING_BUFF_H_
#define __RING_BUFF_H_

#include "DSP28x_Project.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

// Define the structure for the ring buffer
typedef struct {
    float *buffer;   // Pointer to the buffer storing float values
    Uint32 bufferSize;  // Size of the buffer
    Uint32 inData;      // Index indicating the position to insert data
    Uint32 outData;     // Index indicating the position to retrieve data
} SensorRingBuffer;

// Function prototypes
void SensorRingBufferInit(SensorRingBuffer *ringBuffer, float *const buffer, Uint32 const size) ;
void SensorRingBufferReset(SensorRingBuffer *ringBuffer);
void SensorRingBufferPut(SensorRingBuffer *ringBuffer, float data);
float SensorRingBufferGet(SensorRingBuffer *ringBuffer);

#endif /*  __RING_BUFF_H_ */
