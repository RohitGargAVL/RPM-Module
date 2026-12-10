/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    RingBuff.c
|
|  Description:
|   Insert Description here
|
|-----------------------------------------------------------------------------
|               C O P Y R I G H T
|-----------------------------------------------------------------------------
| Copyright (c)  AMS      All rights reserved.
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
#include "RingBuff.h"


// Function definitions

// Initialize the ring buffer
void SensorRingBufferInit(SensorRingBuffer *ringBuffer, float *const buffer,  const Uint32  size) {
    ringBuffer->buffer = buffer;
    ringBuffer->bufferSize = size;
    ringBuffer->inData = 0;
    ringBuffer->outData = 0;
}

// Reset the ring buffer
void SensorRingBufferReset(SensorRingBuffer *ringBuffer) {
    ringBuffer->inData = 0;
    ringBuffer->outData = 0;
    memset(ringBuffer->buffer, 0, ringBuffer->bufferSize);
}

// Insert data into the ring buffer
void SensorRingBufferPut(SensorRingBuffer *ringBuffer, float data) {
    ringBuffer->buffer[ringBuffer->inData++] = data;
    if (ringBuffer->inData >= ringBuffer->bufferSize) {
        ringBuffer->inData = 0;  // Wrap around if buffer is full
    }
}

// Retrieve data from the ring buffer
float SensorRingBufferGet(SensorRingBuffer *ringBuffer) {
    float data = ringBuffer->buffer[ringBuffer->outData++];
    if (ringBuffer->outData >= ringBuffer->bufferSize) {
        ringBuffer->outData = 0;  // Wrap around if buffer is empty
    }
    return data;
}





