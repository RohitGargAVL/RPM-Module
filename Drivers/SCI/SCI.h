/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    SCI.h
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

#ifndef DRIVERS_SCI_INC_SCI_H_
#define DRIVERS_SCI_INC_SCI_H_

#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "stdbool.h"
#include <stdint.h>
#include "RPMcalculation.h"

#define SCI_USE_SCIB               1     // 1 = use SCIB (GPIO14/15), 0 = SCIA
#define SCI_BAUD                   115200U
#define LOG_BIN_FIRST              0U
#define LOG_BIN_LAST               99U
#define LOG_EVERY_TICKS            2000U    // from 1ms tick
#define LOG_SCALE                  100.0f // float -> int scaling for text output

extern float CombinedMag[512];
extern float MagX[512];
extern float MagY[512];
extern float MagZ[512];
extern float B1max, B15max, B2max, B05max, B066max, B3max;
extern BinCand B1, B15, B05, B066, B2, B3;
//extern volatile uint32_t g_fftTickCounter;

// Logger task (call from main loop)
//void SciLogger_Task_MainLoop(void);
void SciHelloTask_1s(void);
static inline uint16_t SciRxAvailable(void);
static inline char SciRxReadChar(void);
void SciCmdTask_StartStop(void);

//void SciaInit(void);
void SciaXmit(int a);
void SciaMsg(char *msg);
void SciaVal(Uint16 val);
void SciaDisplayValue(float value);
void SciaTtlPulse(Uint16 RPM);

// ===== API =====
void InitSciGpio(void);
void SciInit_115200(uint32_t sysclk_hz);   // pass sys clock frequency in Hz (recommended)
void SciaFifoInit(void);

#endif /* DRIVERS_SCI_INC_SCI_H_ */
