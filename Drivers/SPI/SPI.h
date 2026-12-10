/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    SPI.h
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
#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "stdbool.h"

void SPI_test_ADXL(Uint16 address);
Uint16 read_register(Uint16 address);
bool write_register(Uint16 address, Uint16 data);

void SpiXmit(Uint16 a);
void SpiFifoInit(void);
void SpiInit(void);
void SpiCsHigh();
void SpiCsLow();




void error(void);


