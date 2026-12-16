/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    adxl359.c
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

// **************************************************************************
// the includes
#include "adxl359.h"
#include "RPM_ADXL.h"
#include "SPI.h"

#define SPIA_BASE 0x0000000
// **************************************************************************
// drivers



// **************************************************************************
// modules

// **************************************************************************
// platforms

// **************************************************************************
// the defines
#define DEVICE_LSPCLK_FREQ 22500000
// **************************************************************************
// the globals

// **************************************************************************
// the function prototypes
extern void delay();
void delay_s();

static void SpiFlushRx(void)
{
    while (SpiaRegs.SPIFFRX.bit.RXFFST != 0U)
    {
        (void)SpiaRegs.SPIRXBUF;
    }
}

Uint16 ADXL359_readRegister(Uint16 rd_address)
{
    Uint16 rx;

    SpiFlushRx();
    SpiCsLow();
    rx = SpiXfer16(ADXL_CMD_RD(rd_address));     /* [cmd|dummy] -> [--|data] */
    SpiCsHigh();

    return rx & 0x00FFU;
}

bool ADXL359_writeRegister(Uint16 wr_address, Uint16 wr_data)
{
    wr_data &= 0x00FFU;

    SpiFlushRx();
    SpiCsLow();
    (void)SpiXfer16(ADXL_CMD_WR(wr_address) | wr_data);
    SpiCsHigh();

    return (ADXL359_readRegister(wr_address) == wr_data);
}

void ADXL359_readXYZ(int32 *x, int32 *y, int32 *z, Uint16 *x3, Uint16 *y3, Uint16 *z3)
{
    Uint16 w0, w1, w2, w3, w4;

    SpiFlushRx();
    SpiCsLow();
    w0 = SpiXfer16(ADXL_CMD_RD(XDATA3));         /* -> [ --    | XDATA3 ] */
    w1 = SpiXfer16(0x0000U);                     /* -> [XDATA2 | XDATA1 ] */
    w2 = SpiXfer16(0x0000U);                     /* -> [YDATA3 | YDATA2 ] */
    w3 = SpiXfer16(0x0000U);                     /* -> [YDATA1 | ZDATA3 ] */
    w4 = SpiXfer16(0x0000U);                     /* -> [ZDATA2 | ZDATA1 ] */
    SpiCsHigh();

    /* MSB bytes kept for AxisSelection() */
    *x3 = w0 & 0xFFU;
    *y3 = w2 >> 8;
    *z3 = w3 & 0xFFU;

    *x = Adxl20bit(w0 & 0xFFU, w1 >> 8,    w1 & 0xFFU);
    *y = Adxl20bit(w2 >> 8,    w2 & 0xFFU, w3 >> 8);
    *z = Adxl20bit(w3 & 0xFFU, w4 >> 8,    w4 & 0xFFU);
}

static Uint16 SpiXfer16(Uint16 tx)
{
    SpiaRegs.SPITXBUF = tx;
    while (SpiaRegs.SPIFFRX.bit.RXFFST == 0U) { }
    return SpiaRegs.SPIRXBUF;
}

static int32 Adxl20bit(Uint16 b3, Uint16 b2, Uint16 b1)
{
    int32 v = ((int32)(b3 & 0xFFU) << 12) |
              ((int32)(b2 & 0xFFU) << 4)  |
              ((int32)(b1 & 0xFFU) >> 4);

    if (v & 0x00080000L)
    {
        v -= 0x00100000L;                        /* sign-extend */
    }
    return v;
}

bool ADXL359_setupFilter_4wheel(){  //ADXL359_Handle handle

    //ADXL359_Obj *obj = (ADXL359_Obj *)handle;
    Uint16 filter_val = (ADXL359_NO_HPF <<4 |ADXL359_ODR_1000 ) ; //|ADXL359_ODR_1000 car ADXL359_ODR_4000 bike

    if(!ADXL359_writeRegister(FILTER, filter_val))
    {
       return false;
    }

    return true;
}

bool ADXL359_setupFilter_2wheel(){  //ADXL359_Handle handle

    //ADXL359_Obj *obj = (ADXL359_Obj *)handle;
    Uint16 filter_val = (ADXL359_NO_HPF <<4 |ADXL359_ODR_4000 ) ; //|ADXL359_ODR_1000 car ADXL359_ODR_4000 bike

    if(!ADXL359_writeRegister(FILTER, filter_val))
    {
       return false;
    }

    return true;
}


bool ADXL359_setupRange(){  //ADXL359_Handle handle

    Uint16 range_val = ADXL359_RANGE_20G ;//ADXL359_RANGE_10G

    if(!ADXL359_writeRegister(RANGE, range_val))
    {
        return false;
    }
    return true;
}

//bool ADXL359_Startup(){ // ADXL359_Handle handle
//
//    //ADXL359_Obj *obj = (ADXL359_Obj *)handle;
//    //uint16_t c_status = ADXL359_readRegister(obj, ADXL35_POWER_CTL, READ_1_BYTE) & 0xFF;
//    //c_status &= ~(0x01);
//
//    if(!ADXL359_writeRegister(POWER_CTL, 0x04))
//    {
//        return false;
//    }
//    return true;
//}

bool ADXL359_Startup(bool drdyOn)
{
    // POWER_CTL: bit0 STANDBY, bit1 TEMP_OFF, bit2 DRDY_OFF  (confirm in datasheet)
    Uint16 pc = drdyOn ? 0x00 : 0x04;
    return ADXL359_writeRegister(POWER_CTL, pc);
}

void ADXL359_Standby()
{  //ADXL359_Handle handle

    Uint8 c_status = ADXL359_readRegister(POWER_CTL);
    c_status &= 0xFF;
    c_status |= 0x01;

    ADXL359_writeRegister( POWER_CTL, c_status);
}

int32 ADXL359_AccDataConv(int32 raw_data){

    int32 data_converted;

    raw_data = raw_data & 0x000FFFFF;                // raw data is 20-bit
    if((raw_data & 0x00080000) == 0x00080000){       // negative data
       data_converted = (raw_data | 0xFFF00000);
    }
    else{
        data_converted = raw_data;
    }

    return data_converted;

}



// end of file





