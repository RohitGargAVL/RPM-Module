/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    RPM_ADXL.c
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
#include "RPM_ADXL.h"
#include "RPM_Display.h"
#include "math.h"
#include "button.h"
#include "RPM_ADXL.h"
#include "adxl359.h"
#include "SPI.h"

#define PI 3.14159265
#define RAD_TO_DEG 57.29578
// Define separate ring buffers for each axis
SensorRingBuffer ADXL_ringBuffer_X;
SensorRingBuffer ADXL_ringBuffer_Y;
SensorRingBuffer ADXL_ringBuffer_Z;

/*Global Variables for storing axis data in buffers*/
float Xaxis = 0.0;
float Yaxis = 0.0;
float Zaxis = 0.0;
float temperature=0;
Uint16 x_data_3= 0;
Uint16 y_data_3= 0;
Uint16 z_data_3= 0;

//double theta_x_deg = 0;
//double theta_y_deg = 0;
//double theta_z_deg = 0;
/*Global variable used for counting sensor values stored in buffer*/
extern Uint16 Sensor_count ;
extern button_t *pButton;

static float RawToGConvert(int32 raw );
static void CalculateOrientation(float *XaxisData, float *YaxisData, float *ZaxisData);

static void AdxlTemp()
{
    int16 temp2 = ADXL359_readRegister(0x06);
    int16 temp1 = ADXL359_readRegister(0x07);
    int16 raw_temperature = ((temp2 & 0x0F) << 8) | temp1;
       // Convert the raw temperature to Celsius
    temperature = 25.0 + ((1885.0 - raw_temperature) / 9.05);

}

static void AdxlRead(float *XaxisData, float *YaxisData, float *ZaxisData)
{
    int32 x, y, z;

    ADXL359_readXYZ(&x, &y, &z, &x_data_3, &y_data_3, &z_data_3);

    /* RANGE is set to +/-20 g -> 25600 LSB/g */
    *XaxisData = (float)x / ADXL359_RANGE_20G_SCALE;
    *YaxisData = (float)y / ADXL359_RANGE_20G_SCALE;
    *ZaxisData = (float)z / ADXL359_RANGE_20G_SCALE;
}

//static void AdxlRead(float *XaxisData, float *YaxisData, float *ZaxisData)
//{
//
//    int32 x_data = 0;
//    int32 y_data = 0;
//    int32 z_data = 0;
//
//    /*X-axis data stored in 3  registers and is 20 bit data, being read*/
//    Uint8 x_data_1 = ADXL359_readRegister(XDATA1);
//    Uint8 x_data_2 = ADXL359_readRegister(XDATA2);
//    x_data_3 = ADXL359_readRegister(XDATA3);
//
//    /*Y_axis data stored in 3  registers and is 20 bit data, being read*/
//    Uint8 y_data_1 = ADXL359_readRegister(YDATA1);
//    Uint8 y_data_2 = ADXL359_readRegister(YDATA2);
//    y_data_3 = ADXL359_readRegister(YDATA3);
//
//    /*Z_axis data stored in 3  registers and is 20 bit data, being read*/
//    Uint8 z_data_1 = ADXL359_readRegister(ZDATA1);
//    Uint8 z_data_2 = ADXL359_readRegister(ZDATA2);
//    z_data_3 = ADXL359_readRegister(ZDATA3);
//
//    /*Merging data in all data registers of each axis */
//    x_data = ((int32)x_data_1 >> 4) | ((int32)x_data_2 << 4) | ((int32)(x_data_3 <<12));
//    y_data = ((int32)y_data_1 >> 4) | ((int32)y_data_2 << 4) | ((int32)(y_data_3 <<12));
//    z_data = ((int32)z_data_1 >> 4) | ((int32)z_data_2 << 4) | ((int32)(z_data_3 <<12));
//    // Combine the two register values into a 12-bit integer
//
//    //applying 2's complement
//    //applying 2's complement
//    if (x_data_3 >127)//(int32)x_data & 0x80000 == 0x80000
//    {
//        x_data = 1048575 - x_data;
//        x_data = x_data * (-1);
//    }
//    if (y_data_3 >127)//(int32)x_data & 0x80000 == 0x80000
//    {
//        y_data = 1048575 - y_data;
//        y_data = y_data * (-1);
//    }
//    if (z_data_3 >127)//(int32)x_data & 0x80000 == 0x80000
//    {
//        z_data = 1048575 - z_data;
//        z_data = z_data * (-1);
//    }
//
//    *XaxisData = RawToGConvert(x_data);
//    *YaxisData = RawToGConvert(y_data);
//    *ZaxisData = RawToGConvert(z_data);
//}

void AdxlInit()
{
    Uint16 rdata=0;
    rdata = ADXL359_readRegister(DEVID_AD);
    if(rdata != DEVID_AD_RESPONSE)
        {
            DisplayError();
        }
    /*Setup Filter for sensor*/
    if(pButton->state == FOUR_WHEELER_MODE || pButton->state == NO_STATE )
    {
        if(!ADXL359_setupFilter_4wheel())
            {
                DisplayError();
            }

    }
    else if(pButton->state == TWO_WHEELER_MODE )
       {
           if(!ADXL359_setupFilter_2wheel())
               {
//                   DisplayError();
               }
       }
    rdata = ADXL359_readRegister(FILTER);
    if(!ADXL359_setupRange())
        {
            DisplayError();
        }
    rdata = ADXL359_readRegister(RANGE);

    if(!ADXL359_Startup())
        {
            DisplayError();
        }
}

static float RawToGConvert(int32 raw )
{
 return (float)(raw/ADXL359_RANGE_40G_SCALE);
}

void AdxlBufferInit(SensorRingBuffer *ringBuffer,  float *const buffer, const Uint32 size)
{
    SensorRingBufferInit(ringBuffer, buffer, size);
    SensorRingBufferReset(ringBuffer);
}

void AdxlBufferReset(SensorRingBuffer *ringBuffer)
{
    SensorRingBufferReset(ringBuffer);
}

Uint8 AdxlBufferTick()
{
    AdxlTemp();

    AdxlRead(&Xaxis, &Yaxis, &Zaxis);
    //    CalculateOrientation(&Xaxis,&Yaxis,&Zaxis);

    // Put data into respective ring buffers
    SensorRingBufferPut(&ADXL_ringBuffer_X, Xaxis);
    SensorRingBufferPut(&ADXL_ringBuffer_Y, Yaxis);
    SensorRingBufferPut(&ADXL_ringBuffer_Z, Zaxis);

    Sensor_count++;
    return 0;

}

double toDegrees(double radians) {
    return radians * (180.0 / PI);
}

void CalculateOrientation(float *XaxisData, float *YaxisData, float *ZaxisData) {
    double x = *XaxisData;
    double y = *YaxisData;
    double z = *ZaxisData;

        // Tilt angles along each axis in radians
        double theta_x = atan2(y, sqrt(x * x + z * z));
        double theta_y = atan2(-x, sqrt(y * y + z * z));
        double theta_z = atan2(sqrt(x * x + y * y), z);

        // Convert radians to degrees
//         theta_x_deg = toDegrees(theta_x);
//         theta_y_deg = toDegrees(theta_y);
//         theta_z_deg = toDegrees(theta_z) - 90;
}


SensorAxis_e AxisSelection(Uint16 xdata3, Uint16 ydata3, Uint16 zdata3)
{
    if((x_data_3 > 248 &&  y_data_3 >128 && z_data_3 < 128) || (x_data_3 > 248 &&  y_data_3 <128 && z_data_3 > 128))
    {
        return X_Plane;
    }
    else if(y_data_3 == 2)
    {
        return Y_Plane;
    }
    else if(z_data_3 == 2 || z_data_3 == 252)
    {
        return Z_Plane;
    }
    return X_Plane;
}

