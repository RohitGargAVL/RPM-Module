/*
 * adxl359.h
 *
 *  Created on: 09-Jan-2024
 *      Author: akshay.mehrotra
 */

#ifndef DEVICES_ADXL359_INC_ADXL359_H_
#define DEVICES_ADXL359_INC_ADXL359_H_


// the includes
#include <math.h>
#include "SPI.h"

void ADXL359_readXYZ(int32 *x, int32 *y, int32 *z, Uint16 *x3, Uint16 *y3, Uint16 *z3);
static int32 Adxl20bit(Uint16 b3, Uint16 b2, Uint16 b1);
static void SpiFlushRx(void);
static Uint16 SpiXfer16(Uint16 tx);

#define ADXL_CMD_RD(reg)  ((Uint16)(((((Uint16)(reg)) << 1) | ADXL359_READ)  << 8))
#define ADXL_CMD_WR(reg)  ((Uint16)(((((Uint16)(reg)) << 1) | ADXL359_WRITE) << 8))


// the defines
// **************************************************************************
//
//  ADXL355 registers addresses
//
// **************************************************************************
#define DEVID_AD                 0x00     //AD
#define DEVID_AD_RESPONSE        0xAD
#define DEVID_MST                0x01     //1D
#define PARTID                   0x02
#define REVID                    0x03
#define STATUS                   0x04
#define FIFO_ENTRIES             0x05
#define TEMP2                    0x06
#define TEMP1                    0x07
#define XDATA3                   0x08
#define XDATA2                   0x09
#define XDATA1                   0x0A
#define YDATA3                   0x0B
#define YDATA2                   0x0C
#define YDATA1                   0x0D
#define ZDATA3                   0x0E
#define ZDATA2                   0x0F
#define ZDATA1                   0x10
#define FIFO_DATA                0x11
#define OFFSET_X_H               0x1E
#define OFFSET_X_L               0x1F
#define OFFSET_Y_H               0x20
#define OFFSET_Y_L               0x21
#define OFFSET_Z_H               0x22
#define OFFSET_Z_L               0x23
#define ACT_EN                   0x24
#define ACT_THRESH_H             0x25
#define ACT_THRESH_L             0x26
#define ACT_COUNT                0x27
#define FILTER                   0x28
#define FIFO_SAMPLES             0x29
#define INT_MAP                  0x2A
#define SYNC                     0x2B
#define RANGE                    0x2C
#define POWER_CTL                0x2D
#define SELF_TEST                0x2E
#define RESET                    0x2F


// **************************************************************************
//
// Accelerometer data width
//
// **************************************************************************
#define ADXL359_DATA_WIDTH               8U

// **************************************************************************
//
// Accelerometer write/read command - to be append to the end of address
//
// **************************************************************************
#define ADXL359_WRITE                    0x0
#define ADXL359_READ                     0x1

// **************************************************************************
//
// Accelerometer scales to corresponding range
//
// **************************************************************************
#define ADXL359_RANGE_10G_SCALE           51200.000f
#define ADXL359_RANGE_20G_SCALE           25600.000f
#define ADXL359_RANGE_40G_SCALE           12800.000f

// **************************************************************************
//
// Definitions that later connect with hal.h
// SPI GPIO assignment (SPI GPIO configuration is already in hal.c)
// External interrupt definition
//
// **************************************************************************

#define SPI_CLK_PIN                     18
#define SPI_SIMO_PIN                    16
#define SPI_SOMI_PIN                    17
#define SPI_CS_PIN                      8


#define GPIO_XINT_MAP                   6
#define DATA_RDY_GPIO                   7

// the typedefs
//------------------------------------------------------------------------------
//! \brief Enumeration for the ODR values
//! LPF freq is set to ODR/4 automatically
typedef enum{

    ADXL359_ODR_4000   = 0U,
    ADXL359_ODR_2000   = 1U,
    ADXL359_ODR_1000   = 2U,
    ADXL359_ODR_500    = 3U,
    ADXL359_ODR_250    = 4U,
    ADXL359_ODR_125    = 5U,
    ADXL359_ODR_62_5   = 6U,
    ADXL359_ODR_31_25  = 7U,
    ADXL359_ODR_15_625 = 8U,
    ADXL359_ODR_7_813  = 9U,
    ADXL359_ODR_3_906  = 10U

} ADXL359_ODR_e;

//! \brief Enumeration for the HPF
//! Collection of selective HPF corner frequency
//! For details refer to ADXL355 datasheet
//!
typedef enum{
    ADXL359_NO_HPF   = 0U,
    ADXL359_TYPE_I   = 1U,             // 24.7e-4 ODR
    ADXL359_TYPE_II  = 2U,             // 6.2084e-4 ODR
    ADXL359_TYPE_III = 3U,
    ADXL359_TYPE_IV  = 4U,
    ADXL359_TYPE_V   = 5U,
    ADXL359_TYPE_VI  = 6U
} ADXL359_HPF_e;


//! \brief Enumeration for the range values
//!
typedef enum{
    ADXL359_RANGE_10G = 0x01U,
    ADXL359_RANGE_20G = 0x02U,
    ADXL359_RANGE_40G = 0x03U
} ADXL359_Range_e;

//! \brief Number of bytes read
//!
typedef enum{
    READ_1_BYTE = 1,
    READ_2_BYTE = 2,
    READ_3_BYTE = 3
} ADXL359_Read_Num_e;

//! \brief Object for the ADXL359 registers and commands
//!
typedef struct {
    float x;
    float y;
    float z;
} ADXL359_axisData;

typedef struct _ADXL359_Obj_
{
    Uint16 ADXL359_Range;
    Uint16 ADXL359_LowPass;
    Uint16 ADXL359_HighPass;
} ADXL359_Obj;


//! \brief Defines the ADXL359 handle
//!
typedef struct _ADXL359_Obj_ *ADXL359_Handle;

// **************************************************************************
// the globals

// **************************************************************************
// the function prototypes
//! \brief     Initializes the ADXL359 object
//! \param[in] pMemory   A pointer to the memory for the ADXL359 object
//! \return    The ADXL359 object handle
extern ADXL359_Handle ADXL359_init(void *pMemory);

//! \brief     Write to the Filter register in ADXL359 to complete the setup
//! \param[in] pMemory   A pointer to the memory for the ADXL359 object

bool ADXL359_setupFilter_4wheel();
bool ADXL359_setupFilter_2wheel();

//! \brief     Write to the Range register in ADXL359 to complete the setup
//! \param[in] pMemory   A pointer to the memory for the ADXL359 object

bool ADXL359_setupRange();
//! \brief     Turns ADXL359 to measurement mode
//!
//bool ADXL359_Startup();
bool ADXL359_Startup(bool drdyOn);

//!  \brief    Turns ADXL359 to standby mode (default mode after reset)
//!
extern void ADXL359_Standby();

//! \brief     setup the SPI for the ADXL359
//! \param[in] handle     The ADXL359 handle
//extern void ADXL359_setupSPI(ADXL359_Handle handle);

//! \brief     Write data to the ADXL359 register
//! \param[in] handle       The DAC128S handle
//! \param[in] wr_address   The register address to write (7-bit + write identifier)
//! \param[in] wr_data      The data to write (8-bit, MSB)
bool ADXL359_writeRegister(Uint16 wr_address, Uint16 wr_data);

//! brief      Acquire data from ADXL359 register
//! \param[in] handle       The ADXL359 handle
//! \param[in] rd_address   The address for the register to be read, if multiple bytes, then this is the start address (7-bit + read identifier)
//! \param[in] num          Number of bytes to read
//!                         1 byte: common registers
//!                         2-byte: temperature, offsets
//!                         3-byte: only available for X, Y, Z vibration data
//! \return    The read data (reserve 32-bit to the data since the biggest size is 3-byte)
extern Uint16 ADXL359_readRegister(Uint16 rd_address);


//! brief      Converts the raw acceleration data into signed integers
//! \param[in] raw data from register read
//! \return    converted acceleration data
extern int32 ADXL355_AccDataConv(Uint32 raw_data);


#endif /* DEVICES_ADXL359_INC_ADXL359_H_ */
