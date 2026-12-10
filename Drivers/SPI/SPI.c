/*****************************************************************************
| Project Name:   ${AMS_AVL_project}
|    File Name:    SPI.c
|
|  Description:
|   Insert Description here
|
|-----------------------------------------------------------------------------
|               C O P Y R I G H T
|-----------------------------------------------------------------------------
| Copyright (c)  AMS    All rights reserved.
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
#include "SPI.h"

//
// spi_init -
//

void
SpiInit()
{
    SpiaRegs.SPICCR.all =0x000F;  // Reset on, rising edge, 16-bit char bits

    //
    // Enable master mode, normal phase, enable talk, and SPI int disabled.
    //
    SpiaRegs.SPICTL.all =0x0006;

    SpiaRegs.SPIBRR = 0x0007;        //LOSPCP clk = 90mhz/7 and SPI Clk= (90/7)/SPIBRR
//    SpiaRegs.SPIBRR = 63;             // for 100kh
    SpiaRegs.SPICCR.all =0x008F;   // Relinquish SPI from Reset
    SpiaRegs.SPIPRI.bit.FREE = 1;  // Set so breakpoints don't disturb xmission
}
//
// spi_xmit -
//
void
SpiXmit(Uint16 a)
{
    SpiaRegs.SPITXBUF=a;
}
void
SpiFifoInit(void)
{
    //
    // Initialize SPI FIFO registers
    //
    SpiaRegs.SPIFFTX.all=0xE040;
    SpiaRegs.SPIFFRX.all=0x2044;
    SpiaRegs.SPIFFCT.all=0x0;
}

void SpiCsLow(void)  { GpioDataRegs.GPACLEAR.bit.GPIO8 = 1; }
void SpiCsHigh(void) { GpioDataRegs.GPASET.bit.GPIO8   = 1; }






//void SpiCsLow()
//{
//    GpioDataRegs.GPADAT.bit.GPIO8 = 0;
//}
//void SpiCsHigh()
//{
//    GpioDataRegs.GPADAT.bit.GPIO8 = 1;
//}

void SPI_test_ADXL(Uint16 address)
{
        Uint8 rdata=0;  // received data

              //
              // Transmit data
              //
              SpiXmit(address);

              while(SpiaRegs.SPIFFRX.bit.RXFFST !=1)
              {

              }
              rdata = SpiaRegs.SPIRXBUF;

              rdata = rdata &0x00FF;

}

void
error(void)
{
    __asm("     ESTOP0");                       // Test failed!! Stop!
    for (;;);
}

Uint16 read_register(Uint16 address)
{
    Uint16 rdata=0;  // received data
    SpiCsLow();
    SpiXmit(address);
    while(SpiaRegs.SPIFFRX.bit.RXFFST !=1)
    {

    }
    rdata = SpiaRegs.SPIRXBUF;
    SpiCsHigh();
    rdata = rdata &0x00FF;
    return rdata;
}

bool WriteRegister(Uint16 address, Uint16 data)
{
    Uint16 write_command = address;
    Uint16 write_data = data;
    Uint16 read_buff;
    // Send read command
    SpiCsLow();

    SpiXmit(write_command);

    // Wait until data is Transmitted
    while(SpiaRegs.SPIFFTX.bit.TXFFST != 1)
    {

    }
    // Read the data from the SPI receive buffer
   if( write_data == SpiaRegs.SPITXBUF )
   {
       SpiCsHigh();
       return true;
   }
   read_buff = SpiaRegs.SPIRXBUF;

   SpiCsHigh();
    return false;
}



