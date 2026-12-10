
 
// include libraries
#include "hd44780.h"

  // Device Headerfile and Examples Include File

/* @var error status */  
char _twi_error_stat = TWI_ERROR_NONE;
struct I2CHandle LCD;
Uint16 dataBytes[2];
Uint16 status;
Uint16 ControlAddr[2];
/**
 * @desc    TWI init - initialize frequency
 *
 * @param   void
 *
 * @return  void
 */

void TWI_Transmit_Byte(char data)
{

    ControlAddr[0] = data;
    ControlAddr[1] = 0;
    LCD.SlaveAddr         = LCD_SLAVE_ADDRESS;
    LCD.pControlBuffer    = ControlAddr;
    LCD.NumOfControlBytes = 1;
    LCD.pMsgBuffer        = 0;
    LCD.NumOfDataBytes    = LCD_DATA_BYTES;
    LCD.Timeout           = 1000;
    status = I2CMasterWrite(&LCD);
}

/**
 * @desc    TWI stop
 *
 * @param   void
 *
 * @return  void
 */
void TWI_Stop(void)
{
  // End TWI
  // -------------------------------------------------
  // send stop sequence
  //TWI_STOP();
    // Generate STOP condition
    I2caRegs.I2CMDR.bit.STP = 1;
  // wait for TWINT flag is set
//  TWI_WAIT_TILL_TWINT_IS_SET();
}

void TWI_Error(char status, char expected)
{ 
  // some procedure
   // status = handleNACKandTimeout();
  // error status  
//  _twi_error_stat = TWI_STATUS_INIT;
}
