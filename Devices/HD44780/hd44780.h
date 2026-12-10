

#include <stdio.h>
#include "i2cLib_FIFO_polling.h"
#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
//#include <avr/io.h>

#ifndef __TWI_H__
#define __TWI_H__

//
// Defines
//
#define LCD_SLAVE_ADDRESS        0x27
#define LCD_HIGH_ADDR            0x00//0x03
#define LCD_LOW_ADDR             0x00//0x01
#define LCD_READ_ATTEMPTS        10
#define LCD_DATA_BYTES           0

  // TWI status mask
  //#define TWI_STATUS                    (TWI_TWSR & 0xF8)
  #define TWI_WRITE                     0
  #define TWI_READ                      1

  // TWI CLK frequency
  //  @param TWBR
  //  @param Prescaler
  //    TWPS1 TWPS0  - PRESCALER
  //      0     0    -     1
  //      0     1    -     4
  //      1     0    -    16
  //      1     1    -    64


  // definitions
  #define TWI_STATUS_INIT       0xFF
  #define TWI_SUCCESS              0
  #define TWI_ERROR                1
  #define TWI_ERROR_NONE           0 


  /* @var error status */  
  extern char _twi_error_stat;


  void TWI_Transmit_Byte (char);

  /**
   * @desc    TWI stop
   *
   * @param   void
   *
   * @return  void
   */
  void TWI_Stop (void);

  /**
   * @desc    TWI Error
   *
   * @param   char
   * @param   char
   *
   * @return  void
   */
  void TWI_Error (char, char);
  
#endif
