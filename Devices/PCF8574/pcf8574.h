
#ifndef __HD44780PCF8574_H__
#define __HD44780PCF8574_H__
//
////#include <avr/io.h>
////#include <avr/pgmspace.h>
//#include "F2806x_Examples.h"
//#include "DSP28x_Project.h"  // Device Headerfile and Examples Include File
#include "F2806x_Cla_typedefs.h"// F2806x CLA Type definitions

//
  #define PCF8574_SUCCESS         0
  #define PCF8574_ERROR           1
  #define PCF8574_ADDRESS      0x27


  #define PCF8574_PIN_RS       0x01
  #define PCF8574_PIN_RW       0x02
  #define PCF8574_PIN_E        0x04
  #define PCF8574_PIN_P3       0x08
  #define PCF8574_PIN_DB4      0x10
  #define PCF8574_PIN_DB5      0x20
  #define PCF8574_PIN_DB6      0x40
  #define PCF8574_PIN_DB7      0x80

  #define HD44780_BUSY_FLAG    HD44780_DB7
  #define HD44780_INIT_SEQ     0x30
  #define HD44780_DISP_CLEAR   0x01
  #define HD44780_DISP_OFF     0x08
  #define HD44780_DISP_ON      0x0C
  #define HD44780_CURSOR_ON    0x0E
  #define HD44780_CURSOR_BLINK 0x0F
  #define HD44780_RETURN_HOME  0x02
  #define HD44780_ENTRY_MODE   0x06
  #define HD44780_4BIT_MODE    0x20
  #define HD44780_8BIT_MODE    0x30
  #define HD44780_2_ROWS       0x08
  #define HD44780_FONT_5x8     0x00
  #define HD44780_FONT_5x10    0x04
  #define HD44780_POSITION     0x80

  #define HD44780_SHIFT        0x10
  #define HD44780_CURSOR       0x00
  #define HD44780_DISPLAY      0x08
  #define HD44780_LEFT         0x00
  #define HD44780_RIGHT        0x04

  #define HD44780_ROWS         2
  #define HD44780_COLS         16

  #define HD44780_ROW1_START   0x00
  #define HD44780_ROW1_END     HD44780_COLS
  #define HD44780_ROW2_START   0x40
  #define HD44780_ROW2_END     HD44780_COLS

  // set bit
  #define SETBIT(REG, BIT) { REG |= (1 << BIT); }
  // clear bit
  #define CLRBIT(REG, BIT) { REG &= ~(1 << BIT); }
  // set port / pin if bit is set
  #define SET_IF_BIT_IS_SET(REG, PORT, DATA, BIT) { if((DATA & BIT) > 0) { SETBIT(REG, PORT); } }

  /**
   * @desc    LCD init - initialisation routine
   *
   * @param   char
   *
   * @return  char
   */
  char Hd44780Pcf8574Init (char);

  /**
   * @desc    LCD E pulse
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574ePulse (char);

  /**
   * @desc    LCD send instruction
   *
   * @param   char
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574SendInstruction (char, char);

  /**
   * @desc    LCD Send data 8 bits in 4 bits mode
   *
   * @param   char
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574SendData (char, char);

  /**
   * @desc    LCD check BF
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574CheckBF (char);

  /**
   * @desc    LCD send 4bits in 4 bit mode
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574Send4bitsM4bI (char);

  /**
   * @desc    LCD send 8bits in 4 bit mode
   *
   * @param   char
   * @param   char
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574Send8bitsM4bI (char, char, char);

  /**
   * @desc    LCD display clear
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574DisplayClear (char);

  /**
   * @desc    LCD display on
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574DisplayOn (char);

  /**
   * @desc    LCD cursor on, display on
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574CursorOn(char);

  /**
   * @desc    LCD cursor blink, cursor on, display on
   *
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574CursorBlink (char);

  /**
   * @desc    LCD draw char
   *
   * @param   char
   * @param   char
   *
   * @return  void
   */
  void Hd44780Pcf8574DrawChar (char, char);

  /**
   * @desc    LCD draw string
   *
   * @param   char
   * @param   char *
   *
   * @return  void
   */
  void Hd44780Pcf8574DrawString (char, char *);

  /**
   * @desc    LCD Go to position x, y
   *
   * @param   char
   * @param   char
   * @param   char
   *
   * @return  char
   */
  char HD44780PCF8574PositionXY (char, char, char);

  /**
   * @desc    Shift cursor / display to left / right
   *
   * @param   char addr
   * @param   char item {HD44780_CURSOR; HD44780_DISPLAY}
   * @param   char direction {HD44780_RIGHT; HD44780_LEFT}
   *
   * @return  char
   */
  char Hd44780Pcf8574Shift (char, char, char);

  void Hd44780Pcf8574DrawValue (char addr, int32 val);

  void HD44780_PCF8574_CursorOff (char addr);

  void Hd44780Pcf8574DrawFloat(char addr, float val);


#endif
