

// include libraries
#include "../PCF8574/pcf8574.h"

#include <stdio.h>

#include "../HD44780/hd44780.h"


// +---------------------------+
// |         Power on          |
// | Wait for more than 15 ms  |   // 15 ms wait
// | after VCC rises to 4.5 V  |
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |
// |   0   0   0   0   1   1   |   // Initial sequence 0x30
// | Wait for more than 4.1 ms |   // 4.1 ms us writing DATA into DDRAM or CGRAM
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |
// |   0   0   0   0   1   1   |   // Initial sequence 0x30
// | Wait for more than 0.1 ms |   // 100 us writing DATA into DDRAM or CGRAM
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |   // Initial sequence 0x30
// |   0   0   0   0   1   1   |   // 37 us writing DATA into DDRAM or CGRAM 4 us tadd - time after busy flag disapeared
// | Wait for more than 45 us  |   // 37 us + 4 us = 41 us * (270/250) = 45us
// +---------------------------+
//              |
// +---------------------------+   // 4bit mode 0x20 !!! MUST BE SET TIME, BF CHECK DOESN'T WORK CORRECTLY !!!
// |  RS R/W DB7 DB6 DB5 DB4   |   //
// |   0   0   0   0   1   0   |   // 37 us writing DATA into DDRAM or CGRAM 4 us tadd - time after busy flag disapeared
// | Wait for more than 45 us  |   // !!! MUST BE SET DELAY TIME, BUSY FLAG CHECK DOESN'T WORK CORRECTLY !!!
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |   // Display off 0x28
// |   0   0   0   0   1   0   |   //
// |   0   0   1   0   0   0   |   //
// |    Wait for BF Cleared    |   // Wait for 50us
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |   // Display clear 0x01
// |   0   0   0   0   0   0   |   //
// |   0   0   0   0   0   1   |   //
// |    Wait for BF Cleared    |   // Wait for 50us
// +---------------------------+
//              |
// +---------------------------+
// |  RS R/W DB7 DB6 DB5 DB4   |   // Entry mode set 0x06
// |   0   0   0   0   0   0   |   //
// |   0   0   0   1   1   0   |   // shift cursor to the left, without text shifting
// |    Wait for BF Cleared    |   // Wait for 50us
// +---------------------------+

/**
 * @desc    LCD init - initialisation routine
 *
 * @param   char
 *
 * @return  char
 */
char Hd44780Pcf8574Init (char addr)
{ ;
  // delay > 15ms

  DELAY_US(160);//_delay_ms(16);


  // Init TWI
//  TWI_Init();

  // TWI: start
  // -------------------------
//  TWI_MT_Start();

  // TWI: send SLAW
  // -------------------------
  //done by TWI_MT_Start now//TWI_Transmit_SLAW(addr);

  // DB7 BD6 DB5 DB4 P3 E RW RS
  // DB4=1, DB5=1 / BF cannot be checked in these instructions
  // ---------------------------------------------------------------------
  Hd44780Pcf8574Send4bitsM4bI(PCF8574_PIN_DB4 | PCF8574_PIN_DB5);
  // delay > 4.1ms
  DELAY_US(50); // _delay_ms(5);

  // DB4=1, DB5=1 / BF cannot be checked in these instructions
  // ---------------------------------------------------------------------
  Hd44780Pcf8574Send4bitsM4bI(PCF8574_PIN_DB4 | PCF8574_PIN_DB5);
  // delay > 100us
  DELAY_US(500);// _delay_us(110);

  // DB4=1, DB5=1 / BF cannot be checked in these instructions
  // ---------------------------------------------------------------------
  Hd44780Pcf8574Send4bitsM4bI(PCF8574_PIN_DB4 | PCF8574_PIN_DB5);
  // delay > 45us (=37+4 * 270/250)
  DELAY_US(500);//_delay_us(50);

  // DB5=1 / 4 bit mode 0x20 / BF cannot be checked in these instructions
  // ----------------------------------------------------------------------
  Hd44780Pcf8574Send4bitsM4bI(PCF8574_PIN_DB5);
  // delay > 45us (=37+4 * 270/250)
  DELAY_US(500);//_delay_us(50);

  // TWI Stop
  TWI_Stop();

  // 4 bit mode, 2 rows, font 5x8
  Hd44780Pcf8574SendInstruction(addr, HD44780_4BIT_MODE | HD44780_2_ROWS | HD44780_FONT_5x8);

  // display off 0x08 - send 8 bits in 4 bit mode
  Hd44780Pcf8574SendInstruction(addr, HD44780_DISP_OFF);

  // display clear 0x01 - send 8 bits in 4 bit mode
  Hd44780Pcf8574SendInstruction(addr, HD44780_DISP_CLEAR);

  // entry mode set 0x06 - send 8 bits in 4 bit mode
  Hd44780Pcf8574SendInstruction(addr, HD44780_ENTRY_MODE);

  // return success
  return PCF8574_SUCCESS;
}

/**
 * @desc    LCD E pulse
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574ePulse (char data)
{
  // E pulse
  // ----------------------------------
  TWI_Transmit_Byte(data | PCF8574_PIN_E);
  // PWeh delay time > 450ns
  DELAY_US(25);//_delay_us(0.5);
  // E down
  TWI_Transmit_Byte(data & ~PCF8574_PIN_E);
  // PWeh delay time > 450ns
  DELAY_US(25);// _delay_us(0.5);
}

/**
 * @desc    LCD send 4bits in 4 bit mode
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574Send4bitsM4bI (char data)
{
  // Send upper nibble, E up
  // ----------------------------------
  TWI_Transmit_Byte(data);
  // E pulse
  Hd44780Pcf8574ePulse(data);
}

/**
 * @desc    LCD send 8bits in 4 bit mode
 *
 * @param   char
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574Send8bitsM4bI (char addr, char data, char annex)
{
  // upper nible with backlight
  char up_nibble = (data & 0xF0) | annex;
  // lower nibble with backlight
  char low_nibble = (data << 4) | annex;

  // TWI: start
  // -------------------------
//  TWI_MT_Start();

  // TWI: send SLAW
  // -------------------------
//  TWI_Transmit_SLAW(addr);//send address

  // Send upper nibble, E up
  // ----------------------------------
  TWI_Transmit_Byte(up_nibble);
  // E pulse
  Hd44780Pcf8574ePulse(up_nibble);

  // Send lower nibble, E up
  // ----------------------------------
  TWI_Transmit_Byte(low_nibble);
  // E pulse
  Hd44780Pcf8574ePulse(low_nibble);

  // TWI Stop
  TWI_Stop();
}

/**
 * @desc    LCD check BF
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574CheckBF (char addr)
{
}

/**
 * @desc    LCD Send instruction 8 bits in 4 bits mode
 *
 * @param   char
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574SendInstruction (char addr, char instruction)
{
  // send instruction
  Hd44780Pcf8574Send8bitsM4bI(addr, instruction, PCF8574_PIN_P3);
  // check BF
  //HD44780_PCF8574_CheckBF(addr);
  DELAY_US(10); //_delay_ms(50);

  if (instruction == HD44780_DISP_CLEAR || instruction == HD44780_RETURN_HOME)
      DELAY_US(2000);
  else
      DELAY_US(50);
}

/**
 * @desc    LCD Send data 8 bits in 4 bits mode
 *
 * @param   char
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574SendData (char addr, char data)
{
  // send data
  // data/command -> pin RS High
  // backlight -> pin P3
  Hd44780Pcf8574Send8bitsM4bI(addr, data, PCF8574_PIN_RS | PCF8574_PIN_P3);
  // check BF
  //HD44780_PCF8574_CheckBF(addr);
  //_delay_ms(50);
}

/**
 * @desc    LCD Go to position x, y
 *
 * @param   char
 * @param   char
 * @param   char
 *
 * @return  char
 */
char HD44780PCF8574PositionXY (char addr, char x, char y)
{
  if (x > HD44780_COLS || y > HD44780_ROWS) {
    // error
    return PCF8574_ERROR;
  }
  // check which row
  if (y == 0) {
    // send instruction 1st row
    Hd44780Pcf8574SendInstruction(addr, (HD44780_POSITION | (HD44780_ROW1_START + x)));
  } else if (y == 1) {
    // send instruction 2nd row
    Hd44780Pcf8574SendInstruction(addr, (HD44780_POSITION | (HD44780_ROW2_START + x)));
  }
  // success
  return PCF8574_SUCCESS;
}

/**
 * @desc    LCD display clear
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574DisplayClear (char addr)
{
  // Diplay clear
  Hd44780Pcf8574SendInstruction(addr, HD44780_DISP_CLEAR);
}

/**
 * @desc    LCD display on
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574DisplayOn (char addr)
{
  // send instruction - display on
  Hd44780Pcf8574SendInstruction(addr, HD44780_DISP_ON);
}

/**
 * @desc    LCD cursor on, display on
 *
 * @param   char
 *
 * @return  void
 */
void HD44780_PCF8574_CursorOn (char addr)
{
  // send instruction - cursor on
  Hd44780Pcf8574SendInstruction(addr, HD44780_CURSOR_ON);
}

void HD44780_PCF8574_CursorOff (char addr)
{
  // send instruction - cursor on
  Hd44780Pcf8574SendInstruction(addr, 0x0C);
}
/**
 * @desc    LCD cursor blink, cursor on, display on
 *
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574CursorBlink (char addr)
{
  // send instruction - Cursor blink
  Hd44780Pcf8574SendInstruction(addr, HD44780_CURSOR_BLINK);
}

/**
 * @desc    LCD draw char
 *
 * @param   char
 * @param   char
 *
 * @return  void
 */
void Hd44780Pcf8574DrawChar (char addr, char character)
{
  // Draw character
  Hd44780Pcf8574SendData(addr, character);
  DELAY_US(10);
}

/**
 * @desc    LCD draw string
 *
 * @param   char
 * @param   char *
 *
 * @return  void
 */
void Hd44780Pcf8574DrawString (char addr, char *str)
{
  unsigned short int i = 0;
  // loop through chars
  while (str[i] != '\0') {
    // draw individual chars
    Hd44780Pcf8574DrawChar(addr, str[i++]);
  }
}


void Hd44780Pcf8574DrawValue (char addr, int32 val)
{
int i = 0;
int index = 0;
char buffer[7]={0};
int k=0;
if(val == 0)
    {
    for(k=0; k<7;k++)
    buffer[index++] = '0';
    }
else
    {
        do
        {
        buffer[index++] = '0'+ (val % 10);
        val /= 10;
        }
        while(val!=0);
     }
  buffer[index] = '\0';
  for(i = index - 1; i>=0; --i)
  {
      Hd44780Pcf8574DrawChar(addr, buffer[i]);
  }
}

/**
 * @desc    Shift cursor / display to left / right
 *
 * @param   char addr
 * @param   char item {HD44780_CURSOR; HD44780_DISPLAY}
 * @param   char direction {HD44780_RIGHT; HD44780_LEFT}
 *
 * @return  char
 */
char Hd44780Pcf8574Shift (char addr, char item, char direction)
{
  // check if item is cursor or display or direction is left or right
  if ((item != HD44780_DISPLAY) && (item != HD44780_CURSOR)) {
    // error
    return PCF8574_ERROR;
  }
  // check if direction is left or right
  if ((direction != HD44780_RIGHT) && (direction != HD44780_LEFT)) {
    // error
    return PCF8574_ERROR;
  }
  // cursor shift
  if (item == HD44780_CURSOR) {
    // right shift
    if (direction == HD44780_RIGHT) {
      // shit cursor to right
      Hd44780Pcf8574SendInstruction(addr, HD44780_SHIFT | HD44780_CURSOR | HD44780_RIGHT);
    } else {
      // shit cursor to left
      Hd44780Pcf8574SendInstruction(addr, HD44780_SHIFT | HD44780_CURSOR | HD44780_LEFT);
    }
  // display shift
  } else {
    // right shift
    if (direction == HD44780_RIGHT) {
      // shit display to right
      Hd44780Pcf8574SendInstruction(addr, HD44780_SHIFT | HD44780_DISPLAY | HD44780_RIGHT);
    } else {
      // shit display to left
      Hd44780Pcf8574SendInstruction(addr, HD44780_SHIFT | HD44780_DISPLAY | HD44780_LEFT);
    }
  }
  // success
  return PCF8574_SUCCESS;
}


void Hd44780Pcf8574DrawFloat(char addr, float val)
{
    char intBuf[10];
    int i = 0;

    // Handle negative values
    if (val < 0)
    {
        Hd44780Pcf8574DrawChar(addr, '-');
        val = -val;
    }

    // Round to 2 decimal places
    val = val + 0.005f;  // rounding manually

    // Extract integer and fractional parts
    int int_part = (int)val;
    int frac_part = (int)((val - int_part) * 100);

    // Convert integer part to string (reversed)
    if (int_part == 0)
    {
        intBuf[i++] = '0';
    }
    else
    {
        while (int_part > 0)
        {
            intBuf[i++] = '0' + (int_part % 10);
            int_part /= 10;
        }
    }

    // Print integer part in correct order
    while (i > 0)
    {
        Hd44780Pcf8574DrawChar(addr, intBuf[--i]);
    }

    // Print decimal point
    Hd44780Pcf8574DrawChar(addr, '.');

    // Always print 2 digits for fractional part
    Hd44780Pcf8574DrawChar(addr, '0' + (frac_part / 10));  // tens
    Hd44780Pcf8574DrawChar(addr, '0' + (frac_part % 10));  // ones
}
