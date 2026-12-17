/*
 * LCDi2c.c
 *
 *  Created on: 01-Feb-2024
 *      Author: akshay.mehrotra
 */

#include "RPM_Display.h"
#include "stdbool.h"
#include "button.h"
#include "CPUTimer.h"


Uint8 WARNING_TEMP=70;
Uint8 OVERHEAT_TEMP=90;

extern button_t *pButton;
extern Timer1ms rpmInitTimer;

// Globals
extern Uint16 RPM_2wheel;
extern Uint16 RPM_4wheel;
extern float Xaxis ;
extern float Yaxis ;
extern float Zaxis ;
extern float temperature;

bool RPM_CALC_FLAG = false;
bool DISPLAY_RESET_FLAG = true;
button_subStates_e presentState = TWO_CYLINDER_MODE;
Uint8 RPM_INIT_FLAG = 0;
Uint16 TxMsgBuffer[MAX_BUFFER_SIZE];
Uint16 RxMsgBuffer[MAX_BUFFER_SIZE];
Uint8 addr = PCF8574_ADDRESS;
//
Uint16 CompareData(Uint16 nBytes);
void pass(void);
void fail(void);
static Uint32 DISPLAYTIME_E = 0;

static void DisplayTemperature();
void RpmDisplay4Wheeler_warn ();
static void LcdResync(void);

void DisplayButtonStateMachine()
{
    switch(pButton->state)
    {
    case FOUR_WHEELER_MODE :
        //       if(pButton->subState == DEFAULT_STATE && (pButton->buttonPressDur == long_press))
        //       {

        if(temperature > OVERHEAT_TEMP)
        {
            RpmDisplay4Wheeler_warn ();
        }
        else
        {
            RpmDisplay4Wheeler();
        }
        break;
    case TWO_WHEELER_MODE :
        RpmDisplay2Wheeler();
        //         RpmTtlPulse(RPM_2wheel);
        break;

    default:
        break;
    }
}

void RpmDisplay4Wheeler_warn()
{
    DisplayTemperature();
    RpmTtlPulse(0);
}

void RpmDisplay4Wheeler()
{
    static Uint16 tempRpm = 0;
    static Uint32 DISPLAYTIME_S = 0;
    static Uint16 oldtemperature = 0;
    if (DISPLAY_RESET_FLAG )
    {
        DisplayRefresh();
        DISPLAY_RESET_FLAG = false;
    }
    if(RPM_4wheel == 0)
    {
        RPM_INIT_FLAG =0;
        //       DISPLAY_RESET_FLAG = true;
    }


    if(RPM_INIT_FLAG==0)
    {
        HD44780PCF8574PositionXY(addr, 0, 1);
        Hd44780Pcf8574DrawString(addr, "Maintain:1500RPM");
//        Hd44780Pcf8574DrawString(addr, "Device Temp:");
//
//        HD44780PCF8574PositionXY(addr, 13, 1);
//        Hd44780Pcf8574DrawValue(addr, temperature);

        HD44780PCF8574PositionXY(addr, 0, 0);
        if (pButton->subState == FOUR_CYLINDER_MODE)
        {
            Hd44780Pcf8574DrawString(addr, "4  CYLINDER ");
        } else if (pButton->subState == THREE_CYLINDER_MODE)
        {
            Hd44780Pcf8574DrawString(addr, "3  CYLINDER ");
        }else if (pButton->subState == SIX_CYLINDER_MODE)
        {
            Hd44780Pcf8574DrawString(addr, "6  CYLINDER ");
        }else if (pButton->subState == DEFAULT_STATE)
        {
            Hd44780Pcf8574DrawString(addr, "4 WHEELER ");
        }
        if(RPM_4wheel >= 1200 && RPM_4wheel<= 2800)                // change to 2000 to 2500
        {
            HD44780PCF8574PositionXY(addr, 0, 0);
            Hd44780Pcf8574DrawString(addr, "Initializing RPM");
            HD44780PCF8574PositionXY(addr, 0, 1);
            Hd44780Pcf8574DrawString(addr, "                        ");
            setTimeout(&rpmInitTimer,3000);                    // change to 5000
            RPM_INIT_FLAG=1;
        }
    }
    else if(RPM_INIT_FLAG == 1 && (RPM_4wheel < 1200 || RPM_4wheel> 2800) && !checkTimeout(&rpmInitTimer) )
    {
        Hd44780Pcf8574DisplayClear(addr);
        DELAY_US(10);
        Hd44780Pcf8574DisplayOn(addr);
        DISPLAY_RESET_FLAG = false;
        HD44780PCF8574PositionXY(addr, 0, 0);
        Hd44780Pcf8574DrawString(addr, "REINITAILIZE");
        RPM_INIT_FLAG = 0;
        clearTimeout(&rpmInitTimer);
    }

    else if(checkTimeout(&rpmInitTimer) && RPM_INIT_FLAG< 3)
    {
        DISPLAYTIME_S = CpuTimer0.InterruptCount;
        if( RPM_INIT_FLAG==1)
        {
            RPM_INIT_FLAG = 2;
        }
        if(RPM_INIT_FLAG == 2 && RPM_4wheel == 0 &&  tempRpm==0)
        {
            setTimeout(&rpmInitTimer,20000);
            RPM_INIT_FLAG = 3;
        }
        if (tempRpm != RPM_4wheel )
        {
            DisplayCylinder();

            if (RPM_4wheel == 0 || tempRpm ==0)
            {
                HD44780PCF8574PositionXY(addr, 8, 0);
                Hd44780Pcf8574DrawString (addr, "0000");
                if(RPM_INIT_FLAG == 2)
                {
                    setTimeout(&rpmInitTimer,2000);
                    RPM_INIT_FLAG = 3;
                    DISPLAY_RESET_FLAG = true;
                }
            }
            else
            {
                if( tempRpm < 1000 )
                {
                    HD44780PCF8574PositionXY(addr, 8, 0);
                    Hd44780Pcf8574DrawString (addr, "0");
                    HD44780PCF8574PositionXY(addr, 9, 0);
                    Hd44780Pcf8574DrawValue(addr, tempRpm);
                    HD44780PCF8574PositionXY(addr, 0, 1);
                    Hd44780Pcf8574DrawString (addr, "Device Temp:");
                    HD44780PCF8574PositionXY(addr, 13, 1);
                    Hd44780Pcf8574DrawValue(addr, temperature);
                    DELAY_US(100);
                }
                else
                {
                    //Update the display with the current RPM value
                    HD44780PCF8574PositionXY(addr, 8, 0);
                    Hd44780Pcf8574DrawValue(addr, tempRpm);
                    HD44780PCF8574PositionXY(addr, 0, 1);
                    Hd44780Pcf8574DrawString (addr, "Device Temp:");
                    HD44780PCF8574PositionXY(addr, 13, 1);
                    Hd44780Pcf8574DrawValue(addr, temperature);
                    DELAY_US(100);
                }
            }
            if(temperature > WARNING_TEMP)
            {
                DisplayTemperature();
            }
        }
        DISPLAYTIME_E= CpuTimer0.InterruptCount - DISPLAYTIME_S;
    }
    if(RPM_INIT_FLAG == 3 && checkTimeout(&rpmInitTimer))
    {
        RPM_INIT_FLAG = 0;
        DISPLAY_RESET_FLAG = true;
        presentState =  TWO_CYLINDER_MODE;
    }
    else if(RPM_INIT_FLAG == 3 && (RPM_4wheel >500) && !checkTimeout(&rpmInitTimer))
    {
        RPM_INIT_FLAG= 1;
        DISPLAY_RESET_FLAG = true;
        presentState = TWO_CYLINDER_MODE;

    }
    RpmTtlPulse(RPM_4wheel);
    tempRpm = RPM_4wheel;
    if(tempRpm < 300) tempRpm = 300;                    //RPM meter display
//    if(tempRpm > 3500) tempRpm = 3500;
    RpmTtlPulse(RPM_4wheel);                               // TTL Output
}

/********************************** TWO WHEELER RPM DISPLAY *****************************************/

void RpmDisplay2Wheeler()
{
    static Uint16 tempRpm = 0;
    static Uint32 DISPLAYTIME_S = 0;
    //   static Uint16 oldtemperature = 0;
    if (DISPLAY_RESET_FLAG )
    {
        DisplayRefresh();
        DISPLAY_RESET_FLAG = false;
    }

    if(RPM_INIT_FLAG==0)
    {
        HD44780PCF8574PositionXY(addr, 0, 1);
        Hd44780Pcf8574DrawString(addr, "Reach 1000RPM");
        HD44780PCF8574PositionXY(addr, 0, 0);
        if (pButton->subState2 == TWO_WHEELER_DEFAULT_STATE)
        {
            Hd44780Pcf8574DrawString(addr, "2 WHEELER");
        }
        else if (pButton->subState2 == TWO_WHEELER_SINGLE_PULSE)
        {
            Hd44780Pcf8574DrawString(addr, "RPM PULSE");
        }
        else if (pButton->subState2 == TWO_WHEELER_DOUBLE_PULSE)
        {
            Hd44780Pcf8574DrawString(addr, "RPM PULSEX2");
        }
        if(RPM_2wheel >= 900 )
        {
            HD44780PCF8574PositionXY(addr, 0, 0);
            Hd44780Pcf8574DrawString(addr, "Initializing RPM");
            setTimeout(&rpmInitTimer,3000);
            RPM_INIT_FLAG=1;
        }
    }
    else if(RPM_INIT_FLAG == 1 && (RPM_2wheel <900) && !checkTimeout(&rpmInitTimer) )
    {
        Hd44780Pcf8574DisplayClear(addr);
        DELAY_US(10);
        Hd44780Pcf8574DisplayOn(addr);
        DISPLAY_RESET_FLAG = false;
        HD44780PCF8574PositionXY(addr, 0, 0);
        Hd44780Pcf8574DrawString(addr, "REINITAILIZE");
        RPM_INIT_FLAG = 0;
        clearTimeout(&rpmInitTimer);
    }

    else if(checkTimeout(&rpmInitTimer)  && RPM_INIT_FLAG< 3)
    {
        DISPLAYTIME_S = CpuTimer0.InterruptCount;
        if( RPM_INIT_FLAG==1)
        {
            RPM_INIT_FLAG = 2;
        }
        if(RPM_INIT_FLAG == 2 && RPM_4wheel == 0 &&  tempRpm==0)
        {
            setTimeout(&rpmInitTimer,2000);
            RPM_INIT_FLAG = 3;
        }
        if (tempRpm != RPM_2wheel )
        {
            DisplayClampOrSensor();

            if (RPM_2wheel == 0 || tempRpm ==0)
            {
                HD44780PCF8574PositionXY(addr, 8, 0);
                Hd44780Pcf8574DrawString (addr, "0000");
                if(RPM_INIT_FLAG == 2)
                {
                    setTimeout(&rpmInitTimer,2000);
                    RPM_INIT_FLAG = 3;
                }
            }
            else
            {
                if( tempRpm < 1000 )
                {
                    HD44780PCF8574PositionXY(addr, 8, 0);
                    Hd44780Pcf8574DrawString (addr, "0");
                    HD44780PCF8574PositionXY(addr, 9, 0);
                    Hd44780Pcf8574DrawValue(addr, tempRpm);

                }
                else
                {
                    //Update the display with the current RPM value
                    HD44780PCF8574PositionXY(addr, 8, 0);
                    Hd44780Pcf8574DrawValue(addr, tempRpm);

                }
            }
            //         if(temperature != oldtemperature)
            //         {
            //         DisplayTemperature();
            //         }
            //         oldtemperature  =temperature;
        }
        DISPLAYTIME_E= CpuTimer0.InterruptCount - DISPLAYTIME_S;
    }
    if(RPM_INIT_FLAG == 3 && checkTimeout(&rpmInitTimer))
    {
        RPM_INIT_FLAG = 0;
        DISPLAY_RESET_FLAG = true;
        presentState =  TWO_CYLINDER_MODE;
    }
    else if(RPM_INIT_FLAG == 3 && (RPM_2wheel >500) && !checkTimeout(&rpmInitTimer))
    {
        RPM_INIT_FLAG= 1;
        DISPLAY_RESET_FLAG = true;
        presentState = TWO_CYLINDER_MODE;

    }
    RpmTtlPulse(RPM_2wheel);
    tempRpm = RPM_2wheel;
}

void RpmRawVibrationData()
{
    Hd44780Pcf8574DisplayClear(addr);
    HD44780PCF8574PositionXY(addr, 0, 0);
    Hd44780Pcf8574DrawString(addr, "X");

    HD44780PCF8574PositionXY(addr, 2, 0);
    Hd44780Pcf8574DrawFloat(addr, Xaxis);

    HD44780PCF8574PositionXY(addr, 0, 1);
    Hd44780Pcf8574DrawString(addr, "Y");
    HD44780PCF8574PositionXY(addr, 2, 1);
    Hd44780Pcf8574DrawFloat(addr, Yaxis);

    HD44780PCF8574PositionXY(addr, 9, 1);
    Hd44780Pcf8574DrawString(addr, "Z");
    HD44780PCF8574PositionXY(addr, 10, 1);
    Hd44780Pcf8574DrawFloat(addr, Zaxis);

    HD44780PCF8574PositionXY(addr, 12, 0);
    Hd44780Pcf8574DrawString(addr, "T");
    HD44780PCF8574PositionXY(addr, 13, 0);
    Hd44780Pcf8574DrawValue(addr, temperature);
}

void RpmDisplayInit()
{
    //
    //Uint16 i;

    Hd44780Pcf8574Init(addr);

    Hd44780Pcf8574CursorBlink(addr);

    Hd44780Pcf8574DisplayClear(addr);
    //DELAY_US(1000);

    // display on
    Hd44780Pcf8574DisplayOn(addr);
    // draw char
    HD44780PCF8574PositionXY(addr, 0, 0);
    Hd44780Pcf8574DrawString(addr, "4 WHEELER");

    HD44780PCF8574PositionXY(addr, 0, 1);
    Hd44780Pcf8574DrawString(addr, "2WHEELER v1.48.4");
    HD44780_PCF8574_CursorOff(addr);
    //delay();
    //
}

void RpmDisplayReset()
{
    static Uint8 buttonState_sp = 0;
    static Uint8 buttonOldState_sp = 0;

    static Uint8 buttonState_lp = 0;
    static Uint8 buttonOldState_lp = 0;
    buttonState_sp = pButton->shortPress_Count;
    buttonState_lp = pButton->longPress_Count;
    if((buttonState_sp != buttonOldState_sp) || (buttonState_lp != buttonOldState_lp) )
    {
        Hd44780Pcf8574DisplayClear(addr);
        DELAY_US(10);
        // display on
        Hd44780Pcf8574DisplayOn(addr);
        buttonOldState_sp = buttonState_sp;
        buttonOldState_lp = buttonState_lp;
        RPM_INIT_FLAG = 0;
        HD44780_PCF8574_CursorOff(addr);

        /*Initialize ADXL Vibration Sensor*/
        AdxlInit();
    }
}

Uint16 CompareData(Uint16 nBytes)
{
    Uint16 i;

    for(i = 0; i < nBytes; i++)
    {
        if(TxMsgBuffer[i] != RxMsgBuffer[i])
        {
            return 0xFFFF;
        }
    }

    return SUCCESS;
}


void DisplayError()
{
    Hd44780Pcf8574DisplayClear(addr);
    Hd44780Pcf8574DisplayOn(addr);
    // draw char
    HD44780PCF8574PositionXY(addr, 0, 0);
    Hd44780Pcf8574DrawString(addr, "Error");

    HD44780PCF8574PositionXY(addr, 0, 1);
    Hd44780Pcf8574DrawString(addr, "Reboot Device");
}

void SensorSettingError()
{
    Hd44780Pcf8574DisplayClear(addr);
    Hd44780Pcf8574DisplayOn(addr);
    // draw char
    HD44780PCF8574PositionXY(addr, 0, 0);
    Hd44780Pcf8574DrawString(addr, "Filter Error");

    HD44780PCF8574PositionXY(addr, 0, 1);
    Hd44780Pcf8574DrawString(addr, "Check Sensor");
}

void DisplayRegValue(Uint16 Register)
{
    Hd44780Pcf8574DisplayClear(addr);
    Hd44780Pcf8574DisplayOn(addr);
    // draw char
    HD44780PCF8574PositionXY(addr, 0, 0);
    Hd44780Pcf8574DrawString(addr, "REG");

    HD44780PCF8574PositionXY(addr, 0, 1);
    Hd44780Pcf8574DrawValue(addr, Register);
}

Uint16 RpmContinousDisplay(Uint16 RPM)
{
    int16 RpmRoundOff = 0;
    static Uint16 tempRpm = 0;

    // Calculate the difference between the current and next RPM values
    int16 diff = RPM_4wheel - tempRpm;
    // Update the display incrementally by place values
    int16 placeValues[] = {1000, 100, 10, 1};

    RpmRoundOff = diff % placeValues[3];
    Uint16 i = 0;
    for (i = 0; i < 4; i++)
    {
        int16 placeDiff = diff / placeValues[i];
        diff %= placeValues[i];

        while (placeDiff != 0)
        {
            if (placeDiff > 0)
            {
                tempRpm += placeValues[i];
                placeDiff--;
            }
            else
            {
                tempRpm -= placeValues[i];
                placeDiff++;
            }

            //            Update the display with the current RPM value
            HD44780PCF8574PositionXY(addr, 0, 1);
            Hd44780Pcf8574DrawValue(addr, tempRpm);

            // Add a delay to control the update speed
        }
    }
}

void DisplayClampOrSensor()
{
    if((presentState != pButton->subState) || DISPLAY_RESET_FLAG )
    {
        DisplayRefresh();
        HD44780PCF8574PositionXY(addr, 0, 0);
        if (pButton->subState2 == TWO_WHEELER_SINGLE_PULSE)
        {
            Hd44780Pcf8574DrawString(addr, "C RPM:");
        }
        else if (pButton->subState2 == TWO_WHEELER_DOUBLE_PULSE)
        {
            Hd44780Pcf8574DrawString(addr, "V RPM:");
        }
        else if (pButton->subState2 == TWO_WHEELER_DEFAULT_STATE) {
            Hd44780Pcf8574DrawString(addr, "RPM 2W:");
        }
        presentState =  pButton->subState;
    }
}



void DisplayCylinder()
{
    //    if((presentState != pButton->subState) || DISPLAY_RESET_FLAG  )
    //    {
    DisplayRefresh();
    HD44780PCF8574PositionXY(addr, 0, 0);
    if (pButton->subState == FOUR_CYLINDER_MODE) {
        Hd44780Pcf8574DrawString(addr, "4C RPM:");
    }
    else if (pButton->subState == THREE_CYLINDER_MODE) {
        Hd44780Pcf8574DrawString(addr, "3C RPM:");
    }
    else if (pButton->subState == SIX_CYLINDER_MODE) {
        Hd44780Pcf8574DrawString(addr, "6C RPM:");
    }
    else if (pButton->subState == DEFAULT_STATE) {
        Hd44780Pcf8574DrawString(addr, "4C RPM :");
    }
    presentState =  pButton->subState;
    //    }
}

static void DisplayTemperature()
{
    if(temperature > WARNING_TEMP && temperature < OVERHEAT_TEMP )
    {
        HD44780PCF8574PositionXY(addr, 0, 1);
        Hd44780Pcf8574DrawString(addr, "Temp Warning");
        return;
    }
    else if(temperature > 200 )
    {
        HD44780PCF8574PositionXY(addr, 0, 0);
        Hd44780Pcf8574DrawString(addr, "Err- Check Cable");
        return;
    }
    else if(temperature > OVERHEAT_TEMP )
    {
        HD44780PCF8574PositionXY(addr, 0, 0);
        Hd44780Pcf8574DrawString(addr, "Overheat Warning");
        //         HD44780PCF8574PositionXY(addr, 4, 1);
        //         Hd44780Pcf8574DrawString(addr, "Warning");
        return;
    }
    DISPLAY_RESET_FLAG= 1;
}

//void DisplayRefresh()
//{
//    Hd44780Pcf8574DisplayClear(addr);
//    DELAY_US(10);
//    Hd44780Pcf8574DisplayOn(addr);
//}

static void LcdResync(void)
{
    Hd44780Pcf8574Send4bitsM4bI(0x38);  DELAY_US(5000);  // 0x30 + backlight
    Hd44780Pcf8574Send4bitsM4bI(0x38);  DELAY_US(200);
    Hd44780Pcf8574Send4bitsM4bI(0x38);  DELAY_US(200);
    Hd44780Pcf8574Send4bitsM4bI(0x28);  DELAY_US(200);   // back to 4-bit
    Hd44780Pcf8574SendInstruction(addr, 0x28);           // 2 lines
    Hd44780Pcf8574SendInstruction(addr, 0x0C);           // display on, cursor off
    Hd44780Pcf8574SendInstruction(addr, 0x06);           // entry mode
}

void DisplayRefresh()
{
    LcdResync();
    Hd44780Pcf8574DisplayClear(addr);
    Hd44780Pcf8574DisplayOn(addr);
}
