/*
 * button.c
 *
 *  Created on: 13-Mar-2024
 *      Author: akshay.mehrotra
 */

#include "button.h"
#include "CPUTimer.h"
#include "stdbool.h"
//#include "RPMcalculation.h"

button_t Button;
button_t *pButton = &Button;
extern bool DISPLAY_RESET_FLAG;
extern button_subStates_e presentState;


void InitGpioButton()
{
    EALLOW;
    GpioCtrlRegs.GPAPUD.bit.GPIO23 = 0;  // Pull up
    GpioCtrlRegs.GPAQSEL2.bit.GPIO23 = 3; // Asynch input GPIO23 (Inout)
    GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 0; // Configure GPIO16 as Input
    GpioCtrlRegs.GPADIR.bit.GPIO23 = 0;
    EDIS;
}

void InitButton(button_t *button_state)
{
    button_state->buttonPressDur = no_press;
    button_state->is_pressed = false;
    button_state->is_longPress = false;
    button_state->state = NO_STATE;
    button_state->tick_ms = 0;
    button_state->longPress_Count = 0;
    button_state->shortPress_Count = 0;
    button_state->subState = DEFAULT_STATE;
    button_state->subState2 = TWO_WHEELER_DEFAULT_STATE;
}


void buttonDebounceNstate()
{
    ButtonPressStateMachine(pButton);
    pButton->is_pressed = !(GpioDataRegs.GPADAT.bit.GPIO23);
    if( pButton->is_pressed)
    {
        pButton->tick_ms++;
    }
    else if(!pButton->is_pressed && (pButton->tick_ms< DEBOUNCE_PRESS_100ms))
    {
        pButton->tick_ms = 0;
    }
//    else if(!pButton->is_pressed  && pButton->tick_ms > SHORT_PRESS_800ms &)
//    {
//        pButton->tick_ms = 0;
//    }
    if(  (pButton->tick_ms <= SHORT_PRESS_800ms && pButton->tick_ms >= DEBOUNCE_PRESS_100ms) && !(pButton->is_pressed)) //
    {
        if(pButton->buttonPressDur != long_press)
        {
            pButton->buttonPressDur = short_press;
        }
        pButton->tick_ms = 0;
        pButton->shortPress_Count++;
    }
    if( pButton->tick_ms >= LONG_PRESS_1000ms && !(pButton->is_pressed))
    {
        pButton->buttonPressDur = long_press;
        pButton->tick_ms = 0;
        pButton->longPress_Count++;
    }
    if(pButton->longPress_Count % 2 == 0)
    {
        pButton->is_longPress = false;
    }
    else if(pButton->longPress_Count % 2 == 1)
    {
        pButton->is_longPress = true;
    }
}

void ButtonPressStateMachine(button_t *button_state)
{
    switch(button_state->buttonPressDur)
    {
    case short_press:
        switch (button_state->shortPress_Count % 4 )
        {
        case 0:
            presentState = TWO_CYLINDER_MODE;
            button_state->state = TWO_WHEELER_MODE;
            button_state->longPress_Count = 0;
            button_state->subState2 = TWO_WHEELER_DEFAULT_STATE;
            break;
        case 1:
            button_state->state = FOUR_WHEELER_MODE;
            button_state->longPress_Count = 0;
            button_state->subState = FOUR_CYLINDER_MODE;
            break;
        case 2:
            button_state->state = FOUR_WHEELER_MODE;
            button_state->longPress_Count = 0;
            button_state->subState = THREE_CYLINDER_MODE;
            break;
        case 3:
            button_state->state = FOUR_WHEELER_MODE;
            button_state->longPress_Count = 0;
            button_state->subState = SIX_CYLINDER_MODE;
            break;
        }
        break;

    case long_press:
        if(button_state->state==FOUR_WHEELER_MODE)
        {
			switch (button_state->shortPress_Count % 3)
            {
            case 1:
                button_state->subState = FOUR_CYLINDER_MODE;
                break;
            case 2:
                button_state->subState = THREE_CYLINDER_MODE;
                break;
            case 0: // every 3rd press
                button_state->subState = SIX_CYLINDER_MODE;
                break;
            }
        }
        else if(button_state->state==TWO_WHEELER_MODE)
        {
            if((button_state->shortPress_Count % 2  == 0) && (button_state->shortPress_Count!=0))
            {
                button_state->subState2 = TWO_WHEELER_SINGLE_PULSE ;
            }
            else if((button_state->shortPress_Count % 2) == 1)
            {
                button_state->subState2 = TWO_WHEELER_DOUBLE_PULSE ;
            }
            if(button_state->longPress_Count % 2 == 0)
            {
                button_state->buttonPressDur = short_press;
            }
        }
        break;
    case no_press:
    default:
    }
}


void ButtonSubState(button_t *button_state)
{
    switch(button_state->subState)
    {
    case SIX_CYLINDER_MODE:
        FpuFftTick(CYLINDER6);
        break;
    case FOUR_CYLINDER_MODE:
        FpuFftTick(CYLINDER4);
        break;
    case THREE_CYLINDER_MODE:
        //FpuFftTick(CYLINDER3);
        FpuFftTick_3Cyl(CYLINDER3);
        break;
    case TWO_CYLINDER_MODE:
        FpuFftTick(CYLINDER2);
        break;
    case DEFAULT_STATE:
        FpuFftTick(CYLINDER4);
        break;
    default:
        break;
    }
}

void ButtonSubState2(button_t *button_state)
{
    switch(button_state->subState2)
    {
    case TWO_WHEELER_DEFAULT_STATE:
        Rpm2WheelCalcTask(PULSE_SINGLE);
        break;
    case TWO_WHEELER_SINGLE_PULSE:
        Rpm2WheelCalcTask(PULSE_SINGLE);
        break;
    case TWO_WHEELER_DOUBLE_PULSE:
        Rpm2WheelCalcTask(PULSE_DOUBLE);
        break;
    default:
        break;
    }
}

