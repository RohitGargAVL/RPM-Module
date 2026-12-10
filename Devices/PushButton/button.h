/*
 * button.h
 *
 *  Created on: 13-Mar-2024
 *      Author: akshay.mehrotra
 */

#ifndef DEVICES_PUSHBUTTON_BUTTON_H_
#define DEVICES_PUSHBUTTON_BUTTON_H_

#include "F2806x_Device.h"     // F2806x Headerfile Include File
#include "F2806x_Examples.h"   // F2806x Examples Include File
#include "stdbool.h"

#define  SHORT_PRESS_800ms 800
#define  LONG_PRESS_1000ms 1000
#define  DEBOUNCE_PRESS_100ms 100
#define  CYLINDER6 6
#define  CYLINDER4 4
#define  CYLINDER3 3
#define  CYLINDER2 2
#define  CYLINDER1 1
#define  PULSE_SINGLE   1
#define  PULSE_DOUBLE   2



typedef enum button_states{
    TWO_WHEELER_MODE,
    FOUR_WHEELER_MODE,
    NO_STATE
}button_states_e;

typedef enum button_subtates2{
    TWO_WHEELER_DEFAULT_STATE,
    TWO_WHEELER_SINGLE_PULSE,
    TWO_WHEELER_DOUBLE_PULSE,
}button_subState2_e;

typedef enum button_substates{
    DEFAULT_STATE,
    FOUR_CYLINDER_MODE,
    THREE_CYLINDER_MODE,
    TWO_CYLINDER_MODE,
    SIX_CYLINDER_MODE
}button_subStates_e;

typedef enum buttonPressDuration{
    short_press,
    long_press,
    no_press
}button_buttonPressDuration_e;

typedef struct button_s
{
    bool is_pressed;
    bool is_longPress;
    Uint8 longPress_Count;
    Uint16 shortPress_Count;
    Uint32 tick_ms;
    button_buttonPressDuration_e buttonPressDur;
    button_states_e state;
    button_subStates_e subState;
    button_subState2_e subState2;
}button_t;

void InitGpioButton();
void InitButton(button_t *button_state);
void ButtonStateTickDisplay();
void ButtonPressStateMachine(button_t *button_state);
void ButtonSubState(button_t *button_state);
#endif /* DEVICES_PUSHBUTTON_BUTTON_H_ */
