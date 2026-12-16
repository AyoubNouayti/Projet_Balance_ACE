#include "sw.h"
#include "stm32f4xx_hal_gpio.h"

// SW_UP     --> PA4
// SW_DOWN   --> PB0
// SW_CENTER --> PB5
// SW_RIGHT  --> PC0
// SW_LEFT   --> PC1
//====================================================================
uint32_t sw_right_raw(void)
{
	return 0; // A COMPLETER
}
//====================================================================
uint32_t sw_left_raw(void)
{
	return 0; // A COMPLETER);
}
//====================================================================
uint32_t sw_center_raw(void)
{
	return 0; // A COMPLETER
}
//====================================================================
uint32_t sw_up_raw(void)
{
	return 0; // A COMPLETER
}
//====================================================================
uint32_t sw_down_raw(void)
{
	return 0; // A COMPLETER
}
//====================================================================
//{CENTER, DOWN, UP, LEFT, RIGHT}
uint32_t sw_input_raw(void)
{
	return 0; // A COMPLETER
}
//====================================================================

//====================================================================
uint32_t sw_right_debounce(void)
{
    static uint16_t btn_state = 0;
    btn_state = (btn_state<<1) | (sw_right_raw() & 0x3FFF);
    if (btn_state == 0x1FFF) return 1;
    return 0;
}
//====================================================================
uint32_t sw_left_debounce(void)
{
    static uint16_t btn_state = 0;
    btn_state = (btn_state<<1) | (sw_left_raw() & 0x3FFF);
    if (btn_state == 0x1FFF) return 1;
    return 0;
}
//====================================================================
uint32_t sw_up_debounce(void)
{
	static uint16_t btn_state = 0;
	btn_state = (btn_state<<1) | (sw_up_raw() & 0x3FFF);
	if (btn_state == 0x1FFF) return 1;
	return 0;
}
//====================================================================
uint32_t sw_down_debounce(void)
{
	static uint16_t btn_state = 0;
	btn_state = (btn_state<<1) | (sw_down_raw() & 0x3FFF);
	if (btn_state == 0x1FFF) return 1;
	return 0;
}
//====================================================================
uint32_t sw_center_debounce(void)
{
	static uint16_t btn_state = 0;
	btn_state = (btn_state<<1) | (sw_center_raw() & 0x3FFF);
	if (btn_state == 0x1FFF) return 1;
	return 0;
}
//====================================================================








