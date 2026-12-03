/*
 * fac_std_receiver.h
 *
 *  Created on: Aug 3, 2025
 *      Author: filippo-castellan
 */

#ifndef INC_FAC_CODE_FAC_STD_RECEIVER_H_
#define INC_FAC_CODE_FAC_STD_RECEIVER_H_

#include "stm32f0xx_hal.h"
#include "FAC_Code/config.h"

#define MAX_TIM2_TEORETICAL_CHANNEL_COUNT 4000	// one tick every 0.5us, so 2ms = 2000 ticks

// widths of a pulse (pwm) or channel slot (ppm) that count as a working receiver, in TIM2 ticks:
// 0.8ms to 2.2ms, a margin around the 1ms..2ms of a standard rc signal (see FAC_std_receiver_valid_pulse_check)
#define RECEIVER_VALID_PULSE_MIN_TICKS 1600
#define RECEIVER_VALID_PULSE_MAX_TICKS (MAX_TIM2_TEORETICAL_CHANNEL_COUNT + (MAX_TIM2_TEORETICAL_CHANNEL_COUNT / 100) * 10)

typedef struct Std_receiver {
		uint16_t channels[RECEIVER_CHANNELS_NUMBER];		// real 0-max channels values
		uint8_t type;	// follow the type enum, indicate witch type of receiver was initialized
		uint8_t connected;	// this became true if the receiver is connected.
} Std_receiver;

enum RECEIVER_TYPE{
	RECEIVER_TYPE_PWM,
	RECEIVER_TYPE_PPM,
	RECEIVER_TYPE_NRF24,
	RECEIVER_TYPE_ELRS,
	RECEIVER_TYPE_LAST
};

// values of FAC_SETTINGS_CODE_LINK_DETECT_INPUT, FAC Tool ABI: never renumber
enum LINK_DETECT_INPUT{
	LINK_DETECT_INPUT_NONE,	// only the pulse timeout decides
	LINK_DETECT_INPUT_AUX1,	// receiver status led on DIGITAL_AUX1 (PF0)
	LINK_DETECT_INPUT_AUX2,	// receiver status led on DIGITAL_AUX2 (PF1)
	LINK_DETECT_INPUT_LAST
};

enum EDGE{
	FALLING,	// 0 falling correspond to GPIO_PIN_RESET
	RISING		// 1 rising correspond to GPIO_PIN_SET
};

uint16_t FAC_std_receiver_GET_channel (uint8_t chNumber);
void FAC_std_receiver_new_channel_value(uint8_t chNumber, uint16_t value);
void FAC_std_reciever_init(uint8_t type);
uint8_t FAC_std_receiver_GET_is_connected(void);
void FAC_std_receiver_update_link(void);
uint8_t FAC_std_receiver_GET_is_link_ok(void);
uint8_t FAC_std_receiver_GET_is_link_stable(void);
void FAC_std_receiver_valid_pulse_check(uint32_t widthTicks);


#endif /* INC_FAC_CODE_FAC_STD_RECEIVER_H_ */
