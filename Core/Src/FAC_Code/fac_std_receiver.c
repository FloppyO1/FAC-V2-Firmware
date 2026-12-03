/*
 * fac_std_receiver.c
 *
 * This file contains all the functions that manage the standard
 * receiver model. The FAC_app references this file to obtain the
 * values of the various receiver channels. The implementation of
 * signal reading for the various receiver types has been done in
 * separate files.
 *
 * N.B. Each type of receiver must provide the receiver object
 * 		in this file with the values of the various channels.
 *
 *  Created on: Aug 3, 2025
 *      Author: filippo-castellan
 */

#include "main.h"
#include "iwdg.h"

#include "FAC_Code/fac_std_receiver.h"
#include "FAC_Code/fac_app.h"
#include "FAC_Code/fac_settings.h"
#include "FAC_Code/config.h"
#include "FAC_Code/fac_pwm_receiver.h"
#include "FAC_Code/fac_ppm_receiver.h"

Std_receiver receiver;
static uint8_t receiverInitialized = FALSE;	// the boot init already ran, see FAC_std_reciever_init

/* RECEIVER LINK DETECTION, see RECEIVER_SIGNAL_TIMEOUT in config.h */
static volatile uint32_t lastEdgeTick;		// last VALID pulse, see FAC_std_receiver_valid_pulse_check (interrupt context)
static volatile uint8_t isEdgeSeen = FALSE;	// FALSE until the first valid pulse, lastEdgeTick means nothing before it
static uint32_t linkOkSinceTick;			// since when FAC_std_receiver_GET_is_link_ok has been TRUE without a break
static uint8_t isLinkOkSinceValid = FALSE;	// FALSE while the link is down, linkOkSinceTick means nothing then
typedef struct Link_led {
	uint8_t input;				// LINK_DETECT_INPUT_* currently watched, NONE until the first update
	GPIO_PinState level;		// level read on the previous pass
	uint32_t change_tick;		// last time the level changed, or the input was (re)selected
} Link_led;
static Link_led linkLed = { LINK_DETECT_INPUT_NONE, GPIO_PIN_RESET, 0 };

/* STATIC FUNCTION PROTORYPES */
static uint16_t FAC_std_receiver_SET_channel(uint8_t chNumber, uint16_t value);
static void FAC_std_receiver_is_connected(void);
/* FUNCTION DEFINITION */
/**
 * @brief 	check all rx channels, and if at least one is != 0 it means that the receiver has been connected
 * @note	sets the std receiver flag
 */
static void FAC_std_receiver_is_connected(void) {
	/* IMPORTANT NOTE! */
	/* NOTE this can have some problem with some of the receiver outhere */

	/* stay in this loop until some channel are received */
	if (!receiver.connected) {	// I only check if it is not connected yet
		uint8_t receiverConnected = FALSE;
		static uint8_t channelToCheck = 0;
		/* cycle the channel to check inside [1, RECEIVER_CHANNELS_NUMBER], channels are 1 based */
		channelToCheck = (channelToCheck % RECEIVER_CHANNELS_NUMBER) + 1;
		if (FAC_std_receiver_GET_channel(channelToCheck) != 0)
			receiverConnected = TRUE;

		receiver.connected = receiverConnected;
	}
}

/**
 * @brief 		Set a value on the receiver "object" a channel value, keeping it inside the correct range
 * @visibility	Only on this file
 * @note 		This function has directly access to the receiver object
 */
static uint16_t FAC_std_receiver_SET_channel(uint8_t chNumber, uint16_t value) {
	uint16_t v = value;
	if (v > RECEIVER_CHANNEL_RESOLUTION) {	// the domain is 0..RECEIVER_CHANNEL_RESOLUTION: 1001 values, exact centre 500
		v = RECEIVER_CHANNEL_RESOLUTION;
	}
	receiver.channels[chNumber - 1] = v;
	return v;
}

/*
 * @brief	This function calculate the new value applying a deadzone in the center (0) and at the extremes
 * @note 	Center deadzone applied only in case the value is positive and negative. Channel 3 only has exremes deadzone
 * @arg1	Value is the value given by the std reciver [0, RECEIVER_RESOLUTION]
 *
 *               __
 *              /	 <-- high deadzone
 *             /
 *            /
 *           /
 *         --		<-- center deadzone
 *        /
 *       /
 *      /
 *   __/			<-- low deadzone
 *
 */
static int16_t FAC_std_receiver_calculate_dead_zone(uint16_t value,
		uint8_t deadzonePerc, uint8_t chNumber) {
	int16_t temp = (int16_t) value;
	int16_t maxValue = RECEIVER_CHANNEL_RESOLUTION;
	int16_t minValue = -RECEIVER_CHANNEL_RESOLUTION;
	uint16_t deadzoneValue = ((maxValue - minValue) / 100 / 2) * deadzonePerc; // calculate the deadzone using the precentage argument on the full range
	/* keep the value inside the range */
	if (chNumber != 3) { // channel 3 always don't have the return spring, so the offset must be only at the extremes
		temp = map_int32(temp, 0, RECEIVER_CHANNEL_RESOLUTION,
				-RECEIVER_CHANNEL_RESOLUTION, RECEIVER_CHANNEL_RESOLUTION); // change the range of the value
	}

	// keep inside the max e min value
	if (value > maxValue)
		temp = maxValue;
	if (value < minValue)
		temp = minValue;

	// extremes deadzone
	if (temp + (deadzoneValue * 2) >= maxValue)
		temp = maxValue;
	else if (temp - (deadzoneValue * 2) <= minValue)
		temp = minValue;

	else if (temp >= -deadzoneValue && temp <= deadzoneValue)
		temp = 0;	// the value is inside the center deadzone

	/* linearization of the value if it is not in the center */
	else if (temp > 0)	// linearize the top value
		temp = map_int32(temp, 0 + deadzoneValue,
				maxValue - (deadzoneValue * 2), 0, maxValue);
	else if (temp < 0)	// linearize the bottom value
		temp = map_int32(temp, minValue + (deadzoneValue * 2),
				0 - deadzoneValue, minValue, 0);

	if (chNumber != 3) {
		temp = map_int32(temp, -RECEIVER_CHANNEL_RESOLUTION,
		RECEIVER_CHANNEL_RESOLUTION, 0, RECEIVER_CHANNEL_RESOLUTION);
	}

	return temp;
}

/**
 * @brief	get the status of the receiver, connected or not
 * @retval	TRUE if connected, FALSE if not
 */
uint8_t FAC_std_receiver_GET_is_connected(void) {
	FAC_std_receiver_is_connected();
	return receiver.connected;
}

/**
 * @brief	Poll the receiver status led, if one is configured. Call it once per main loop pass
 * @note	Polling is enough: the led blinks at a few Hz and the loop runs at ~1kHz. The blocking
 * 			calls of DISARMED (tones ~100ms, imu calibration ~400ms) only delay the sight of a
 * 			change, they cannot make a blinking led look steady for a whole
 * 			RECEIVER_LINK_LED_STEADY_TIME
 * @note	Selecting an input (at boot or with an apply from the FAC Tool) restarts the steady
 * 			timer: the link reads as lost for RECEIVER_LINK_LED_STEADY_TIME, which DISARMS a
 * 			running robot. Intended: a freshly selected input has not proved anything yet
 */
void FAC_std_receiver_update_link(void) {
	uint32_t now = HAL_GetTick();
	uint8_t input = (uint8_t) FAC_settings_GET_value(
			FAC_SETTINGS_CODE_LINK_DETECT_INPUT);

	if (input == LINK_DETECT_INPUT_NONE || input >= LINK_DETECT_INPUT_LAST) {
		linkLed.input = LINK_DETECT_INPUT_NONE;
	} else {
		uint16_t pin = (input == LINK_DETECT_INPUT_AUX1) ?
				DIGITAL_AUX1_Pin : DIGITAL_AUX2_Pin;	// both on port F
		GPIO_PinState level = HAL_GPIO_ReadPin(GPIOF, pin);

		if (input != linkLed.input) {	// newly selected: nothing observed yet, start from here
			linkLed.input = input;
			linkLed.level = level;
			linkLed.change_tick = now;
		} else if (level != linkLed.level) {	// a change, whichever the direction: polarity free
			linkLed.level = level;
			linkLed.change_tick = now;
		}
	}

	/* how long the link has been up without a break, for FAC_std_receiver_GET_is_link_stable */
	if (!FAC_std_receiver_GET_is_link_ok()) {
		isLinkOkSinceValid = FALSE;
	} else if (!isLinkOkSinceValid) {
		isLinkOkSinceValid = TRUE;
		linkOkSinceTick = now;
	}
}

/**
 * @brief	Record a pulse measured by a receiver backend, if its width is plausible
 * @note	Called from interrupt context (the exti capture callbacks). Only a pulse between
 * 			RECEIVER_VALID_PULSE_MIN_TICKS and RECEIVER_VALID_PULSE_MAX_TICKS proves that the
 * 			receiver is outputting: any edge would do for a working receiver, but a floating pin
 * 			or a connector being plugged in also makes edges, sparse ones, and each of them would
 * 			have made the link look up for RECEIVER_SIGNAL_TIMEOUT (seen on hardware)
 * @param	widthTicks: the pulse width in TIM2 ticks (0.5us)
 */
void FAC_std_receiver_valid_pulse_check(uint32_t widthTicks) {
	if (widthTicks < RECEIVER_VALID_PULSE_MIN_TICKS
			|| widthTicks > RECEIVER_VALID_PULSE_MAX_TICKS)
		return;
	lastEdgeTick = HAL_GetTick();
	isEdgeSeen = TRUE;
}

/**
 * @brief	Whether the link has been up, without a break, for at least RECEIVER_LINK_STABLE_TIME
 * @note	This is the test for ARMING, while FAC_std_receiver_GET_is_link_ok is the one for
 * 			disarming: losing the link must act at once, getting it back must be confirmed first.
 * 			Updated by FAC_std_receiver_update_link, so it is as fresh as the last main loop pass
 * @retval	TRUE if the link is up and stable
 */
uint8_t FAC_std_receiver_GET_is_link_stable(void) {
	return isLinkOkSinceValid
			&& (uint32_t) (HAL_GetTick() - linkOkSinceTick)
					>= RECEIVER_LINK_STABLE_TIME;
}

/**
 * @brief	Whether the receiver is really receiving the transmitter right now
 * @note	Unlike FAC_std_receiver_GET_is_connected (latched TRUE at the first valid channel) this
 * 			one goes back to FALSE, see RECEIVER_SIGNAL_TIMEOUT in config.h for the two tests
 * @retval	TRUE if the link is up
 */
uint8_t FAC_std_receiver_GET_is_link_ok(void) {
	if (!isEdgeSeen)
		return FALSE;
	uint32_t lastEdge = lastEdgeTick;	// read BEFORE now, so that now - lastEdge never underflows
	uint32_t now = HAL_GetTick();
	if ((uint32_t) (now - lastEdge) > RECEIVER_SIGNAL_TIMEOUT)
		return FALSE;	// no pulses at all: receiver off, unplugged or outputs stopped

	if (linkLed.input != LINK_DETECT_INPUT_NONE
			&& (uint32_t) (now - linkLed.change_tick)
					< RECEIVER_LINK_LED_STEADY_TIME)
		return FALSE;	// the status led is blinking (or has just been selected)

	return TRUE;
}

/*
 * @brief calculate the new value of the requested channel
 * @retval return the new channel value if it was correct, otherwise return the old value
 * @IMPORTANT	chNumber is 1 based, an out of range channel returns 0 without touching any receiver object
 */
uint16_t FAC_std_receiver_GET_channel(uint8_t chNumber) {
	if (chNumber < 1 || chNumber > RECEIVER_CHANNELS_NUMBER)
		return 0;	// out of range: avoid any out of bounds read / write on the channels arrays

	switch (receiver.type) {// calculate channel / channels according to the type of receiver in use
	case RECEIVER_TYPE_PWM:
		if (chNumber <= PWM_RECEIVER_CHANNELS_NUMBER)// update the channel only if the channel exist on this rx type (else it returns the channel number stored on std_receiver without update)
			FAC_pwm_receiver_calculate_channel_value(chNumber);	// calculate the value of the channel requested
		break;
	case RECEIVER_TYPE_PPM:
		if (chNumber <= PPM_RECEIVER_CHANNELS_NUMBER)// update the channel only if the channel exist on this rx type (else it returns the channel number stored on std_receiver without update)
			FAC_ppm_receiver_calculate_channels_values();
		break;
	case RECEIVER_TYPE_NRF24:

		break;
	case RECEIVER_TYPE_ELRS:

		break;
	}
	return receiver.channels[chNumber - 1];	// - 1 because the array start from 0 and ands at RECEIVER_CHANNLES_NUMBER-1
}

/**
 * @brief 		Allows the different types of receiver to set the new value of a specific channel
 * @visibility	Everywhere
 * @note		The deadzone is applied here, then the value is clamped and stored
 */
void FAC_std_receiver_new_channel_value(uint8_t chNumber, uint16_t value) {
	uint16_t valueWithDeadzone = FAC_std_receiver_calculate_dead_zone(value,
			FAC_settings_GET_value(
					FAC_SETTINGS_CODE_CHANNELS_DEADZONE_PERCENTAGE), chNumber);
	FAC_std_receiver_SET_channel(chNumber, valueWithDeadzone);
}

/**
 * @brief 		Initialize the std_reciever with all channels to zero, and initialize the correct receiver type
 * @visibility	Everywhere
 * @IMPORTANT	This is DESTRUCTIVE: it throws away the channel values and, through the backend init,
 * 				the capture timestamps too. A channel of 0 is NOT "no signal", it is the stick at its
 * 				full negative travel, because FAC_math_from_range maps 0 to -1000. So a mix reading a
 * 				channel that has just been cleared commands FULL REVERSE, and a special function sends
 * 				a servo to its end stop, until the backend captures a new frame, which takes up to a
 * 				whole rc frame (~20ms). That is what made motors and servos jump on every apply from
 * 				the fac tool, since FAC_app_init_all_modules() re-runs every module init
 * @note		Re-running it with the type unchanged has nothing to reconfigure: the backend is
 * 				already the right one and already feeding the channels, so it is left alone
 */
void FAC_std_reciever_init(uint8_t type) {
	if (receiverInitialized && type == receiver.type)
		return;	// same backend already running, tearing it down would only lose the live channels

	for (int i = 0; i < RECEIVER_CHANNELS_NUMBER; i++) {// initialize all the channels value to zero
		receiver.channels[i] = 0;
	}
	receiver.type = type;
	receiver.connected = FALSE;
	switch (receiver.type) {
	case RECEIVER_TYPE_PWM:
		FAC_pwm_receiver_init();
		break;
	case RECEIVER_TYPE_PPM:
		FAC_ppm_receiver_init();
		break;
	case RECEIVER_TYPE_NRF24:
		// INITIALZE THIS TYPE OF RECEIVER..
		break;
	case RECEIVER_TYPE_ELRS:
		// INITIALZE THIS TYPE OF RECEIVER..
		break;
	}
	receiverInitialized = TRUE;
}

/**
 * @brief 		This function redirect the callback of the HW channle pins to the correct type of receiver function
 * @visibility	Everywhere
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	/* check the edge that triggered the interrupt */
	GPIO_PinState edge;
	switch (GPIO_Pin) {
	case CH4_Pin:	// the only pin with port A
		edge = HAL_GPIO_ReadPin(CH4_GPIO_Port, CH4_Pin);
		break;
	default:	// other pins has port B
		edge = HAL_GPIO_ReadPin(GPIOB, GPIO_Pin);
		break;
	}

	switch (receiver.type) {
	case RECEIVER_TYPE_PWM:
		FAC_pwm_receiver_Callback(edge, GPIO_Pin);
		break;
	case RECEIVER_TYPE_PPM:
		if (GPIO_Pin == CH1_Pin)// only on ch1 arrives ppm signal from FS2A receiver
			FAC_ppm_receiver_Callback(edge);
		break;
		// NOT USED FOR NRF24 AND ELRS BECAUSE THEY USE A SERIA CONNECTION TO COMUNICATE
	}
}
