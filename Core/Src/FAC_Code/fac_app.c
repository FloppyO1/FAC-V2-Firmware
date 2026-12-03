/*
 * fac_app.c
 *
 *  Created on: Jul 31, 2025
 *      Author: filippo-castellan
 */
#include "FAC_Code/fac_app.h"
#include "FAC_Code/config.h"
#include "iwdg.h"

#include "FAC_Code/mixes_functions/fac_mixes.h"
#include "FAC_Code/mixes_functions/fac_functions.h"
#include "FAC_Code/fac_mapper.h"
#include "FAC_Code/fac_adc.h"
#include "FAC_Code/fac_motors.h"
#include "FAC_Code/fac_battery.h"
#include "FAC_Code/fac_std_receiver.h"
#include "FAC_Code/fac_servo.h"
#include "FAC_Code/fac_settings.h"
#include "jingles/fac_jingles.h"
#include "FAC_Code/fac_imu.h"

#ifdef DEBUG_UTILS
#include "FAC_Code/fac_debug_utils.h"

#ifdef CRONOMETER_ENTIRE_FAC_APP
static volatile uint16_t entire_app_execution_time = 0;
#endif

#ifdef CRONOMETER_FAC_APP
/* EXECUTION TIMES OF THE MAIN LOOP BLOCKS, IN MICROSECONDS (0 MEANS OVERFLOW, SEE FAC_debug_utils_crono_stop) */
// they are volatile only to keep the optimizer from removing them: nothing reads them, they are meant
// to be watched from the debugger while the robot is running
static volatile uint16_t com_serial_execution_time = 0;	// USB command handling, it does blocking EEPROM writes
static volatile uint16_t mapper_execution_time = 0;		// mixes + special functions + write to motors and servos
static volatile uint16_t arming_check_execution_time = 0;// settings read + receiver channel read
static volatile uint16_t battery_check_execution_time = 0;// adc readings + float math of the cell voltage
static volatile uint16_t cut_off_check_execution_time = 0;// settings reads + tick comparisons
static volatile uint16_t status_led_execution_time = 0;	// gpio handling of the status led
static volatile uint16_t normal_state_execution_time = 0;// sum of the blocks of FAC_STATE_NORMAL measured above
#endif
#endif

static FAC_App fac_application;
uint8_t newComSerialReceived = FALSE;	// turn true when something is received

// Bookkeeping of the imu calibration run while leaving DISARMED. It is not part of FAC_App because
// nothing outside this file has any business reading it, see FAC_app_arming_calibration_passed
typedef struct FAC_ArmingCalibration {
	uint32_t first_attempt_tick;	// when the current arming request started asking for a calibration
	uint32_t last_attempt_tick;		// when the last attempt ended, for the retry interval
	uint8_t attempts;				// how many attempts of this arming request failed so far
	uint8_t is_running;				// TRUE from the first attempt of an arming request until the request drops
} FAC_ArmingCalibration;

static FAC_ArmingCalibration armingCalibration;

// TRUE while DISARMED only because the receiver link was lost in NORMAL. The re-arm that follows
// the return of the link skips the imu calibration and keeps the offsets and frame measured at the
// last arming: the robot is mid match, possibly moving, and a fresh calibration would cost at least
// one 400ms attempt and, without an arming channel, wait for stillness. Cleared once re-armed, or
// as soon as the link is back with the arming request down (the pilot disarmed on purpose)
static uint8_t isDisarmedByLinkLoss = FALSE;

/* STATIC FUNCTION PROTORYPES */
static void FAC_app_RESET_arming_calibration(void);
static void FAC_app_SIGNAL_arming_calibration_failed(void);
static uint8_t FAC_app_arming_calibration_passed(uint8_t armingCh);

/* STATIC FUNCTION */

/*
 * @brief	Forget everything about the arming request that was in progress
 * @note	Called whenever the request drops and once the board actually arms, so that a
 * 			disarm and re-arm cycle starts from a clean attempt count and a clean timeout origin
 */
static void FAC_app_RESET_arming_calibration(void) {
	armingCalibration.is_running = FALSE;
	armingCalibration.attempts = 0;
}

/*
 * @brief	Tell the pilot the board armed WITHOUT a fresh calibration
 * @note	It has to be unmistakably different from the single short high beep of a success, so it
 * 			is a burst of fast blinks and two long low beeps. Blocking, but it happens once per
 * 			arming at most and the motors are at speed 0 in DISARMED
 */
static void FAC_app_SIGNAL_arming_calibration_failed(void) {
	for (int i = 0; i < FAC_ARMING_CALIBRATION_FAIL_BLINKS * 2; i++) {
		HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
		HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)
		HAL_Delay(FAC_ARMING_CALIBRATION_FAIL_LED_PERIOD / 2);
	}
	FAC_motor_make_noise(FAC_ARMING_CALIBRATION_FAIL_TONE_FREQ,
			FAC_ARMING_CALIBRATION_FAIL_TONE_DURATION);
	FAC_motor_make_noise(FAC_ARMING_CALIBRATION_FAIL_TONE_FREQ,
			FAC_ARMING_CALIBRATION_FAIL_TONE_DURATION);
}

/*
 * @brief		The calibration gate between an arming REQUEST and the actual arming
 * @note		Arming is the right moment to calibrate the imu: the robot is presumed placed in
 * 				the arena and standing still, which is exactly what boot time is not
 * @note		ONE attempt per main loop pass and never a retry loop in here. Each attempt blocks
 * 				for about 400ms, and between two of them the loop has to keep running or usb, the
 * 				receiver capture and the state machine all stop for as long as the robot is moved
 * @note		What happens when the robot will not stand still depends on whether an arming
 * 				channel is configured, because that is what decides who is asking to arm:
 * 				- with a channel, the pilot asked explicitly, so give up after
 * 				  FAC_ARMING_CALIBRATION_ATTEMPTS and arm anyway with the previous offsets. A
 * 				  combat robot that refuses to arm is worse than one with an imprecise offset
 * 				- without a channel the board would otherwise arm the instant the receiver sees the
 * 				  transmitter, possibly still in the hand of its operator, so stillness becomes a
 * 				  real gate and it only gives up after FAC_ARMING_CALIBRATION_STILLNESS_TIMEOUT
 * @note		A board whose imu never came up arms immediately: the imu is non fatal by design
 * @retval		TRUE when the state machine is allowed to leave DISARMED
 */
static uint8_t FAC_app_arming_calibration_passed(uint8_t armingCh) {
	uint32_t now = HAL_GetTick();

	if (FAC_IMU_GET_status() == HAL_ERROR) {
		return TRUE;	// no imu on this board, arming must not depend on one
	}

	if (!armingCalibration.is_running) {
		armingCalibration.is_running = TRUE;
		armingCalibration.attempts = 0;
		armingCalibration.first_attempt_tick = now;
		armingCalibration.last_attempt_tick = now - FAC_ARMING_CALIBRATION_RETRY_PERIOD;	// let the first attempt run at once
	}

	if ((uint32_t) (now - armingCalibration.last_attempt_tick)
			< FAC_ARMING_CALIBRATION_RETRY_PERIOD) {
		return FALSE;	// too soon, let the loop breathe between two blocking attempts
	}

	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);	// led solid on for the whole attempt
	uint8_t passed = FAC_IMU_calibrate();			// blocks ~400ms, refreshes the watchdog itself
	armingCalibration.last_attempt_tick = HAL_GetTick();

	if (passed) {
		FAC_motor_make_noise(FAC_ARMING_CALIBRATION_OK_TONE_FREQ,
				FAC_ARMING_CALIBRATION_OK_TONE_DURATION);
		return TRUE;
	}

	armingCalibration.attempts++;
	if (armingCh != 0) {
		if (armingCalibration.attempts >= FAC_ARMING_CALIBRATION_ATTEMPTS) {
			FAC_app_SIGNAL_arming_calibration_failed();
			return TRUE;
		}
	} else if ((uint32_t) (HAL_GetTick() - armingCalibration.first_attempt_tick)
			>= FAC_ARMING_CALIBRATION_STILLNESS_TIMEOUT) {
		FAC_app_SIGNAL_arming_calibration_failed();
		return TRUE;
	}

	return FALSE;
}

static void FAC_app_SET_current_state(uint8_t current_state) {
	if (current_state < FAC_STATE_LAST)
		fac_application.current_state = current_state;
}

uint8_t FAC_app_GET_current_state(void) {
	return fac_application.current_state;
}

static void FAC_app_SET_is_low_battery(uint8_t is_low_battery) {
	fac_application.is_low_battery = is_low_battery;
}

static uint8_t FAC_app_GET_is_low_battery(void) {
	return fac_application.is_low_battery;
}

static void FAC_app_SET_battery_type(uint8_t battery_type) {
	fac_application.battery_type = battery_type;
}

uint8_t FAC_app_GET_battery_type(void) {
	return fac_application.battery_type;
}
/* FUNCTION DEFINITION */
void FAC_app_main_loop(void) {	// one cycle every ~1ms
#ifdef CRONOMETER_ENTIRE_FAC_APP
	FAC_debug_utils_crono_start();
#endif

//	HAL_GPIO_TogglePin(DIGITAL_AUX1_GPIO_Port, DIGITAL_AUX1_Pin);	// used to see the time of execution
	if (newComSerialReceived) {
		// understand the command received and do what you have to do
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		FAC_settings_command_response();
#ifdef CRONOMETER_FAC_APP
		// a save command writes the eeprom, 10ms per byte, so here the cronometer overflows and returns 0
		com_serial_execution_time = FAC_debug_utils_crono_stop();
#endif

		newComSerialReceived = FALSE;
	}

	HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)
#ifndef IM_TESTING_FAC_TOOL
	FAC_std_receiver_update_link();	// poll the receiver status led, every pass whatever the state

	/* MAIN FUNCTIONS OF THE APP - STATES OF OPERATION */
	switch (FAC_app_GET_current_state()) {
	case FAC_STATE_DISARMED: {
		/* DISABLE ALL DEVICES (MOTORS AND SERVOS) */
		for (int i = 1; i < MOTORS_NUMBER + 1; i++) {
			FAC_motor_set_speed_direction(i, FORWARD, 0);
		}
		for (int i = 1; i < SERVOS_NUMBER + 1; i++) {
			FAC_servo_disable(i);
		}

		/* CHECK ARMING CHANNEL IF USED */
		/* THE FAC CAN BE ARMED ONLY IF THE RECEIVER IS CONNECTED TO THE REMOTE */
		// the receiver is connected to the remote means that at least one channel have a non zero value
		// usually receivers don't outputs signals if they are not connected to the remote once
		// the arming REQUEST and the arming DECISION are two different things: the request is what
		// the pilot asked for, the decision also needs the imu calibration gate below to let go
		uint8_t armingCh = FAC_settings_GET_value(
				FAC_SETTINGS_CODE_ARMING_CHANNEL);
		uint8_t armingRequested = FALSE;
		if (armingCh != 0) {
			uint16_t armingValue = FAC_std_receiver_GET_channel(armingCh);
			armingRequested = (armingValue
					>= (RECEIVER_CHANNEL_RESOLUTION / 100) * ARMING_THRESHOLD);// value above the threschold
		} else {
			armingRequested = TRUE;	// always requested if no arming channel active
		}

		static uint32_t timerTone = 0;
		static uint32_t timerStatusLed = 0;
		uint32_t beforeArming = HAL_GetTick();

		// a lost link blocks the arming like a missing receiver does: it is how the board gets
		// DISARMED by a failsafe-less receiver, and it must not re-arm until the link is back AND
		// has stayed back for RECEIVER_LINK_STABLE_TIME (NORMAL disarms on the instantaneous test)
		uint8_t linkOk = FAC_std_receiver_GET_is_link_stable();
		if (FAC_std_receiver_GET_is_connected() && linkOk && armingRequested) {
			// back from a link loss: re-arm at once with the previous calibration, see isDisarmedByLinkLoss
			if (isDisarmedByLinkLoss || FAC_app_arming_calibration_passed(armingCh)) {
				FAC_app_SET_current_state(FAC_STATE_NORMAL);
				FAC_app_RESET_arming_calibration();	// so that a later disarm and re-arm starts clean
				isDisarmedByLinkLoss = FALSE;
			}
		} else {
			FAC_app_RESET_arming_calibration();	// the request dropped, forget the attempts made for it
			if (linkOk && !armingRequested)
				isDisarmedByLinkLoss = FALSE;	// link back but switch down: an ordinary disarm from now on
		}

		/* THE TWO TIMERS BELOW MUST NOT DOGPILE ON A CALIBRATION ATTEMPT */
		// an attempt blocks for about 400ms, which is longer than both periods, so both would fire
		// the instant it returns: the disarmed beep would step right on the beep the calibration
		// just played and the led would toggle away from what the attempt left. Harmless for the
		// hardware, but it makes the feedback unreadable, so the timers are pushed forward instead
		if ((uint32_t) (HAL_GetTick() - beforeArming) > DISARMED_TONE_PERIOD / 2) {
			timerTone = HAL_GetTick();
			timerStatusLed = HAL_GetTick();
		}

		/* DISARMED TONE */
		if (HAL_GetTick() - timerTone > DISARMED_TONE_PERIOD / 2) {
			timerTone = HAL_GetTick();
			FAC_motor_make_noise(750, DISARMED_TONE_DURATION);
		}

		/* STATUS LED BLINK */
		if (!linkOk) {
			// no link: one short flash per period, distinct from the even blink of a plain DISARMED
			HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
					(HAL_GetTick() % NO_LINK_LED_PERIOD) < NO_LINK_LED_ON_TIME);
		} else if (HAL_GetTick() - timerStatusLed > DISARMED_LED_PERIOD / 2) {
			timerStatusLed = HAL_GetTick();
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
		}

		break;
	}
	case FAC_STATE_NORMAL: {
		/* RECEIVER LINK LOST: DISARM BEFORE DRIVING ANYTHING ON THIS PASS */
		// a receiver without failsafe keeps its outputs at the last position, so without this the
		// robot would keep going with the last command. DISARMED zeroes motors and servos on the
		// next pass (~1ms) and re-arms once the link is back, without a new imu calibration
		if (!FAC_std_receiver_GET_is_link_ok()) {
			FAC_app_SET_current_state(FAC_STATE_DISARMED);
			isDisarmedByLinkLoss = TRUE;
			break;
		}


		/* UPDATE THE MAPPED MOTORS AND SERVOS */
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		FAC_mapper_apply_to_devices();
#ifdef CRONOMETER_FAC_APP
		mapper_execution_time = FAC_debug_utils_crono_stop();
#endif

		/* CHECK ARMING CHANNEL IF USED */
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		uint8_t armingCh = FAC_settings_GET_value(
				FAC_SETTINGS_CODE_ARMING_CHANNEL);
		if (armingCh != 0) {
			uint16_t armingValue = FAC_std_receiver_GET_channel(armingCh);
			if (armingValue
					<= (RECEIVER_CHANNEL_RESOLUTION / 100) * ARMING_THRESHOLD) {// value above the threschold
				FAC_app_SET_current_state(FAC_STATE_DISARMED);
			}
		}
#ifdef CRONOMETER_FAC_APP
		// the receiver channel is recalculated here only if the mapper did not already ask for it
		arming_check_execution_time = FAC_debug_utils_crono_stop();
#endif

		/* LOW BATTERY DETECTOR */
		/* both thresholds (low battery and cut off) are per cell values, so they are compared against Vcell */
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		uint16_t vcell = FAC_battery_GET_cell_voltage();
		uint8_t batteryType = FAC_app_GET_battery_type();

		if (batteryType != BATTERY_TYPE_NONE
				&& batteryType != BATTERY_TYPE_USB) {// a known battery must be connected at the startup
			if (vcell
					< FAC_settings_GET_value(
							FAC_SETTINGS_CODE_LOW_BATTERY_VOLTAGE_MV))// if the cell voltage is below the low battery thershold
				FAC_app_SET_is_low_battery(TRUE);
		}
#ifdef CRONOMETER_FAC_APP
		// FAC_battery_GET_cell_voltage averages 5 adc readings with float math on a mcu without fpu,
		// and it is called on every loop even if the battery cannot change that fast
		battery_check_execution_time = FAC_debug_utils_crono_stop();
#endif

		/* CUT OFF DETECTION */
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		static uint32_t timerCutOff = 0;
		uint16_t cutOffThreshold = FAC_settings_GET_value(
				FAC_SETTINGS_CODE_CUTOFF_VOLTAGE_MV);
		if (cutOffThreshold == 0 || batteryType == BATTERY_TYPE_USB) {
			timerCutOff = HAL_GetTick();// cut off disabled by the user (0mV), or USB powered: there is no pack to protect
		} else if (batteryType != BATTERY_TYPE_NONE
				&& vcell > cutOffThreshold) {
			timerCutOff = HAL_GetTick();// if the cell voltage is grater than the cutoff threshold the timer will be resetted (battery level is ok)
		}
		/* an unrecognized pack (BATTERY_TYPE_NONE) never resets the timer: its cell count is unknown
		 * so the cells cannot be protected, the board is sent to CUTOFF on purpose */
		if (HAL_GetTick() - timerCutOff
				> FAC_settings_GET_value(
						FAC_SETTINGS_CODE_CUTOFF_DETECTION_TIME) * 1000) {
			FAC_app_SET_current_state(FAC_STATE_CUTOFF);
		}
#ifdef CRONOMETER_FAC_APP
		cut_off_check_execution_time = FAC_debug_utils_crono_stop();
#endif

		/* STATUS LED */
#ifdef CRONOMETER_FAC_APP
		FAC_debug_utils_crono_start();
#endif
		static uint32_t timerLowBattery = 0;
		if (FAC_app_GET_is_low_battery()) {
			if (HAL_GetTick() - timerLowBattery > LOW_BATTERY_LED_PERIOD / 2) {
				timerLowBattery = HAL_GetTick();
				HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			}
		} else {
			HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);// if no low battery detected the led will be always on
		}
#ifdef CRONOMETER_FAC_APP
		status_led_execution_time = FAC_debug_utils_crono_stop();

		/* the cronometer has a single counter, so the whole state cannot be measured while its blocks
		 * are, the total is the sum of the parts (the start/stop overhead is counted in every part) */
		normal_state_execution_time = mapper_execution_time
				+ arming_check_execution_time + battery_check_execution_time
				+ cut_off_check_execution_time + status_led_execution_time;
#endif

		break;
	}
	case FAC_STATE_CUTOFF: {
		/* TURN OFF EVERYTHING (servos & motors)*/
		for (int i = 1; i < MOTORS_NUMBER + 1; i++) {
			FAC_motor_set_speed_direction(i, FORWARD, 0);
		}
		for (int i = 1; i < SERVOS_NUMBER + 1; i++) {
			FAC_servo_disable(i);
		}

		/* STATUS LED BLINK */
		static uint32_t timerStatusLed = 0;
		if (HAL_GetTick() - timerStatusLed > CUT_OFF_LED_PERIOD / 2) {
			timerStatusLed = HAL_GetTick();
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
		}
		/* CUT-OFF TONE */
		static uint32_t timerTone = 0;
		if (HAL_GetTick() - timerTone > CUT_OFF_TONE_PERIOD / 2) {
			timerTone = HAL_GetTick();
			FAC_motor_make_noise(750, CUT_OFFTONE_DURATION);
		}
		break;
	}
	}

#endif
	/* ONE SECOND FUNCTION */
	static uint32_t time = 0;
	if (HAL_GetTick() - time >= 1000) {
		time = HAL_GetTick();
		/* WRITE HERE YOUR CODE */
#ifdef IM_TESTING_FAC_TOOL
		HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
#else
		if (FAC_app_GET_current_state() == FAC_STATE_NORMAL
				&& !FAC_app_GET_is_low_battery()) {
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
		}
#endif
	}
#ifdef CRONOMETER_ENTIRE_FAC_APP
	// a save command writes the eeprom, 10ms per byte, so here the cronometer overflows and returns 0
	entire_app_execution_time = FAC_debug_utils_crono_stop();
#endif
}

/*
 * @brief	Initialize all modules and load from eeprom all the settings
 *
 */
void FAC_app_init(void) {
	HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)
	HAL_Delay(300);
	HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)

#ifdef FUNCTION_CLONOMETER
	FAC_debug_utils_crono_init();// not under CRONOMETER_FAC_APP, every measurement point needs it
#endif

	FAC_adc_Init();
	FAC_battery_init();

	FAC_settings_init(FIRMWARE_VERSION_TAG);/// first load all settings than initialize all modules

	/* INERTIAL MESUREMENT UNIT INIT */
	/* IDENTIFY AND CONFIGURE THE SENSOR ONLY, THE CALIBRATION BELONGS TO THE ARMING */
	// at power up the robot may still be in the hand of its operator, and gyro offsets measured on
	// a moving body stay wrong for the whole run, see FAC_app_arming_calibration_passed
	for (int i = 0; i < 100; i++) {	// wait for 1000ms (stabilization of the supply voltage)
		HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)
		HAL_Delay(10);
	}
	FAC_IMU_init();
	HAL_IWDG_Refresh(&hiwdg);// refresh the watchdog	(~400ms) NEXT TWO ARE A BIT LONG TO EXECUTE
	FAC_IMU_init_accelerometer();
	FAC_IMU_init_gyroscope();
	if (FAC_IMU_GET_status() != HAL_OK) {
		for (int i = 0; i < 20; i++) {	// the imu is non fatal, the firmware keeps going without it
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_IWDG_Refresh(&hiwdg);	// refresh the watchdog	(~400ms)
			HAL_Delay(200);
		}
	}

	/* INIT SETTING RELATED MODULES */
	FAC_app_init_all_modules();

	/* INITIALIZE APP STRUCT */
	FAC_app_RESET_arming_calibration();
	fac_application.is_low_battery = FALSE;
	FAC_app_SET_current_state(FAC_STATE_DISARMED);
	FAC_app_SET_battery_type(FAC_battery_GET_type(FAC_battery_GET_voltage()));

	/* INIT END */
//	FAC_jingle_Tequila();
//	FAC_jingle_Tequila_long();
//	FAC_jingle_neverGiveYouUp();
	FAC_jingle_simple_scale();
}

/*
 * @brief	Initialize all modules dependent to setting values
 * @note	EEPROM is not initialized
 *
 */
void FAC_app_init_all_modules(void) {
	FAC_battery_SET_calibration_offset(
			FAC_settings_GET_value(FAC_SETTINGS_CODE_BATTERY_CALIBRATION));
	FAC_motor_init();
#ifndef	IM_TESTING_FAC_TOOL
	FAC_std_reciever_init(
			FAC_settings_GET_value(FAC_SETTINGS_CODE_RECEIVER_TYPE));// must be changed in base of settings
#endif
	FAC_servo_init();
	FAC_mixes_init();
	FAC_functions_init();
}

/**
 * @brief 		change the range of a variable from one to another
 * @note		The intermediate product is calculated on 32 bit. Cortex-M0 has no divider at all,
 * 				so every division is a library routine, and the 64 bit one is far longer than the
 * 				32 bit one. All the values handled by the firmware (channel counts, speeds, servo
 * 				positions) stay well below the limit: the widest product in use is about 4*10^6
 * @note		x is clamped inside [in_min, in_max], so the result never leaves the output range,
 * 				the same way map_float already behaved
 * @IMPORTANT	Keep (x - in_min) * (out_max - out_min) below 2^32 or the result wraps around
 * @retval 		return the value in the new range
 */
uint32_t map_uint32(uint32_t x, uint32_t in_min, uint32_t in_max,
		uint32_t out_min, uint32_t out_max) {
	if (in_max == in_min)
		return out_min;	// empty input range, there is nothing to divide by
	if (x > in_max)
		x = in_max;
	if (x < in_min)
		x = in_min;	// on unsigned math an x below in_min would underflow (x - in_min) to a huge value
	return (((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min);
}

/**
 * @brief 		change the range of a variable from one to another
 * @note		The intermediate product is calculated on 32 bit, see map_uint32 for the reason
 * @note		x is clamped inside [in_min, in_max], so the result never leaves the output range,
 * 				the same way map_float already behaved
 * @IMPORTANT	Keep (x - in_min) * (out_max - out_min) inside the int32_t range or the result overflows
 * @retval 		return the value in the new range
 */
int32_t map_int32(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min,
		int32_t out_max) {
	if (in_max == in_min)
		return out_min;	// empty input range, there is nothing to divide by
	if (x > in_max)
		x = in_max;
	if (x < in_min)
		x = in_min;	// keep the result inside [out_min, out_max] instead of extrapolating below it
	return (((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min);
}

/**
 * @brief 		change the range of a variable from one to another
 * @retval 		return the value in the new range
 */
float map_float(float x, float in_min, float in_max, float out_min,
		float out_max) {
	// Limita il valore di input 'x' per assicurarti che rimanga all'interno del suo intervallo
	if (x > in_max)
		x = in_max;

	if (x < in_min)
		x = in_min;

	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
