/*
 * fac_settings.c
 *
 *  Created on: Aug 8, 2025
 *      Author: filippo-castellan
 */

#include "FAC_Code/fac_settings.h"
#include "FAC_Code/fac_boot.h"
#include "usbd_cdc_if.h"
#include "iwdg.h"

#include "FAC_Code/fac_eeprom.h"
#include "FAC_Code/fac_std_receiver.h"
#include "FAC_Code/mixes_functions/fac_mixes.h"
#include "FAC_Code/config.h"
#include "FAC_Code/fac_app.h"
#include "FAC_Code/fac_imu.h"
#include "FAC_Code/fac_battery.h"

#ifdef IM_TESTING_FAC_TOOL
#include "FAC_Code/fac_ppm_receiver.h"
#endif

uint8_t comSerialBuffer[64];		// buffer for received data from serial com

// @formatter:off
static Setting settings[FAC_SETTINGS_CODE_LAST] = {	// insert every single setting default values
/* { <NAME> , <VALUE> , <MIN> , <MAX> },
 * {SETTINGS_CODE_1, 10, 0, 100},
 * {SETTINGS_CODE_2, 6, 0, 50},
 * {SETTINGS_CODE_3, 5, 0, 250}freq
 */
/* MOTORS */
	{ FAC_SETTINGS_CODE_M1_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_M2_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_M3_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_M1_BRAKE_EN, TRUE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_M2_BRAKE_EN, TRUE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_M3_BRAKE_EN, TRUE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MOTORS_FREQ, 500, 100, 10000 },			// min freq = 100 Hz, max freq = 10kHz
	/* SERVO */
	{ FAC_SETTINGS_CODE_S1_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_S2_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_S1_MIN_US_VALUE, 1000, 100, 1499 },			// min milliseconds value = 100us, max 1499us
	{ FAC_SETTINGS_CODE_S2_MIN_US_VALUE, 1000, 100, 1499 },
	{ FAC_SETTINGS_CODE_S1_MAX_US_VALUE, 2000, 1501, 2900 },		// min milliseconds value = 100us, max 1499us
	{ FAC_SETTINGS_CODE_S2_MAX_US_VALUE, 2000, 1501, 2900 },
	{ FAC_SETTINGS_CODE_SERVOS_FREQ, 50, 20, 300 },					// 20Hz min, 300 Hz max
	/* BATTERY */
	{ FAC_SETTINGS_CODE_LOW_BATTERY_VOLTAGE_MV, 3700, 2800, 4000 },	// min low battery 2800mV, max 4000mV
	{ FAC_SETTINGS_CODE_CUTOFF_VOLTAGE_MV, 3400, 0, 3500 },			// min cutoff 0mV (disabled), max 3500mV
	{ FAC_SETTINGS_CODE_CUTOFF_DETECTION_TIME, 10, 0, 30 },			// min cutoff detection time 0s (trigger instantaneously), max 30 seconds (trigger only if battery voltage stay below cutoff voltage for 30s)
	/* RECEIVER */
	{ FAC_SETTINGS_CODE_RECEIVER_TYPE, RECEIVER_TYPE_PWM, RECEIVER_TYPE_PWM, RECEIVER_TYPE_LAST-1 },
	{ FAC_SETTINGS_CODE_CHANNELS_DEADZONE_PERCENTAGE, 2, 0, 50 },	// expressed in percentage of the max receiver resolution
	{ FAC_SETTINGS_CODE_ARMING_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	/* MIXES */
	{ FAC_SETTINGS_CODE_ACTIVE_MIX, FAC_MIX_SIMPLE_TANK, 0, FAC_MIX_LAST-1 },
	{ FAC_SETTINGS_CODE_MIX_INPUT1_CHANNEL, 2, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT2_CHANNEL, 1, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT3_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT4_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT5_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT6_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_MIX_INPUT1_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_INPUT2_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_INPUT3_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_INPUT4_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_INPUT5_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_INPUT6_REVERSED, FALSE, FALSE, TRUE },
	{ FAC_SETTINGS_CODE_MIX_PARAM1, 0, 0, UINT16_MAX },	// saved as int16_t so with sign, full range like the battery calibration
	{ FAC_SETTINGS_CODE_MIX_PARAM2, 0, 0, UINT16_MAX },
	{ FAC_SETTINGS_CODE_MIX_PARAM3, 0, 0, UINT16_MAX },
	{ FAC_SETTINGS_CODE_MIX_PARAM4, 0, 0, UINT16_MAX },
	/* SPECIAL FUNCTIONS */
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION0_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },	// 0 means function disabled
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION1_INPUT_CHANNEL, 3, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION2_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION3_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION4_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION5_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION6_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION7_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION8_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION9_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION10_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION11_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION12_INPUT_CHANNEL, 3, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION13_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION14_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION15_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION16_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION17_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION18_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	{ FAC_SETTINGS_CODE_SPECIAL_FUNCTION19_INPUT_CHANNEL, 0, 0, RECEIVER_CHANNELS_NUMBER },
	/* MAPPER */
	/*
	 * Remember: 100 is mix prefix, 200 is spec. funct. prefix
	 * (ex: FAC_SETTINGS_CODE_MAPPER_M1 = 100+1 means that motor1
	 *  will have the value of the second (100+0 is the first)
	 *  output of the mix active)
	 */
	{ FAC_SETTINGS_CODE_MAPPER_M1, 100+0, 0, 200+19 },		// min is 100+0 output 0 of mix active, max is 200+19 output of the tenth special function
	{ FAC_SETTINGS_CODE_MAPPER_M2, 100+1, 0, 200+19 },		// 0 means it is not used
	{ FAC_SETTINGS_CODE_MAPPER_M3, 0, 0, 200+19 },
	{ FAC_SETTINGS_CODE_MAPPER_S1, 0, 0, 200+19 },
	{ FAC_SETTINGS_CODE_MAPPER_S2, 200+0, 0, 200+19 },

	/* FIRMWARE VERSION */
	{ FAC_SETTINGS_CODE_FIRMWARE_VERSION, FIRMWARE_VERSION_VALUE, 0, UINT16_MAX},	// 20513 -> 2.05.13 <major>,<minor>,<patch>

	/* BATTERY CALIBRATION */
	{ FAC_SETTINGS_CODE_BATTERY_CALIBRATION, 0, 0, UINT16_MAX},	// this is saved as int16_t so with sign

	/* RECEIVER LINK DETECTION */
	{ FAC_SETTINGS_CODE_LINK_DETECT_INPUT, LINK_DETECT_INPUT_NONE, 0, LINK_DETECT_INPUT_LAST - 1 }
};
// @formatter:on

/* STATIC FUNCTION PROTORYPES */
static void FAC_settings_LOAD_ALL_from_eeprom(void);
static void FAC_settings_STORE_ALL_to_eeprom(void);
static void FAC_settings_SET_value(uint8_t code, uint16_t value);

/* FUNCTION DEFINITION */
/* ----------------------PRIVATE FUNCTIONS---------------------- */
/*
 * @brief	Store a value into the settings array, clamped to the range of that setting
 * @note	The code can come from the usb command, where it is not validated, so it is checked here
 */
static void FAC_settings_SET_value(uint8_t code, uint16_t value) {
	if (code >= FAC_SETTINGS_CODE_LAST)
		return;	// unknown setting code: ignore it instead of writing outside the settings array

	uint16_t v = value;
	/* check if value is inside the range */
	if (v < settings[code].min_value)
		v = settings[code].min_value;
	if (v > settings[code].max_value)
		v = settings[code].max_value;
	/* store to the settings array */
	settings[code].value = v;
}

/*
 * @biref	Load all settings form the eeprom
 * @note	Load directly to settings array
 */
static void FAC_settings_LOAD_ALL_from_eeprom(void) {
	for (int i = 0; i < FAC_SETTINGS_CODE_LAST; i++) {
		FAC_settings_SET_value(i, FAC_eeprom_read_value(i));
	}
}

/*
 * @biref	Store all settings to the eeprom
 * @note	Store the settings of the settings array
 */
static void FAC_settings_STORE_ALL_to_eeprom(void) {
	for (int i = 0; i < FAC_SETTINGS_CODE_LAST; i++) {
		FAC_eeprom_store_value(i, FAC_settings_GET_value(i));
	}
}

/*
 * @brief		Align the firmware version setting to the version of the firmware that is running
 * @IMPORTANT	The settings array has to be updated too, not only the eeprom: the array is what the
 * 				fac tool reads back (FAC_settings_USB_SEND_setting_value), so writing the eeprom
 * 				alone would keep answering with the version loaded at boot, one version behind
 * @note		Must run AFTER the eeprom load/store of FAC_settings_init, otherwise the value it
 * 				writes is overwritten by the load (or by the defaults store on a version bump)
 */
static void FAC_settings_STORE_new_firmware_version(uint16_t newVersion) {
	uint16_t currentVersion = FAC_settings_GET_value(
			FAC_SETTINGS_CODE_FIRMWARE_VERSION);
	if (newVersion != currentVersion) {
		FAC_settings_SET_value(FAC_SETTINGS_CODE_FIRMWARE_VERSION, newVersion);
		FAC_eeprom_store_value(FAC_SETTINGS_CODE_FIRMWARE_VERSION, newVersion);
	}
}

/**
 * @brief		Convert a uint16 into its two byte stored on a uint8_t array (second argoment)
 * @note		MSB first (big endian)
 * @ATTENCTION	arm use little endian
 */
static void FAC_settings_uint16_to_bytes(uint16_t value, uint8_t *array) {
	array[1] = (uint8_t) (value & 0xFF);        // LSB
	array[0] = (uint8_t) ((value >> 8) & 0xFF); // MSB
}

/**
 * @brief		Convert a uint8 array into the corrisponding uint16_t
 * @retval		Uint16_t converted form the byte array
 * @note		MSB first (big endian), so it is the exact inverse of FAC_settings_uint16_to_bytes
 * @ATTENCTION	arm use little endian
 */
static uint16_t FAC_settings_bytes_to_uint16(const uint8_t *array) {
	return ((uint16_t) array[0] << 8) | (uint16_t) array[1];
}

/*
 * @brief	Send the telemetry via USB serial
 * @note	Telemetry message is composed by (34 bytes):
 * 			1B	Telemetry RES code											0
 * 			2B	ch1,2,3,4,5,6,7,8	(two byte each)							1-2, 3-4, 5-6, 7-8, 9-10, 11-12, 13-14, 15-16
 * 			2B	Vbat [mV]													17-18
 * 			1B	Battery type detected (0-5: USB, 1S, 2S, 3S, 4S, UNKNOWN)	19
 * 			1B	FAC state (0-3: DISARMED, NORMAL, CUTOFF, NO_LINK)			20
 * 			2B	accel X	[mg]												21-22
 * 			2B	accel Y	[mg]												23-24
 * 			2B	accel Z	[mg]												25-26
 * 			2B	gyro X	[0.1dps]											27-28
 * 			2B	gyro Y	[0.1dps]											29-30
 * 			2B	gyro Z	[0.1dps]											31-32
 * 			1B	IMU status (bit 0 WORKING, bit 1 CALIBRATED, others 0)		33
 * @note	Bytes 27-33 came with 2.1.0 and are appended, so the first 27 bytes are the same packet
 * 			a 2.0.x board sends. The FAC Tool picks the length it expects from FIRMWARE_VERSION
 * @note	Accel and gyro are the LEVELLED values, the ones the mixes work with: offsets applied
 * 			and projected on the world frame built by the arming calibration (X forward, Y left,
 * 			Z truly vertical whatever the mounting), so gyro Z is the real yaw rate and a still
 * 			robot reads accel (0, 0, +1000). Before the first calibration the frame is the identity
 * 			and they are the board's own axes. Both are sent as 0 when the IMU is not WORKING
 */
/*
 * @brief	One levelled accelerometer axis in mg, saturated to the int16 of the telemetry field
 * @note	A levelled axis can exceed a single sensor axis full scale (projection of two
 * 			saturated axes), hence the clamp
 */
static int16_t FAC_settings_telemetry_accel_level_mg(uint8_t axis) {
	int32_t mg = FAC_math_mul_scaled(FAC_IMU_GET_accel_level_raw(axis),
	LSM6DS3_ACCEL_SENSITIVITY_UG, 1000);
	return (int16_t) FAC_math_clamp_to(mg, INT16_MIN, INT16_MAX);
}

/*
 * @brief	One levelled gyroscope axis in 0.1 dps, saturated to the int16 of the telemetry field
 */
static int16_t FAC_settings_telemetry_gyro_level_ddps(uint8_t axis) {
	int32_t ddps = (FAC_IMU_GET_gyro_level_raw(axis) * LSM6DS3_GYRO_SENSITIVITY_MDPS) / 100;
	return (int16_t) FAC_math_clamp_to(ddps, INT16_MIN, INT16_MAX);
}

static void FAC_settings_USB_SEND_telemetry(void) {
	uint8_t telemetryPacket[34];	// 27 + gyro x/y/z (6) + imu status (1), fits one 64 byte USB FS packet
	/* telemetry res code */
	telemetryPacket[0] = FAC_USB_COMMAND_TELEMETRY_RESPONSE;
	/* receiver channels */
	for (int i = 0; i < 8; i++) {
		uint8_t ch[2];
#ifndef IM_TESTING_FAC_TOOL
		uint16_t chValue = FAC_std_receiver_GET_channel(i + 1);
#else
		// for simulating the remote stick motion at each channel request I will increase the channel value
		static uint16_t channels[PPM_RECEIVER_CHANNELS_NUMBER];
		channels[i] = (channels[i] + 10) % RECEIVER_CHANNEL_RESOLUTION;
		uint16_t chValue = channels[i];
#endif
		FAC_settings_uint16_to_bytes(chValue, ch); // converting uint16 to two uint8 for serial packet
		telemetryPacket[1 + (i * 2)] = ch[0];
		telemetryPacket[1 + ((i * 2) + 1)] = ch[1];
	}
	/* battery voltage */
	uint8_t vbat[2];
	uint16_t v = 0;
#ifndef IM_TESTING_FAC_TOOL
	v = FAC_battery_GET_voltage();
#else
	static uint32_t timer0 = 0;
	static const uint16_t voltages[] = { 3700, 5000, 8400, 11100, 16800 };
	static uint8_t j = 0;
	if (HAL_GetTick() - timer0 >= 1500) {
		timer0 = HAL_GetTick();
		j = (j + 1) % 5;
	}
	v = voltages[j];
#endif

	FAC_settings_uint16_to_bytes(v, vbat);
	telemetryPacket[17] = vbat[0];
	telemetryPacket[18] = vbat[1];
	/* battery type detected at the startup */ // 0-5: USB, 1S, 2S, 3S, 4S, UNKNOWN
#ifndef IM_TESTING_FAC_TOOL
	telemetryPacket[19] = FAC_app_GET_battery_type();
#else
	telemetryPacket[19] = FAC_battery_GET_type(v);
#endif
	/* fac state */					// 0-3: DISARMED, NORMAL, CUTOFF, NO_LINK
#ifndef IM_TESTING_FAC_TOOL
	uint8_t facState = FAC_app_GET_current_state();
	if (facState == FAC_STATE_DISARMED && !FAC_std_receiver_GET_is_link_stable())
		facState = TELEMETRY_STATE_NO_LINK;	// a wire only value: DISARMED because the link is lost
	telemetryPacket[20] = facState;
#else
	static uint8_t states = 0;
	static uint32_t timer1 = 0;
	if (HAL_GetTick() - timer1 >= 1500) {
		timer1 = HAL_GetTick();
		states = (states + 1) % 3;
	}
	telemetryPacket[20] = states;
#endif

	/* imu status */				// bit 0 WORKING, bit 1 CALIBRATED, the others reserved (0)
	uint8_t imuStatus = 0;
#ifndef IM_TESTING_FAC_TOOL
	FAC_IMU_update();	// one i2c transaction for all six axis, the six reads below then cost nothing
	// read after the update, so WORKING describes the values that are about to be sent
	if (FAC_IMU_GET_is_initialized() && FAC_IMU_GET_status() == HAL_OK)
		imuStatus |= TELEMETRY_IMU_STATUS_WORKING;
	if (FAC_IMU_GET_is_calibrated())
		imuStatus |= TELEMETRY_IMU_STATUS_CALIBRATED;
#else
	imuStatus = TELEMETRY_IMU_STATUS_WORKING | TELEMETRY_IMU_STATUS_CALIBRATED;
#endif
	telemetryPacket[33] = imuStatus;

	/* accelerometer */
	uint8_t accel[2];
#ifndef IM_TESTING_FAC_TOOL
	// a dead sensor still holds its last reading, which would look like a robot standing still
	uint8_t imuWorking = (imuStatus & TELEMETRY_IMU_STATUS_WORKING) != 0;
	// X
	int16_t accelTemp = imuWorking ? FAC_settings_telemetry_accel_level_mg(X_AXIS) : 0;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[21] = accel[0];
	telemetryPacket[22] = accel[1];
	// Y
	accelTemp = imuWorking ? FAC_settings_telemetry_accel_level_mg(Y_AXIS) : 0;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[23] = accel[0];
	telemetryPacket[24] = accel[1];
	// Z
	accelTemp = imuWorking ? FAC_settings_telemetry_accel_level_mg(Z_AXIS) : 0;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[25] = accel[0];
	telemetryPacket[26] = accel[1];
#else
	static uint16_t accx = 0;
	static uint16_t accy = 330;
	static uint16_t accz = 660;
	// X
	accx = (accx + 10) % 1000;
	int16_t accelTemp = accx;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[21] = accel[0];
	telemetryPacket[22] = accel[1];
	// Y
	accy = (accy + 10) % 1000;
	accelTemp = accy;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[23] = accel[0];
	telemetryPacket[24] = accel[1];
	// Z
	accz = (accz + 10) % 1000;
	accelTemp = accz;
	FAC_settings_uint16_to_bytes(accelTemp, accel);
	telemetryPacket[25] = accel[0];
	telemetryPacket[26] = accel[1];
#endif

	/* gyroscope */
	uint8_t gyro[2];
#ifndef IM_TESTING_FAC_TOOL
	// 0.1dps, one division per axis, saturated to int16 (a levelled axis can exceed one sensor axis)
	// X
	int16_t gyroTemp = imuWorking ? FAC_settings_telemetry_gyro_level_ddps(X_AXIS) : 0;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[27] = gyro[0];
	telemetryPacket[28] = gyro[1];
	// Y
	gyroTemp = imuWorking ? FAC_settings_telemetry_gyro_level_ddps(Y_AXIS) : 0;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[29] = gyro[0];
	telemetryPacket[30] = gyro[1];
	// Z
	gyroTemp = imuWorking ? FAC_settings_telemetry_gyro_level_ddps(Z_AXIS) : 0;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[31] = gyro[0];
	telemetryPacket[32] = gyro[1];
#else
	// ramps on [-500, 499] 0.1dps, so the tool sees both signs
	static uint16_t gyrox = 0;
	static uint16_t gyroy = 330;
	static uint16_t gyroz = 660;
	// X
	gyrox = (gyrox + 10) % 1000;
	int16_t gyroTemp = (int16_t) gyrox - 500;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[27] = gyro[0];
	telemetryPacket[28] = gyro[1];
	// Y
	gyroy = (gyroy + 10) % 1000;
	gyroTemp = (int16_t) gyroy - 500;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[29] = gyro[0];
	telemetryPacket[30] = gyro[1];
	// Z
	gyroz = (gyroz + 10) % 1000;
	gyroTemp = (int16_t) gyroz - 500;
	FAC_settings_uint16_to_bytes(gyroTemp, gyro);
	telemetryPacket[31] = gyro[0];
	telemetryPacket[32] = gyro[1];
#endif

	/* TRANMIT POCKET */
	CDC_Transmit_FS(telemetryPacket, sizeof(telemetryPacket));
}
/* ----------------------PUBBLIC FUNCTIONS---------------------- */
uint16_t FAC_settings_GET_value(uint8_t code) {
	uint16_t value = 0;
	if (code < FAC_SETTINGS_CODE_LAST) {
		value = settings[code].value;
	}
	return value;
}

/*
 * @brief	Store the calibration offset on the settings structure
 * @note	Call this before the first eeprom initialization, in orther to store the calibration value
 */
void FAC_settings_SET_calibration_offset(uint16_t value) {
	uint16_t v = value;
	uint16_t code = FAC_SETTINGS_CODE_BATTERY_CALIBRATION;
	/* check if value is inside the range */
	if (v < settings[code].min_value)
		v = settings[code].min_value;
	if (v > settings[code].max_value)
		v = settings[code].max_value;
	/* store to the settings array */
	settings[code].value = v;
}

/*
 * @brief	understand the command received via COM serial and give the correct response
 * @retval	TRUE (1) if command understood, else FALSE (0)
 */
uint8_t FAC_settings_command_response(void) {
	uint8_t commandUndestood = FALSE;
	uint8_t command_code = comSerialBuffer[0];
	uint8_t setting_code = comSerialBuffer[1];
	/* understand the command received from usb serial communication */
	uint8_t ping = 73;	// the perfect number XD (0x49)
	switch (command_code) {
	case FAC_USB_COMMAND_READ_VALUE:
		FAC_settings_USB_SEND_setting_value(setting_code);
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_READ_RANGE:
		FAC_settings_USB_SEND_setting_ranges(setting_code);
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_WRITE:
		// the value is sent big endian (msB first), which is the order bytes_to_uint16 reads
		uint16_t value = FAC_settings_bytes_to_uint16(&comSerialBuffer[2]);
		FAC_settings_SET_value(setting_code, value);

		CDC_Transmit_FS(&ping, 1);
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_PING:
		CDC_Transmit_FS(&ping, 1);
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_TELEMETRY_REQUEST:
		FAC_settings_USB_SEND_telemetry();
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_SAVE_TO_EEPROM:
		FAC_settings_STORE_ALL_to_eeprom();
		CDC_Transmit_FS(&ping, 1);
		commandUndestood = TRUE;
		break;
	case FAC_USB_COMMAND_BOOTLOADER:
		commandUndestood = FAC_boot_USB_command(setting_code, &comSerialBuffer[2]);
		break;
	case FAC_USB_COMMAND_APPLY_SETTINGS:
		FAC_app_init_all_modules();	// reinitialize all the modules to apply the new setting
		CDC_Transmit_FS(&ping, 1);
		commandUndestood = TRUE;
		break;
	}

	if (commandUndestood) {	// blink led if command understood, also add the usb_timeout time to the trasmition
//		if ((command_code == FAC_USB_COMMAND_SAVE_TO_EEPROM) || (command_code == FAC_USB_COMMAND_APPLY_SETTINGS) || (command_code == FAC_USB_COMMAND_APPLY_SETTINGS)) {
//			uint8_t ping = 73;	// the perfect number XD (0x49)
//			CDC_Transmit_FS(&ping, 1);
//		}
//		HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
//		HAL_Delay(USB_SERIAL_TIMEOUT);
//		HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
	}
	return commandUndestood;
}

/**
 * @brief	Sends via COM serial the settings value
 * @note	Data format [code, valueLSB, valueMSB]
 * @note	An unknown code gets no answer at all, the code is not validated by the usb protocol
 */
void FAC_settings_USB_SEND_setting_value(uint8_t code) {
	if (code >= FAC_SETTINGS_CODE_LAST)
		return;	// unknown setting code: do not read outside the settings array

	uint8_t data[4];
	data[0] = FAC_USB_COMMAND_READ_VALUE;
	data[1] = code;
	/* min */
	data[3] = (uint8_t) (settings[code].value & 0xFF);        // LSB
	data[2] = (uint8_t) ((settings[code].value >> 8) & 0xFF); // MSB

	CDC_Transmit_FS(data, sizeof(data));
}

/**
 * @brief	Sends via COM serial the settings value ranges
 * @note	Data format [code, minLSB, minMSB, maxLSB, maxMSB]
 * @note	An unknown code gets no answer at all, the code is not validated by the usb protocol
 */
void FAC_settings_USB_SEND_setting_ranges(uint8_t code) {
	if (code >= FAC_SETTINGS_CODE_LAST)
		return;	// unknown setting code: do not read outside the settings array

	uint8_t data[6];
	data[0] = FAC_USB_COMMAND_READ_RANGE;
	data[1] = code;
	/* min */
	data[3] = (uint8_t) (settings[code].min_value & 0xFF);        // LSB
	data[2] = (uint8_t) ((settings[code].min_value >> 8) & 0xFF); // MSB
	/* max */
	data[5] = (uint8_t) (settings[code].max_value & 0xFF);        // LSB
	data[4] = (uint8_t) ((settings[code].max_value >> 8) & 0xFF); // MSB
	CDC_Transmit_FS(data, sizeof(data));
}

void FAC_settings_init(uint8_t bootValue) {
	/* SETTINGS LOAD */
	FAC_eeprom_init(bootValue);		// set the "first boot" value
	if (FAC_eeprom_is_first_time()) {// if the eeprom doesn´t contain any settings yet

		// STORE TO THE DEFAULT SETTINGS TO THE EEPROM
		FAC_settings_STORE_ALL_to_eeprom();
		/* A LOTS OF BLINK TO INDICARTE AN MASSIVE EEPROM WRITE */
		for (int i = 0; i < 10; i++) {
			HAL_IWDG_Refresh(&hiwdg);// refresh the watchdog	(~400ms) LONG TO MAKE
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_Delay(50);
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_Delay(50);
		}

		FAC_eeprom_WRITE_frist_boot_value_in_eeprom();// store the new bootValue
	} else {	// if the eeprom already contains settings
		// LOAD FROM EEPROM SAVED SETTINGS
		FAC_settings_LOAD_ALL_from_eeprom();

		/* SOME BLINKS TO INDICATE A NORMAL EEPROM READ */
		for (int i = 0; i < 3; i++) {
			HAL_IWDG_Refresh(&hiwdg);// refresh the watchdog	(~400ms) LONG TO MAKE
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_Delay(50);
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_Delay(50);
		}
	}

	/* FIRMWARE VERSION UPDATE */
	// after the load: the version comes from the firmware, not from what the eeprom happens to hold
	FAC_settings_STORE_new_firmware_version(FIRMWARE_VERSION_VALUE);

	FAC_battery_SET_calibration_offset(
			FAC_settings_GET_value(FAC_SETTINGS_CODE_BATTERY_CALIBRATION));
}

/*
 * @brief	Sends via USB COM wdatahat the USB serial COM received
 * @note	Send the whole USB serial buffer
 */
void FAC_settings_SEND_what_received(void) {
	CDC_Transmit_FS(comSerialBuffer, sizeof(comSerialBuffer));
}
