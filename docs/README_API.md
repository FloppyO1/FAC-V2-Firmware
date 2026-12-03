# F.A.C. V2 Firmware — Architecture & API Reference

Firmware for the **Floppy Ant Controller V2**, a control board for combat robots (antweight class) designed by Floppy Lab. This document explains how the firmware works and documents every public function, so that someone picking up the project can be productive quickly.

> Companion documents: [CLAUDE.md](CLAUDE.md) (build instructions, conventions, known issues) and the user manuals in the parent repository's `/docs`.

---

## Table of contents

1. [Overview](#1-overview)
2. [Hardware target](#2-hardware-target)
3. [Boot sequence](#3-boot-sequence)
4. [Main loop and operating states](#4-main-loop-and-operating-states)
5. [The signal chain](#5-the-signal-chain)
6. [Configuration model](#6-configuration-model)
7. [Timing and the watchdog](#7-timing-and-the-watchdog)
8. [API reference](#8-api-reference)
9. [USB protocol reference](#9-usb-protocol-reference)
10. [Extending the firmware](#10-extending-the-firmware)
11. [Known issues](#11-known-issues)

---

## 1. Overview

The firmware is **bare metal** — no RTOS, no dynamic allocation. A single super-loop runs a state machine at roughly 1 kHz. Its job is to read an RC receiver, transform those channel values through a user-configurable processing chain, and drive 3 DC motor outputs and 2 servo outputs — while enforcing arming, low-battery and cut-off safety rules.

Everything a user can configure (mixing behaviour, channel assignment, reversal, PWM frequencies, voltage thresholds…) is stored as a table of 16-bit settings in an external EEPROM, editable over USB by the external **FAC Tool**. The firmware itself contains no robot-specific behaviour: it is a configurable engine.

The code is organised in layers, each in its own module under `Core/Src/FAC_Code/`:

| Layer | Modules | Responsibility |
|---|---|---|
| Application | `fac_app` | Boot, state machine, super-loop |
| Configuration | `fac_settings`, `fac_eeprom` | Setting table, persistence, USB command handling |
| Processing | `fac_mixes`, `fac_functions`, `fac_mapper`, `fac_math` (header-only) | Transform channels into device outputs, using only integer primitives — no floats |
| Device drivers | `fac_motors`, `fac_servo` | Apply outputs to hardware |
| Input | `fac_std_receiver`, `fac_pwm_receiver`, `fac_ppm_receiver` | Decode the RC link |
| Sensors | `fac_adc`, `fac_battery`, `fac_imu` | Voltage and motion sensing |
| Support | `Libraries/DMApwm`, `Libraries/LSM6DS3`, `jingles/`, `fac_debug_utils` | Soft-PWM engine, IMU driver, startup melodies, on-target profiling |

**Naming conventions.** All public symbols are prefixed `FAC_<module>_`. An **uppercase** `GET_` / `SET_` marks a plain accessor; setters are usually `static`, because modules expose behaviour rather than state. Each module keeps its state in a single `static` struct instance.

**Indexing.** Motors, servos, receiver channels and mix inputs are **1-based** in public APIs (`FAC_motor_set_speed_direction(1, …)` is motor M1), while the underlying arrays are 0-based — hence the pervasive `[n - 1]`. Mix and special-function **output** indices, by contrast, are 0-based.

---

## 2. Hardware target

**STM32F072CBT6** — Cortex-M0 @ 48 MHz, 128 KB flash, 16 KB RAM, no FPU (compiled `-mfloat-abi=soft`, so floating point is emulated in software; hot paths use scaled integers instead).

| Peripheral | Use |
|---|---|
| TIM1 + DMA → `GPIOA->BSRR` | Soft-PWM engine for the 6 motor pins |
| TIM2 | Free-running 32-bit counter, 0.5 µs/tick — RC pulse timing |
| TIM3 CH3/CH4 | Hardware PWM for SERVO1 / SERVO2 |
| TIM6 | 1 µs/tick free-running counter — the profiling cronometer, `DEBUG` builds only |
| ADC + DMA | VBAT, ADC_AUX, VREFINT (3-channel scan) |
| I2C1 | EEPROM (`0xA0`) and LSM6DS3 IMU (`0x6A`) |
| USB FS (CDC) | Configuration and telemetry link to the FAC Tool |
| IWDG | ~400 ms independent watchdog |
| EXTI | Receiver channel pins CH1–CH4 |

**Pin map** (from `Core/Inc/main.h`):

| Signal | Pin | Signal | Pin |
|---|---|---|---|
| LED | PC14 | M1_F / M1_B | PA2 / PA3 |
| DIGITAL_AUX1 / AUX2 | PF0 / PF1 | M2_F / M2_B | PA4 / PA5 |
| VBAT (analog) | PA0 | M3_F / M3_B | PA6 / PA7 |
| ADC_AUX (analog) | PA1 | SERVO1 / SERVO2 | PB0 / PB1 |
| CH1 / CH2 / CH3 | PB5 / PB4 / PB3 | CH4 | PA15 |
| NRF24L01_CE | PA8 | | |

> All six motor pins are on **port A** by necessity: the soft-PWM engine DMAs into `GPIOA->BSRR` only (see [`DMApwm`](#815-librariesdmapwm--soft-pwm-engine)).

---

## 3. Boot sequence

From 2.1.0 the firmware runs **under the USB CDC bootloader** (separate repository `FAC-V2-Bootloader`): the bootloader owns the first 16 KB of flash, checks the application at every reset and jumps to it at `0x08004000`. The very first thing `main()` does is `FAC_boot_relocate_vectors()`: the Cortex-M0 has no VTOR, so the vector table is copied to the start of SRAM and SRAM is remapped at address 0 before `HAL_Init()` enables any interrupt. After one second of main loop `FAC_boot_confirm()` tells the bootloader the boot went fine (3 unconfirmed boots in a row keep the board in the bootloader). See [§9](#9-usb-protocol-reference) for command 8.

`main()` (CubeMX-generated) initialises the clocks and peripherals, then hands over to `FAC_app_init()`, which performs the following in a fixed order — the order matters, because later steps depend on settings loaded by earlier ones:

1. **~300 ms settling delay** (watchdog refreshed around it).
2. `FAC_adc_Init()` — ADC calibration, start the DMA scan, then measure VREFINT to derive the true VDDA. This is what makes battery readings accurate regardless of supply variation.
3. `FAC_battery_init()` — reset the battery struct, set the hardware divider ratio (7692, i.e. 7.692:1).
4. `FAC_settings_init(FIRMWARE_VERSION_TAG)` — the key step: compares a marker byte in EEPROM against the firmware version tag. If they differ (first boot ever, or a firmware version bump), the **default** settings are written to EEPROM and the LED blinks **10 times fast**; otherwise the stored settings are loaded and the LED blinks **3 times**. Watching the boot blink tells you which happened.
5. **~1000 ms delay**, then IMU init (`FAC_IMU_init`, accelerometer, gyroscope) — **identification and configuration only, no calibration**. On failure the LED blinks **20 times** and the firmware continues without IMU data. The gyro offsets and the orientation reference are measured at **arming** instead ([§4](#4-main-loop-and-operating-states)): at power-up the robot may still be in the operator's hand, and offsets measured on a moving body stay biased for the whole run.
6. `FAC_app_init_all_modules()` — initialises every setting-dependent module (battery calibration, motors, receiver, servos, mixes, special functions). **This same function is re-run when the FAC Tool sends the *apply settings* command**, which is how configuration changes take effect without a reboot — see [§6.4](#64-applying-settings-without-disturbing-a-live-robot) for what that re-run is and is not allowed to touch.
7. State is forced to `FAC_STATE_DISARMED`, the battery type (cell count) is detected once, and a startup jingle plays.

---

## 4. Main loop and operating states

`FAC_app_main_loop()` runs forever. One iteration takes about **1 ms** (≈1 kHz).

Each iteration: handle a pending USB command (if any), refresh the watchdog, then execute the current state.

```
                    receiver connected
                    AND arming channel high (or unused)
      ┌────────────────────────────────────────────┐
      │                                            ▼
┌───────────┐                                ┌──────────┐
│ DISARMED  │◀───── arming channel low ──────│  NORMAL  │
└───────────┘                                └──────────┘
   (boot)                                          │
                                    Vbat below cut-off
                                    for CUTOFF_DETECTION_TIME
                                                    │
                                                    ▼
                                             ┌──────────┐
                                             │  CUTOFF  │  (latched — no way out
                                             └──────────┘   except a power cycle)
```

**`FAC_STATE_DISARMED`** — every motor is set to speed 0 and every servo PWM is disabled, on every iteration. The board beeps periodically through the motors and blinks the LED at 1 Hz.

Arming separates the **request** from the **decision**. The request needs two conditions:

- `FAC_std_receiver_GET_is_connected()` is true. This becomes true once *any* channel reads non-zero, on the assumption that a receiver not bound to a transmitter emits nothing. This gate was added deliberately so the board cannot arm without a live RC link.
- `FAC_std_receiver_GET_is_link_ok()` is true (see *Receiver link detection* below).
- Either `ARMING_CHANNEL` is `0` (feature disabled → always requested), or that channel exceeds `ARMING_THRESHOLD` (80 % of full scale).

**Receiver link detection.** `is_connected` is latched and never goes back to false, and a receiver without failsafe (the newer FS2A cannot have one set without a screen on the transmitter) keeps its outputs at the last position when the transmitter is lost. So a separate, non-latched test exists: the link is lost when **no valid pulse arrived on any receiver pin for `RECEIVER_SIGNAL_TIMEOUT` (100 ms)** — valid meaning 0.8–2.2 ms wide (`RECEIVER_VALID_PULSE_*_TICKS`, checked by the backends through `FAC_std_receiver_valid_pulse_check()`), because a floating pin or a connector being plugged makes sparse edges that would otherwise keep the link up — receiver off, unplugged or outputs stopped — or, with setting `LINK_DETECT_INPUT` = 1 / 2, when **the receiver status LED wired to `DIGITAL_AUX1` / `DIGITAL_AUX2` changed level within the last `RECEIVER_LINK_LED_STEADY_TIME` (1500 ms)**: a FS2A LED is steady while bound and blinks 1.0 s on / 1.0 s off when the transmitter is lost (measured), so the steady time must stay clearly above 1 s or the link reads as ok for an instant before every toggle. Only the *changes* of level are looked at, so the LED polarity does not matter; the pin is polled once per main-loop pass by `FAC_std_receiver_update_link()`, no interrupt. A lost link in `NORMAL` sends the board to `DISARMED` before the mapper runs on that pass, and blocks arming until it has been back for `RECEIVER_LINK_STABLE_TIME` (500 ms, `FAC_std_receiver_GET_is_link_stable()`): losing the link acts at once, getting it back is confirmed first. The re-arm that follows **skips the IMU calibration** (`isDisarmedByLinkLoss` in `fac_app.c`) and keeps the offsets and frame of the last arming: the robot is mid-match and possibly moving. The flag is cleared on that re-arm, or when the link is back with the arming request down — from then on a disarm is an ordinary one. Verified on hardware: disarm on the first LED toggle, no re-arm during the blinking, re-arm ~1.4 s after the LED went steady with no calibration attempt. While disarmed for this reason the LED gives one 50 ms flash per second and telemetry byte `[20]` reads `3`. Selecting an input (boot, or an apply) restarts the steady timer, so the link reads as lost for 1.5 s — an apply that changes this setting disarms a running robot, on purpose.

The decision then goes through the **IMU calibration gate**, `FAC_app_arming_calibration_passed()`. Arming is the right moment to calibrate: the robot is presumed placed in the arena and standing still, which is exactly what boot time is not. The gate runs **one** `FAC_IMU_calibrate()` attempt per loop pass — never a retry loop, because each attempt blocks ~400 ms and USB, receiver capture and the state machine have to keep running between two of them — with `FAC_ARMING_CALIBRATION_RETRY_PERIOD` (200 ms) of idle between attempts so a robot being carried does not hammer the I²C bus.

| Situation | Behaviour |
|---|---|
| `FAC_IMU_GET_status() == HAL_ERROR` | Gate skipped entirely, arms immediately. **The IMU is non-fatal by design** and a board without one must still fight. |
| Calibration passes | Arms, one short high beep (`FAC_ARMING_CALIBRATION_OK_TONE_*`). |
| Keeps failing, `ARMING_CHANNEL != 0` | Arms anyway after `FAC_ARMING_CALIBRATION_ATTEMPTS` (5) with the **previous** offsets, plus the failure signal. The pilot asked explicitly; a combat robot that refuses to arm is worse than one with an imprecise offset. |
| Keeps failing, `ARMING_CHANNEL == 0` | Stillness becomes a **real gate** — without a channel the board would otherwise arm the instant the receiver sees the transmitter, possibly still in the operator's hand. Stays DISARMED and keeps retrying until `FAC_ARMING_CALIBRATION_STILLNESS_TIMEOUT` (10 s), then arms anyway with the failure signal. |

The failure signal is `FAC_ARMING_CALIBRATION_FAIL_BLINKS` fast LED blinks plus **two** long low beeps — deliberately unmistakable against the single short high beep of a success. The LED is held solid ON for the duration of each attempt; the DISARMED blink timer resumes on its own afterwards, which makes a repeatedly failing calibration visible as an irregular blink. The attempt counter and the timeout origin are reset whenever the request drops and once the board actually arms, so a disarm/re-arm cycle starts clean.

**`FAC_STATE_NORMAL`** — the working state. Calls `FAC_mapper_apply_to_devices()` (the whole processing chain), re-checks the arming channel, evaluates low battery and cut-off, and holds the LED solid (or blinks it at 2 Hz when the battery is low).

**`FAC_STATE_CUTOFF`** — same shutdown as DISARMED, plus a faster blink and a distinctive beep. Entered when the **cell** voltage stays at or below `CUTOFF_VOLTAGE_MV` continuously for `CUTOFF_DETECTION_TIME` seconds. **Latched**: there is no transition out of this state. Three cases never trigger it: `CUTOFF_VOLTAGE_MV == 0` (user-disabled), USB power (no pack to protect), and — conversely — an unrecognised pack (`BATTERY_TYPE_NONE`) *always* ends in cut-off, deliberately, because its cell count is unknown and the cells cannot be protected.

Both `LOW_BATTERY_VOLTAGE_MV` and `CUTOFF_VOLTAGE_MV` are **per-cell** thresholds and are compared against `FAC_battery_GET_cell_voltage()`.

Timings and thresholds are all `#define`s in `Core/Inc/FAC_Code/config.h`.

---

## 5. The signal chain

This is the heart of the firmware and the part worth understanding first.

```
   RC receiver
        │  EXTI edges + TIM2 timestamps
        ▼
┌───────────────────────────┐
│ fac_pwm_receiver          │   raw pulse widths in 0.5 µs ticks
│ fac_ppm_receiver          │
└───────────────────────────┘
        │  FAC_std_receiver_new_channel_value()
        ▼
┌───────────────────────────┐
│ fac_std_receiver          │   channels[8], integers 0 … 1000
│  · deadzone + relinearise │   (RECEIVER_CHANNEL_RESOLUTION = 1000,
│                           │    1001 values, exact centre 500)
└───────────────────────────┘
        │  FAC_std_receiver_GET_channel(n)   1-based
        ▼
┌─────────────────┬─────────────────────────┐
│ fac_mixes       │ fac_functions           │   normalised integers  -1000 … +1000
│ 8 in / 10 out   │ 20 × (1 in / 1 out)     │
│ one active mix  │ all enabled ones run    │
└─────────────────┴─────────────────────────┘
        │  FAC_mixes_GET_output(i) / FAC_functions_GET_output(i)   0-based
        ▼
┌───────────────────────────┐
│ fac_mapper                │   resolves each device's "link value"
└───────────────────────────┘
        │
   ┌────┴─────┐
   ▼          ▼
fac_motors  fac_servo
```

### 5.1 Receiver decoding

TIM2 free-runs as a 32-bit counter at **0.5 µs per tick** (prescaler 24−1 on 48 MHz). A 2 ms pulse is therefore 4000 ticks — `MAX_TIM2_TEORETICAL_CHANNEL_COUNT`.

- **PWM mode** — up to 4 channels. `HAL_GPIO_EXTI_Callback` fires on both edges of CH1–CH4; rising edges store `t1`, falling edges store `t2`; the pulse width is `t2 - t1`.
- **PPM mode** — up to 8 channels on CH1 only. Rising-edge-to-rising-edge intervals are measured; an interval longer than `PPM_SYNC_LENGTH` (8000 ticks) is the frame sync and resets the channel index.

In both cases readings more than 10 % above the theoretical maximum are discarded as glitches, and readings below half scale are clamped up (some transmitters over-range).

### 5.2 Normalisation and deadzone

`fac_std_receiver` is the **single abstraction every consumer uses**. It hides which physical protocol is active, lazily recalculating the requested channel on each `GET`. It applies `FAC_std_receiver_calculate_dead_zone()`, which implements both a **centre** deadzone and **extremes** deadzones, and then re-linearises the remaining travel so full stick range is preserved:

```
               __      ← extremes deadzone: snap to full
              /
             /
           --         ← centre deadzone: snap to zero
          /
       __/            ← extremes deadzone: snap to full
```

Channel 3 is special-cased: as the throttle stick usually has no return spring, it gets only the extremes deadzone, not the centre one.

### 5.3 Mixes vs. special functions

| | Mix | Special function |
|---|---|---|
| Inputs | up to 6, plus 4 numeric parameters | exactly 1 |
| Outputs | up to 10 | exactly 1 |
| Concurrency | **exactly one active** (`ACTIVE_MIX` setting) | up to **20 simultaneously** |
| Disabled when | — | its input channel setting is `0` |
| Purpose | coupled logic (e.g. differential steering) | independent per-channel behaviour |

Both produce **normalised integers in `[-1000, +1000]`** (`fac_value_t`, defined with the math primitives in `fac_math.h`). That is the contract between the processing layer and the mapper: for a DC motor, sign is direction and magnitude is speed; for a servo, `-1000` is one end of travel and `+1000` the other.

The scale is not arbitrary: it equals `RECEIVER_CHANNEL_RESOLUTION`, `MOTOR_SPEED_RESOLUTION` and `SERVO_POSITION_RESOLUTION`, so both ends of the chain convert exactly. There are **no floats left in this chain** — M0 has no FPU, and every float operation was a library call.

Two mixes are implemented:

- **simple tank** (`FAC_MIX_SIMPLE_TANK`, 1 — differential steering): it takes throttle and steering, computes `left = throttle + steering`, `right = throttle - steering`, adds a correction term (the `diff` term — see [§10](#10-extending-the-firmware), do not "simplify" it away) so the range is preserved, and scales back into `[-1000, +1000]` at no division cost at all.
- **simple tank rate mode** (`FAC_MIX_SIMPLE_TANK_RATE_MODE`, 2 — gyro-stabilised tank, generated with the mix editor, project embedded in the `.c` and in `mix_editor_projects/`): the steering stick commands a **yaw rate** (parameter 4 = rate of full stick, in 0.1 °/s) and a PID on `FAC_IMU_GET_yaw_rate_mdps()` holds it (parameters 1–3 = Kp/Ki/Kd: Kp and Ki in tenths, `10` = 1.0, Kd in thousandths, `1` = 0.001, because Kd/Kp is the derivative time and a rate loop wants a few ms where the tenths scale stopped at 100 ms; Ki is per second, Kd per second on the measured rate only — never on the stick — over a 10 ms window held in between, because the IMU refreshes every 2.4 ms against the 1 ms loop), added to the stick as feedforward, so with all gains at 0 it drives like simple tank. It acts with the sticks centred, so it is **gated**: its outputs are forced to 0 unless `ARMING_CHANNEL > 0` **or** `LINK_DETECT_INPUT > 0` — a remote way to stop the robot must exist (the always-on pulse timeout does not count: a receiver that holds its outputs defeats it). Outputs are also 0 with the IMU failed or never calibrated; upside down it bypasses the PID. ID 2 used to be `simple_tank_keep_direction` (a heading-hold mix, removed): a board still running a build with that mix interprets an `ACTIVE_MIX = 2` as heading hold, and the FAC Tool cannot tell the two apart from the version number.

The only implemented special function is **direct link**, which passes its input straight through — used to drive a servo or motor directly from a stick.

### 5.4 The mapper and link values

This is the mechanism that makes the board configurable. Each of the five physical devices (M1, M2, M3, S1, S2) has one setting holding a **link value**:

| Link value | Meaning |
|---|---|
| `0` | device unused — motors forced to 0, servo PWM disabled |
| `100 + i` | output *i* of the **active mix** (`i` = 0…9) |
| `200 + i` | output of **special function** *i* (`i` = index into `FAC_SPECIAL_FUNCTIONS_ID`) |

`FAC_mapper_apply_to_devices()` runs once per loop and:

1. Reads the five link values.
2. Updates *only* the mix and special functions actually referenced (each at most once per loop, tracked by local flags) — so unused processing costs nothing.
3. Converts each normalised output to the device's units: motors get sign → direction and `FAC_math_abs(value)` → speed; servos get `FAC_math_to_range(value, 0, SERVO_POSITION_RESOLUTION)`. Both are exact, because the normalised scale equals the device resolutions.

**Default configuration** (from the settings defaults): M1 ← mix output 0 (left track), M2 ← mix output 1 (right track), S1 ← special function 0 (direct link on channel 3), M3 and S2 unused.

---

## 6. Configuration model

### 6.1 The settings table

`fac_settings.c` holds one flat array indexed by `enum FAC_SETTINGS_CODE`:

```c
typedef struct Setting {
    uint8_t  code;
    uint16_t value;
    uint16_t min_value;
    uint16_t max_value;
} Setting;
```

There are currently **65 settings** (code 64 `LINK_DETECT_INPUT` was appended in the link detection release). The enum and the table are **positionally coupled** — the table is indexed by the enum value, so the rows must appear in exactly the same order as the enum entries. `FAC_settings_SET_value()` rejects any `code >= FAC_SETTINGS_CODE_LAST` and clamps every accepted write to `[min, max]`, which makes the table the single validation layer for the whole firmware.

Groups: motors (7) · servos (7) · battery (3) · receiver (3) · mixes (17) · special functions (20) · mapper (5) · firmware version (1) · battery calibration (1).

### 6.2 Persistence

Settings live in an external 2 kbit I²C EEPROM. A setting with code *n* occupies bytes `n*2` and `n*2+1`, so about 125 settings fit. Writes are skipped when the value is unchanged (flash wear) and each byte write costs a blocking 10 ms delay, so a full save is slow — that is why saving is an explicit USB command, not automatic.

A marker byte at address 255 holds `FIRMWARE_VERSION_TAG`, a hash of the version numbers in `config.h`:

```c
#define FIRMWARE_VERSION_TAG (uint8_t)((MAJOR*101U + MINOR*7U + PATCH*3U) % 255U)
```

When the tag in EEPROM does not match the running firmware, the settings are considered incompatible and **all defaults are rewritten**. Practical consequence: **bumping the firmware version resets the user's configuration.** That is intended when the settings layout changes, but it happens on *any* version bump.

The version is *also* stored as an ordinary setting, `FAC_SETTINGS_CODE_FIRMWARE_VERSION`, packed as `major*10000 + minor*100 + patch` (`FIRMWARE_VERSION_VALUE` in `config.h`, so `2.1.0` is `20100`) — that is what the FAC Tool reads back to display the version. Two things keep it truthful, and both are load-bearing:

- its **default in the `settings[]` table is `FIRMWARE_VERSION_VALUE` itself**, not a hardcoded literal, so the factory reset above writes the version of the firmware that is actually running;
- `FAC_settings_STORE_new_firmware_version()` runs at the **end** of `FAC_settings_init()`, after the load/defaults branch, and updates the **settings array as well as** the EEPROM. Writing the EEPROM alone would leave the array holding whatever the previous firmware stored, and the array is what `FAC_settings_USB_SEND_setting_value()` answers with.

### 6.3 Runtime flow

USB reception happens in interrupt context but does almost nothing: `CDC_Receive_FS()` copies the packet into `comSerialBuffer` and raises the `newComSerialReceived` flag. The main loop then calls `FAC_settings_command_response()`, which does the actual work — important, because command handlers perform blocking I²C EEPROM access.

### 6.4 Applying settings without disturbing a live robot

`APPLY_SETTINGS` (command 07) calls `FAC_app_init_all_modules()` on whatever state the robot is currently in — possibly armed, possibly with motors spinning and servos holding a position. That function was originally written as a boot-time init reused verbatim, and three things in it turned out to glitch a live output hard enough to kick the robot and brown out the supply (issue #19):

| Module | What used to happen on every apply | Why it glitched the output |
|---|---|---|
| `fac_std_receiver` | `FAC_std_reciever_init()` cleared `receiver.channels[]` and the backend's capture timestamps | A channel of `0` is not "no signal" — `FAC_math_from_range(0, 0, 1000)` is `-1000`, full negative travel — so for up to one RC frame (~20 ms) every mix/function read full reverse |
| `fac_motors` (`DMApwm`) | `initDMApwm()` called `zeroSoftPWM()`, wiping the soft-PWM buffer | A cleared buffer entry is a BSRR word of `0`, which writes nothing: the six motor pins **freeze** at whichever level they held at that instant instead of resuming a duty cycle |
| `fac_servo` | `FAC_servo_apply_new_freq()` went through `HAL_TIM_Base_Init()` | `TIM_Base_SetConfig()` ends with `EGR = TIM_EGR_UG`, an immediate update event that restarts TIM3's counter mid-pulse — the servo sees a truncated or double-length pulse |

Each of the three modules now keeps a `static uint8_t <module>Initialized` flag and splits its `init()` into a boot-only part (claiming the peripheral, the safety disables, clearing the soft-PWM buffer) and a re-init part that only touches what the changed setting actually requires:

- `FAC_std_reciever_init()` returns immediately if the receiver `type` has not changed — the backend is already the right one and already feeding live channels.
- `FAC_motor_init()` only calls `initDMApwm()` (which clears the buffer) on the very first call; a later frequency change goes through `FAC_DMA_pwm_change_freq()` alone, which just rewrites the timer reload.
- `FAC_servo_init()` only calls `FAC_servo_apply_new_freq()` when the frequency setting actually changed, and the two safety `FAC_servo_disable()` calls only run at boot.

None of the three re-applies speed, direction, servo-enable or servo-position — those stay the mapper's job, and it rewrites them on the very next loop pass (~1 ms later) regardless.

---

## 7. Timing and the watchdog

The IWDG runs off the LSI with prescaler 32 and reload 499, which at the nominal 40 kHz is a **~400 ms** timeout (not 500 ms — the LSI tolerance puts the real figure somewhere between ~270 ms and ~530 ms). It is refreshed once per main-loop pass.

> **Rule: any loop or delay that can exceed ~400 ms must call `HAL_IWDG_Refresh(&hiwdg)` inside it**, or the MCU resets.

Existing code follows this in EEPROM writes, IMU initialisation, the boot blink sequences, `FAC_motor_make_noise()` and `FAC_jingles_delay()`. `__HAL_DBGMCU_FREEZE_IWDG()` in `main()` stops the watchdog while halted in a debugger.

The EEPROM path is the one that gets closest to the limit: `FAC_eeprom_write_byte()` blocks 10 ms per byte, so `FAC_settings_STORE_ALL_to_eeprom()` costs 20 ms per **changed** setting and about 20 changed settings would already exceed the timeout. The refresh lives inside `FAC_eeprom_write_byte()` for that reason — the main-loop refresh cannot help, since it only runs once the whole USB command has returned.

---

## 8. API reference

Only functions declared in headers are part of the public API. Functions still marked ⚠ have a documented caveat — see [Known issues](#11-known-issues).

### 8.1 `fac_app` — application core

```c
void     FAC_app_init(void);
void     FAC_app_init_all_modules(void);
void     FAC_app_main_loop(void);
uint8_t  FAC_app_GET_current_state(void);
uint8_t  FAC_app_GET_battery_type(void);
uint32_t map_uint32(uint32_t x, uint32_t in_min, uint32_t in_max, uint32_t out_min, uint32_t out_max);
int32_t  map_int32 (int32_t  x, int32_t  in_min, int32_t  in_max, int32_t  out_min, int32_t  out_max);
float    map_float (float    x, float    in_min, float    in_max, float    out_min, float    out_max);
```

| Function | Description |
|---|---|
| `FAC_app_init` | Full boot sequence (§3). Call once from `main()` after the CubeMX peripheral init. |
| `FAC_app_init_all_modules` | Re-initialises every setting-dependent module: battery calibration, motors, receiver, servos, mixes, special functions. **Does not touch the EEPROM.** Call after changing settings to apply them live. Safe to call on an armed robot — each of the motor/servo/receiver modules now guards its destructive boot-only work behind a `static ...Initialized` flag, see [§6.4](#64-applying-settings-without-disturbing-a-live-robot). |
| `FAC_app_main_loop` | One iteration of the state machine. Call repeatedly and forever. |
| `FAC_app_GET_current_state` | Current state, one of `FAC_STATE_DISARMED` / `FAC_STATE_NORMAL` / `FAC_STATE_CUTOFF`. |
| `FAC_app_GET_battery_type` | Cell count detected **once at boot**: `BATTERY_TYPE_USB`(0), `_1S`(1) … `_4S`(4), `_NONE`(5). |
| `map_uint32` / `map_int32` | Integer range conversion. Clamps `x` to `in_max` (but **not** to `in_min`). Uses 64-bit intermediates to avoid overflow. |
| `map_float` | Float range conversion. Clamps `x` to **both** ends. **No longer used by the mix/function/mapper chain**, which is integer only — kept for code outside it. |

Global variable exported for the USB layer:

```c
extern uint8_t newComSerialReceived;   // set by CDC_Receive_FS, cleared by the main loop
```

### 8.2 `fac_settings` — configuration and USB commands

```c
void     FAC_settings_init(uint8_t bootValue);
uint8_t  FAC_settings_command_response(void);
uint16_t FAC_settings_GET_value(uint8_t code);
void     FAC_settings_USB_SEND_setting_value (uint8_t code);
void     FAC_settings_USB_SEND_setting_ranges(uint8_t code);
void     FAC_settings_SEND_what_received(void);
void     FAC_settings_SET_calibration_offset(uint16_t value);
```

| Function | Description |
|---|---|
| `FAC_settings_init` | Loads settings from EEPROM, or writes the defaults if `bootValue` does not match the marker byte. Pass `FIRMWARE_VERSION_TAG`. Blocking (EEPROM I/O + blink feedback). |
| `FAC_settings_command_response` | Decodes and executes the command currently in `comSerialBuffer`. Returns `TRUE` if the command code was recognised. Call from the main loop when `newComSerialReceived` is set. |
| `FAC_settings_GET_value` | Value of setting `code`. Returns `0` for an out-of-range code (bounds-checked). |
| `FAC_settings_USB_SEND_setting_value` | Transmits `[READ_VALUE, code, valueMSB, valueLSB]`. A `code >= FAC_SETTINGS_CODE_LAST` is ignored and gets **no reply at all**. |
| `FAC_settings_USB_SEND_setting_ranges` | Transmits `[READ_RANGE, code, minMSB, minLSB, maxMSB, maxLSB]`. Same out-of-range handling: no reply. |
| `FAC_settings_SEND_what_received` | Echoes the whole 64-byte receive buffer. Debug aid; currently unused. |
| `FAC_settings_SET_calibration_offset` | Writes the battery calibration offset into the settings table, clamped. Must be called *before* the first EEPROM init to take effect. Currently unused. |

Global buffer exported for the USB layer:

```c
extern uint8_t comSerialBuffer[64];    // last packet received over CDC
```

### 8.3 `fac_eeprom` — persistence

```c
void     FAC_eeprom_init(uint8_t bootValue);
void     FAC_eeprom_store_value(uint8_t position, const uint16_t value);
uint16_t FAC_eeprom_read_value(uint8_t position);
uint8_t  FAC_eeprom_is_first_time(void);
uint8_t  FAC_eeprom_GET_is_first_boot_value(void);
void     FAC_eeprom_WRITE_frist_boot_value_in_eeprom(void);
```

| Function | Description |
|---|---|
| `FAC_eeprom_init` | Stores the expected marker value in RAM. `0xFF` is remapped to `0xFE` because `0xFF` is the erased-EEPROM value and could not be distinguished. Does **not** touch the bus. |
| `FAC_eeprom_store_value` | Writes a 16-bit value at byte address `position*2`. **Reads first and skips the write if unchanged.** Blocking: ~10 ms per byte, and refreshes the IWDG on every byte written — see [§7](#7-timing-and-the-watchdog) and issue #20. |
| `FAC_eeprom_read_value` | Reads the 16-bit value at `position*2`. |
| `FAC_eeprom_is_first_time` | `TRUE` when the marker byte in EEPROM differs from the expected value — i.e. settings must be reset to defaults. |
| `FAC_eeprom_GET_is_first_boot_value` | The expected marker currently held in RAM. |
| `FAC_eeprom_WRITE_frist_boot_value_in_eeprom` | Commits the marker byte, "blessing" the stored configuration. *(Note the typo `frist` in the public name.)* |

Byte order note: this module stores **LSB first**, unlike the USB protocol which is MSB first.

### 8.4 `fac_std_receiver` — receiver abstraction

```c
void     FAC_std_reciever_init(uint8_t type);            // note: "reciever"
uint16_t FAC_std_receiver_GET_channel(uint8_t chNumber);
void     FAC_std_receiver_new_channel_value(uint8_t chNumber, uint16_t value);
uint8_t  FAC_std_receiver_GET_is_connected(void);
void     FAC_std_receiver_update_link(void);
uint8_t  FAC_std_receiver_GET_is_link_ok(void);
```

| Function | Description |
|---|---|
| `FAC_std_reciever_init` | Clears all channels and initialises the backend for `type` (`RECEIVER_TYPE_PWM` / `_PPM` / `_NRF24` / `_ELRS`). The last two are placeholders. *(Note the misspelling in the public name.)* **Returns immediately, without touching anything, if `type` is unchanged and the receiver was already initialised** — re-running the clear on a live receiver would drop its channels to `0`, which decodes as full negative travel, not "no signal" (issue #19). |
| `FAC_std_receiver_GET_channel` | Value of channel `chNumber` (**1-based**), `0 … RECEIVER_CHANNEL_RESOLUTION` — 1001 values, exact centre `500`. Triggers a recalculation from the active backend. Channels beyond the backend's capability return the last stored value; a `chNumber` outside `1 … RECEIVER_CHANNELS_NUMBER` returns `0` without touching any backend. |
| `FAC_std_receiver_new_channel_value` | Backend → abstraction entry point: applies the deadzone, clamps, and stores. |
| `FAC_std_receiver_GET_is_connected` | `TRUE` once any channel has read non-zero. Polls one channel per call, round-robin over `1 … RECEIVER_CHANNELS_NUMBER`. Used as the arming gate. **Latched**: it never goes back to `FALSE`. |
| `FAC_std_receiver_update_link` | Polls the receiver status LED selected by `LINK_DETECT_INPUT` and records the last change of level. Called once per main-loop pass from `FAC_app_main_loop()`. |
| `FAC_std_receiver_GET_is_link_stable` | `TRUE` once `GET_is_link_ok` has held without a break for `RECEIVER_LINK_STABLE_TIME`. The arming test (and the telemetry `NO_LINK` value); `GET_is_link_ok` is the disarming one. |
| `FAC_std_receiver_valid_pulse_check` | Called by the PWM/PPM capture callbacks (interrupt context) with each measured width: stamps the link only for a plausible one. |
| `FAC_std_receiver_GET_is_link_ok` | `TRUE` while the receiver is really receiving the transmitter: a valid pulse within `RECEIVER_SIGNAL_TIMEOUT` (see `FAC_std_receiver_valid_pulse_check`) and, if an LED input is selected, no change of level for `RECEIVER_LINK_LED_STEADY_TIME`. Not latched. |

Also defined here (overrides the HAL weak symbol):

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);   // dispatches to the active receiver backend
```

### 8.5 `fac_pwm_receiver` / `fac_ppm_receiver` — protocol backends

```c
/* PWM — up to 4 channels, one pin each */
void FAC_pwm_receiver_init(void);
void FAC_pwm_receiver_Callback(uint8_t edge, uint16_t GPIO_Pin);
void FAC_pwm_receiver_calculate_channel_value(uint8_t chNumber);   // no bounds check of its own

/* PPM — up to 8 channels multiplexed on CH1 */
void FAC_ppm_receiver_init(void);
void FAC_ppm_receiver_Callback(uint8_t edge);
void FAC_ppm_receiver_calculate_channels_values(void);
```

| Function | Description |
|---|---|
| `*_init` | Starts TIM2 and zeroes the timestamp state. |
| `FAC_pwm_receiver_Callback` | Called from the EXTI dispatcher. `edge` is `RISING`/`FALLING`; stores the TIM2 timestamp for the matching channel. |
| `FAC_pwm_receiver_calculate_channel_value` | Converts one channel's `t2 - t1` into normalised units and pushes it to `fac_std_receiver`. Ignores implausible widths. |
| `FAC_ppm_receiver_Callback` | Rising edges only; measures inter-pulse intervals and detects the frame sync gap. |
| `FAC_ppm_receiver_calculate_channels_values` | Converts **all 8** channels at once and pushes them. |

### 8.6 `fac_mapper` — output routing

```c
void FAC_mapper_apply_to_devices(void);
```

Reads the five mapper settings, updates only the referenced mix / special functions, converts their normalised outputs into device units and applies them. **Must be called every loop iteration** to keep outputs alive. Devices with link value `0` are actively disabled **every pass** (motors forced to speed 0, servo PWM off) — for motors this is a re-applied write, not a one-time default, so a motor that gets unmapped while spinning is actually stopped instead of freezing at its last commanded speed (issue #21).

**Link value validity** — only `100 … 109` (mix outputs) and `200 … 210` (special function outputs) decode to a real output, but the setting's `{min, max}` is a single `0 … 210` interval and cannot express the gap, so `110 … 199` reaches the mapper. The output accessors bounds-check the index themselves and return `FAC_VALUE_ZERO`, which makes an invalid link behave like "no output" instead of reading past the arrays — see issue #17.

### 8.7 `fac_mixes` — mix framework

```c
void        FAC_mixes_init(void);
void        FAC_mix_update(void);
void        FAC_mixes_update_mix_inputs(void);
void        FAC_mixes_update_mix_outputs(fac_value_t mix_output[]);
fac_value_t FAC_mixes_GET_input (uint8_t inputNumber);          // 0-based
int16_t     FAC_mixes_GET_param (uint8_t paramNumber);          // 0-based, since 2.2.0
fac_value_t FAC_mixes_GET_output(uint8_t outputNumber);         // 0-based
```

| Function | Description |
|---|---|
| `FAC_mixes_init` | Loads the active mix ID, the per-input channel/reversal settings and the 4 numeric parameters; zeroes inputs and outputs. Requires settings to be loaded first. |
| `FAC_mix_update` | Dispatches to the active mix's update function. Add a `case` here for each new mix. |
| `FAC_mixes_update_mix_inputs` | Refreshes all 6 inputs from the receiver, normalising `0…1000` → `-1000…+1000` with `FAC_math_from_range` and applying per-input reversal. The identity `input = 2×channel - 1000` holds exactly, so full travel is reachable at both ends and the stick centre `500` gives exactly `0` from the values cached by `init()`. Disabled inputs (channel `0`) become `FAC_VALUE_ZERO`. Called by the mix boilerplate. |
| `FAC_mixes_update_mix_outputs` | Copies a mix's local output array into the shared struct. **Must be called at the end of every mix update.** |
| `FAC_mixes_GET_input` / `_GET_output` | Read the shared normalised arrays. Both bounds-check the index and return `FAC_VALUE_ZERO` when it is out of range — the mapper can reach them with an invalid link value (issue #17). |

| `FAC_mixes_GET_param` | One of the 4 numeric parameters of the mix (`FAC_SETTINGS_CODE_MIX_PARAM1..4`, codes 33–36, the `u16` setting holds an `int16_t`). Out of range returns `0`. Since 2.2.0. |

The input channel, the reversal flag and the parameters are **cached at `init()`**, so changing any of them through USB takes effect on the next *apply*, not on the write itself.

### 8.8 `fac_functions` — special-function framework

```c
void        FAC_functions_init(void);
void        FAC_functions_update(uint8_t sFunctionID);
void        FAC_functions_update_input (uint8_t functionNumber);
void        FAC_functions_update_inputs(void);
void        FAC_functions_SET_output(uint8_t functionNumber, fac_value_t outputValue);
fac_value_t FAC_functions_GET_input (uint8_t functionNumber);
fac_value_t FAC_functions_GET_output(uint8_t functionNumber);
```

| Function | Description |
|---|---|
| `FAC_functions_init` | Loads each function's input channel from settings; zeroes inputs and outputs. |
| `FAC_functions_update` | Dispatches to the implementation for `sFunctionID` (an `FAC_SPECIAL_FUNCTIONS_ID` value). The three `DC_SERVO` IDs are declared but their function was never written — see issue #8. |
| `FAC_functions_update_input` | Refreshes **one** slot from the receiver, normalised to `[-1000, +1000]`; a disabled slot (input channel `0`) is reset to `FAC_VALUE_ZERO`, and an out-of-range index is ignored. This is what the function boilerplate calls: a special function has exactly one input, so refreshing all 20 slots was the same work repeated once per linked function. |
| `FAC_functions_update_inputs` | Loops `FAC_functions_update_input` over all 20 slots. **Currently has no caller** — the boilerplate no longer uses it. Kept on purpose for a future function that has to read slots other than its own; call it before reading them. |
| `FAC_functions_SET_output` | Where a function publishes its result. Ignores an out-of-range `functionNumber`. |
| `FAC_functions_GET_input` / `_GET_output` | Read the shared arrays. Both bounds-check the index and return `FAC_VALUE_ZERO` when it is out of range — the mapper can reach them with an invalid link value (issue #17). |

Implemented behaviours:

```c
void FAC_simple_tank_mix_update(void);                      // differential steering
void FAC_simple_tank_rate_mode_mix_update(void);            // gyro rate-mode tank, gated on arming channel / link detect
void FAC_direct_link_function_update(uint8_t sFunctionID);  // pass-through
```

### 8.9 `fac_motors` — DC motor outputs

```c
void FAC_motor_init(void);
void FAC_motor_set_speed_direction(uint8_t motorNumber, uint8_t dir, uint16_t speed);
void FAC_motor_set_brake_status(uint8_t motorNumber, uint8_t state);
void FAC_motor_enable_brake (uint8_t motorNumber);
void FAC_motor_disable_brake(uint8_t motorNumber);
void FAC_motor_is_reversed  (uint8_t motorNumber, uint8_t isReversed);
void FAC_motor_make_noise(uint16_t freq, uint16_t duration);   // blocking
```

| Function | Description |
|---|---|
| `FAC_motor_init` | **First call**: starts the soft-PWM engine at the configured frequency (`initDMApwm()`, which also zeroes the PWM buffer), binds pins, applies reversal/brake settings, forces all motors to speed 0 and writes that into the buffer. **Later calls** (from *apply settings*): does not re-clear the buffer — only re-applies reversal/brake, and if the frequency changed, retunes it through `FAC_DMA_pwm_change_freq()` alone. See issue #19. |
| `FAC_motor_set_speed_direction` | Sets and **immediately applies** direction (`FORWARD`/`BACKWARD`) and speed (`0 … MOTOR_SPEED_RESOLUTION-1`). `motorNumber` is 1–3. Reversal is applied internally. |
| `FAC_motor_set_brake_status` | Brake (`TRUE`) vs. coast (`FALSE`) mode. Takes effect on the next apply. |
| `FAC_motor_enable_brake` / `_disable_brake` | Convenience wrappers over the above. |
| `FAC_motor_is_reversed` | Sets the per-motor reversal flag. |
| `FAC_motor_make_noise` | Turns all three motors into a buzzer at `freq` Hz for `duration` ms, then restores the configured PWM frequency and stops the motors. **Blocking**; refreshes the watchdog internally. |

**How the buzzer actually works** — this is easy to misread. The tone is the **soft-PWM repetition rate itself**: `FAC_DMA_pwm_change_freq(freq)` sets `TIM1->ARR = TIMER_FREQ / (PWM_STEPS * freq) - 1`, so with `TIMER_FREQ = 48 MHz` and `PWM_STEPS = 1000` a `NOTE_C6 = 1047` gives `ARR = 44` → a PWM period of `1000 × 45 / 48 MHz = 0.9375 ms` ≈ 1067 Hz. The DMA keeps pushing that pulse train into the coils at 5 % duty until the frequency and speed are restored, so the note is heard **during the wait loop**, which runs ~1 ms per iteration because `HAL_Delay(0)` still waits for the next SysTick tick (`wait += uwTickFreq` in `stm32f0xx_hal.c`). The direction-toggling `while` below it only gets the leftover (≤ ~1 ms of a 125 ms note) and contributes essentially nothing. **Do not remove the wait loop** — it is what gives the note its length.

**Driver logic** — the H-bridges are driven **IN/IN**, not PH/EN, and the duty is *inverted* in brake mode:

| Mode | Forward | Reverse |
|---|---|---|
| Brake enabled | `pinB = MAX - speed`, `pinF = MAX` | `pinF = MAX - speed`, `pinB = MAX` |
| Coast enabled | `pinF = speed`, `pinB = 0` | `pinB = speed`, `pinF = 0` |

`FAC_motor_GET_direction`, `_GET_speed`, `_GET_reverse` and `_GET_brake_en` are declared in the header alongside the setters.

### 8.10 `fac_servo` — servo outputs

```c
void     FAC_servo_init(void);
void     FAC_servo_set_position(uint8_t servoNumber, uint16_t position);
void     FAC_servo_enable (uint8_t servoNumber);
void     FAC_servo_disable(uint8_t servoNumber);
void     FAC_servo_is_reversed(uint8_t servoNumber, uint8_t isReversed);
uint16_t FAC_servo_GET_position  (uint8_t servoNumber);
uint8_t  FAC_servo_GET_is_enable (uint8_t servoNumber);
uint8_t  FAC_servo_GET_is_reversed(uint8_t servoNumber);
```

| Function | Description |
|---|---|
| `FAC_servo_init` | **First call**: starts TIM3 CH3/CH4, applies frequency and per-servo min/max pulse settings, then **disables both servos** as a safety precaution. **Later calls** (from *apply settings*): always re-applies min/max pulse settings, but only retunes the frequency through `HAL_TIM_Base_Init()` (which restarts the timer counter mid-pulse) if the frequency setting actually changed, and does not touch the enable/disable state. See issue #19. |
| `FAC_servo_set_position` | Sets and applies position `0 … MAX_SERVO_VALUE`, mapped into the configured `[min_us, max_us]` pulse window. Reversal applied internally. |
| `FAC_servo_enable` / `_disable` | Enables/disables the PWM. Disabling writes `CCR = 0`, producing no pulse at all. |
| `FAC_servo_is_reversed` | Sets the reversal flag and re-applies. |
| `FAC_servo_GET_*` | Accessors, including `FAC_servo_GET_servo_freq()`. |

TIM3 is prescaled to **1000 ticks per millisecond**, so a pulse width in microseconds maps directly onto the CCR value at any frame rate; the period is recomputed as `(1000 × SERVO_RESOLUTION) / frequency`.

Position → pulse width is `CCR = min_us + (span × position) / MAX_SERVO_VALUE`, where `span = max_us - min_us`. The multiplication is done in **32 bit on purpose**: the widest configurable span (2800 µs) times the maximum position (999) is ≈ 2.8 M and does not fit in 16 bit. Note that `MAX_SERVO_VALUE` is parenthesised in the header precisely because it is used as a divisor here.

The mapper feeds this with `FAC_math_to_range(value, 0, MAX_SERVO_VALUE)` (`fac_mapper.c`), i.e. `position = (value + 1000) / 2 × 999 / 1000` over the normalised `-1000 … +1000`. Targeting `MAX_SERVO_VALUE` rather than `SERVO_POSITION_RESOLUTION` is what makes the map **uniform** over the travel: the earlier expression put `998`, `999` and `1000` all on position `999`, a three-value flat spot at the top that the clamp below was hiding. Full deflection therefore reaches exactly the configured `max_us`, and the centre `value = 0` lands on position `499` — half a step below mechanical centre, 0,05 % of travel, unavoidable for a 1000-step device with no exact middle.

The `FAC_servo_SET_position` clamp to `MAX_SERVO_VALUE` is **load-bearing, not defensive**: it is the divisor of the formula above, so a position of `1000` would produce a pulse beyond `max_us`.


### 8.11 `fac_adc` — analog front end

```c
HAL_StatusTypeDef FAC_adc_Init(void);
uint16_t FAC_adc_GET_resolution(void);
uint32_t FAC_adc_GET_Vref_in_uV(void);
uint16_t FAC_adc_get_raw_channel_value(uint8_t chNumber);
```

| Function | Description |
|---|---|
| `FAC_adc_Init` | Calibrates the ADC, starts a 3-channel DMA scan, then measures VREFINT (20 samples) against the factory calibration at `0x1FFFF7BA` to derive the true VDDA. Blocking (~250 ms). |
| `FAC_adc_GET_resolution` | Full-scale count, e.g. 4096 for 12-bit. |
| `FAC_adc_GET_Vref_in_uV` | Measured VDDA in microvolts — the basis of accurate voltage readings. |
| `FAC_adc_get_raw_channel_value` | Raw DMA sample. Index 0 = VBAT, 1 = ADC_AUX, 2 = VREFINT. ⚠ No bounds check. |

### 8.12 `fac_battery` — battery monitoring

```c
void     FAC_battery_init(void);
uint16_t FAC_battery_GET_voltage(void);
uint16_t FAC_battery_GET_cell_voltage(void);
uint8_t  FAC_battery_GET_type(uint16_t vbat);
void     FAC_battery_calculate_type(uint16_t vbat);
void     FAC_battery_SET_calibration_offset(int16_t offset);
int16_t  FAC_battery_GET_calibration_offset(void);
```

| Function | Description |
|---|---|
| `FAC_battery_init` | Zeroes the struct and sets the hardware divider ratio (7692 = 7.692:1 ×1000). |
| `FAC_battery_GET_voltage` | Pack voltage in **millivolts** (8.02 V → 8020), averaged over 5 samples, calibration offset applied. |
| `FAC_battery_GET_cell_voltage` | Voltage of a **single cell** in millivolts — pack voltage divided by the cell count detected at boot. On USB power (`BATTERY_TYPE_USB`) or on an unrecognised pack (`BATTERY_TYPE_NONE`) there is no valid cell count, so the divider falls back to 1 and the pack voltage is returned. |
| `FAC_battery_GET_type` | Recomputes and returns the cell count for the given pack voltage. |
| `FAC_battery_calculate_type` | Classifies `vbat` as USB (≈5.1 V ±tolerance, accounting for the diode drop) or as an *n*-cell pack, using 3.8 V nominal ±425 mV per cell. Unrecognised → `BATTERY_TYPE_NONE`. |
| `FAC_battery_SET_calibration_offset` / `_GET_` | Signed millivolt correction applied to every reading. |

Conversion: `mV = (VDDA_µV / adcResolution) × rawSample × dividerRatio / 1e6`.

### 8.13 `fac_imu` — motion sensing

```c
HAL_StatusTypeDef FAC_IMU_init(void);
void FAC_IMU_init_accelerometer(void);
void FAC_IMU_init_gyroscope(void);
HAL_StatusTypeDef FAC_IMU_GET_status(void);
uint8_t FAC_IMU_GET_is_initialized(void);      // TRUE once the init chain went through; says nothing about the last read
void    FAC_IMU_update(void);                  // the only call that touches the bus
int16_t FAC_IMU_GET_accel_raw(uint8_t axis);   // raw counts, axis is X_AXIS / Y_AXIS / Z_AXIS
int16_t FAC_IMU_GET_gyro_raw (uint8_t axis);
int32_t FAC_IMU_GET_accel_X_mg(void);          // milli g, 1 g = 1000
int32_t FAC_IMU_GET_accel_Y_mg(void);
int32_t FAC_IMU_GET_accel_Z_mg(void);
int32_t FAC_IMU_GET_gyro_X_mdps(void);         // milli deg/s, 1 dps = 1000
int32_t FAC_IMU_GET_gyro_Y_mdps(void);
int32_t FAC_IMU_GET_gyro_Z_mdps(void);

/* calibration — runs at arming, not at boot */
uint8_t FAC_IMU_calibrate(void);               // blocking ~400 ms, TRUE if it passed validation
uint8_t FAC_IMU_GET_is_calibrated(void);

/* levelled data, world frame: X forward, Y left, Z up */
int32_t FAC_IMU_GET_accel_level_raw(uint8_t axis);
int32_t FAC_IMU_GET_gyro_level_raw (uint8_t axis);

/* attitude */
int16_t FAC_IMU_GET_up(uint8_t axis);          // the calibrated up vector in body coords, scale 1000
int32_t FAC_IMU_GET_tilt_angle(void);          // binary angle, 0 = as armed, 2048 = flipped
uint8_t FAC_IMU_GET_is_upside_down(void);
int32_t FAC_IMU_GET_yaw_rate_mdps(void);       // true rate about the calibrated vertical

/* heading — OPT-IN: integrated only by these calls */
int32_t FAC_IMU_GET_heading(void);             // binary angle
void    FAC_IMU_RESET_heading(void);
```

> **Always check `FAC_IMU_GET_status() != HAL_ERROR` before using IMU data.** An init failure is non-fatal — the firmware keeps running without the IMU — so consumers must handle it.

**The read model is `update` then `GET`.** `FAC_IMU_update()` refreshes all six axes with a **single I²C transaction** and is the only function on the bus; every accessor afterwards is a plain field read and costs nothing. Three guards make it cheap to call unconditionally:

- it returns immediately until the whole init chain has completed, so a missing sensor is never addressed;
- a second call **inside the same millisecond** returns at once — no loss of freshness, since at the 416 Hz output data rate a new sample only lands every 2.4 ms. This is what lets any number of consumers in one loop pass share one transaction;
- after a failed read the sensor is marked `HAL_ERROR` and retried only **once a second**, so a sensor that dropped off the bus cannot spend a blocking timeout on every loop pass.

A failed read leaves the previous values in place, so `FAC_IMU_GET_status()` is what distinguishes fresh data from stale.

**Units.** Accelerometer ±16 g at 416 Hz, gyroscope ±2000 dps at 416 Hz. `_mg` costs one division per call; `_mdps` costs **none** — the sensitivity is a whole 70 mdps per count, which is why milli-degrees and not degrees. A mix is usually better off with `_raw` plus `FAC_math_from_range`, which normalises without paying for an intermediate unit. There are **no floats left in this module**.

> Gyro full scale is ±2000 dps ≈ **333 RPM**: fast enough for stabilisation or self-righting, but a melty brain saturates it long before its working speed. The usual way round is centripetal acceleration (`ω = √(a/r)`), which is bounded in turn by the ±16 g accelerometer and by how far from the spin axis the IMU sits.

#### Calibration and the level frame

`FAC_IMU_calibrate()` is called from the **arming gate** ([§4](#4-main-loop-and-operating-states)), never at boot. It blocks ~400 ms (the watchdog is refreshed inside the driver), runs **one** attempt, and does two things at once from a single `LSM6DS3_measure_still()` window:

1. **Zeroes the gyroscope** — the offsets are the negated per-axis mean.
2. **Establishes the orientation** — three orthonormal basis vectors expressed in **body** coordinates on the `FAC_IMU_UNIT_SCALE` (1000) scale, right-handed, `X = forward`, `Y = left`, `Z = up`:

```
up      = normalize(accel_mean)                  /* a MEMS accelerometer at rest reads +1 g on the
                                                    axis pointing upwards, so the measured vector
                                                    already points up and is not negated */
forward = normalize(Xbody - (Xbody · up) · up)   /* body +X projected on the horizontal plane */
left    = up × forward                           /* check: forward=(1,0,0), up=(0,0,1) -> left=(0,1,0) */
```

When `|up.x| > IMU_CALIBRATION_VERTICAL_LIMIT` (900, i.e. body +X within ~26° of vertical) the projection collapses and **body +Y** becomes the reference for `forward` instead. That is a real mounting, not a theoretical case: a FAC bolted to a side wall.

> **What a wrong "up" sign would break is not what you would expect.** The sign appears **twice** on the accelerometer path and cancels: a sensor reporting `−s` would also make the calibration store `up = −u`, and the projection then gives `(−u)·(−s) = u·s`. `forward` is invariant too, since its projection term `(X·up)·up` holds `up` twice. So the tilt angle, `is_upside_down` and the levelled accelerometer Y and Z would all still be correct — only `up` and `left` come out negated, which is this same frame turned 180° about `forward`. **The gyroscope is what pays**: an accelerometer convention does not negate it, so there is no second sign to cancel against and `FAC_IMU_GET_yaw_rate_mdps()`, with the heading built on it, runs backwards. It cannot be auto-detected either — a board at rest reading `(0, 0, +1 g)` is indistinguishable from an upside-down one under the opposite convention — so the datasheet decides, not the data.

**`IMU_ACCEL_SIGN`** (`config.h`, `+1` by default) is the escape hatch if a board ever turns out to be populated with a part answering with the opposite sign. It is applied **at the source** — inside `FAC_IMU_GET_accel_raw()`, which every consumer including the telemetry goes through, plus the equivalent step in `FAC_IMU_calibrate()` for the still-measure mean, which comes straight from the driver. Verified over 4950 attitudes: an inverted board with `IMU_ACCEL_SIGN = -1` produces output **identical to the last count** to a standard board with `+1`, on every levelled value, the tilt, the yaw rate and the flip flag.

> ⚠ **Do not "fix" the sign by negating `up` inside `FAC_IMU_BUILD_frame()` instead.** That breaks the pairing described above and leaves a single, uncancelled negation: the levelled Z comes out inverted and `is_upside_down` reads `TRUE` while the robot is the right way up (measured: levelled Z = `−999` for an upright robot). The correction has to sit where the reading enters, not where the frame is built.

**Validation** — the measurement is applied only if every gyro span is below `IMU_CALIBRATION_MAX_GYRO_SPAN` (the robot did not rotate), every accel span is below `IMU_CALIBRATION_MAX_ACCEL_SPAN` (it was not being carried), the accelerometer magnitude lands inside `[IMU_CALIBRATION_ACCEL_MIN, IMU_CALIBRATION_ACCEL_MAX]` ≈ 0.8 g … 1.2 g, and every component is within `IMU_CALIBRATION_ACCEL_LIMIT`. That last one is **not** a taste threshold: three full-scale squares sum to 3.2×10⁹ and overflow `int32_t`, so it is the overflow guard and is checked **before** squaring. All five live in `config.h` and are **starting points to be verified on hardware**.

> **On any failure — a failed read, a failed validation, a degenerate geometry — nothing changes.** The previous offsets are restored and the previous frame is left alone. This is what makes a mid-match re-arm safe: an attempt made while the robot is moving or upside down cannot destroy a good calibration it already has.

**Two physical limits are structural** and the API is shaped around them rather than hiding them:

- **Yaw is unobservable from gravity.** A stationary accelerometer fixes only roll and pitch; rotating about the vertical does not change the reading by one count, and this board has no magnetometer. So there is no absolute heading — `FAC_IMU_GET_heading()` is *integrated* from the yaw rate and **drifts** (order of 0.5–2 °/s with a good calibration), and its origin is "where the front of the board pointed at the last calibration", stable for the whole run but not a compass bearing.
- **An accelerometer bias cannot be calibrated from a single pose** — a bias and a tilt produce the same reading. Nothing here pretends to. What replaces it, and what was actually needed, is the level frame: it removes the apparent offset caused by a tilted mounting.

**Uncalibrated, the frame is the identity**, so the levelled accessors return the board's own axes — a defined, harmless fallback rather than zeros or garbage. Levelled data is only *meaningful* once `FAC_IMU_GET_is_calibrated()` is true.

| Function | Description |
|---|---|
| `FAC_IMU_calibrate` | One attempt. `TRUE` if it passed. Also resets the heading, whose origin belongs to this calibration. Returns `FALSE` immediately if the sensor never came up. |
| `FAC_IMU_GET_accel_level_raw` / `_gyro_level_raw` | Raw counts projected on the calibrated frame. **`int32_t`, not `int16_t`**: a projection preserves the vector magnitude, which reaches `32767·√3` and does not fit 16 bit. Needs a preceding `FAC_IMU_update()`, exactly like the body accessors. |
| `FAC_IMU_GET_up` | One component of the measured vertical in body coordinates, scale 1000. `(0, 0, 1000)` is a board mounted flat. |
| `FAC_IMU_GET_tilt_angle` | Binary angle in `[0, 2048]` between the current specific force and the calibrated vertical: `0` = the attitude it was armed in, `1024` = on its side, `2048` = upside down. An accelerometer angle, so it says nothing during an impact. |
| `FAC_IMU_GET_is_upside_down` | Tilt past 90°. Implemented as the **sign of the levelled Z**, which is exactly that test at no trigonometric cost. No hysteresis — a mix switching on it must add its own or it chatters on an edge. |
| `FAC_IMU_GET_yaw_rate_mdps` | The Z component of the levelled gyro × 70. **The concrete win of the whole feature**: the true yaw rate whatever the mounting angle, instead of a gyro Z that is wrong the moment the board is not flat. |
| `FAC_IMU_GET_heading` / `_RESET_heading` | See below. |

**Laziness is a requirement, not an optimisation.** Nothing here costs anything to a robot whose mix does not use the IMU:

- `FAC_IMU_update()` is **unchanged** — one burst read and three guards. It projects nothing.
- The projections happen **inside the accessors** and are cached against `last_update_tick`, so the nine multiplies and three divisions are paid at most once per sensor read however many accessors ask. Accel and gyro have **separate** caches, so a mix wanting only the yaw rate does not pay for the accelerometer.
- A successful calibration invalidates both caches, since whatever was in them was projected on the old frame.

**The heading integrator lives inside `FAC_IMU_GET_heading()`**, not in the loop. Each call integrates the current yaw rate over the time since the previous call and returns a binary angle; a mix calling it every pass gets a correct integral, a firmware where nobody calls it pays exactly zero. The accumulator is in **micro-degrees** because `mdps × ms` lands there exactly, with no scaling and no division, and is kept inside `[0, 360000000)` by conditional add/subtract instead of a modulo (a library call on a core with no divider). Three cases **resynchronise the timestamp instead of integrating**, because one rate sample says nothing about the interval it would be multiplied by: the first call, any call while the status is `HAL_ERROR`, and a gap longer than `FAC_IMU_HEADING_MAX_GAP` (100 ms). That last hole is real — the whole mix chain stops running while the robot is disarmed. `FAC_IMU_RESET_heading()` zeroes the accumulator and resynchronises; a heading-hold mix calls it whenever the pilot commands a turn.

### 8.14 `Libraries/LSM6DS3` — IMU driver

```c
HAL_StatusTypeDef LSM6DS3_init(LSM6DS3 *obj, I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef LSM6DS3_init_accel(LSM6DS3 *obj);
HAL_StatusTypeDef LSM6DS3_init_gyro (LSM6DS3 *obj);
HAL_StatusTypeDef LSM6DS3_update_all_values(LSM6DS3 *obj);               // both sensors, one transaction
HAL_StatusTypeDef LSM6DS3_update_accelerometer_all_values(LSM6DS3 *obj);
HAL_StatusTypeDef LSM6DS3_update_gyroscope_all_values    (LSM6DS3 *obj);
HAL_StatusTypeDef LSM6DS3_measure_still(LSM6DS3 *obj, LSM6DS3_still_measure *out);
void              LSM6DS3_SET_gyro_offsets(LSM6DS3 *obj, const int16_t offsets[LSM6DS3_AXIS_NUMBER]);
```

The driver is a **pure register interface**: it stores raw counts in `accel[]` / `gyro[]` and performs no unit conversion at all — that belongs to `fac_imu`, which owns the sensitivity constants' meaning. Every function returns a `HAL_StatusTypeDef` and **every caller must check it**: an unverified read leaves the previous values in place and looks exactly like a sensor standing still.

`LSM6DS3_init` accepts **either** `WHO_AM_I` value — `0x69` (LSM6DS3) or `0x6A` (LSM6DS3TR-C), which share the register map used here — and stores the one that answered in `obj->who_am_i` for diagnosis. It returns `HAL_ERROR` when nothing answers or when the id is neither. It then sets `BDU` and `IF_INC` in `CTRL3_C`; **both bits are load-bearing** — `IF_INC` is what makes a burst read return consecutive registers instead of the same one repeatedly, and `BDU` is what keeps a multi-byte read from straddling two samples. It does **not** call `HAL_I2C_Init`: the bus is shared with the EEPROM and brought up once by `MX_I2C1_Init`.

The gyro and accelerometer output registers are contiguous (`0x22`…`0x2D`), which is what lets `LSM6DS3_update_all_values` fetch **twelve bytes, both sensors, all six axes, in one transaction**.

`LSM6DS3_measure_still` is the **measurement primitive the calibration is built on, and it decides nothing** — keeping the driver a pure register interface. It takes 128 samples with **one 12-byte burst read each**, so the gyroscope and the accelerometer are averaged over the very same window at no extra cost on the bus (the offset loop it replaced read the gyro block alone, which is what used to make an accelerometer mean an extra transaction rather than a free by-product). It fills a `LSM6DS3_still_measure`:

```c
typedef struct LSM6DS3_still_measure {
    int16_t  gyro_mean [LSM6DS3_AXIS_NUMBER];   /* raw counts, average over the window */
    int16_t  accel_mean[LSM6DS3_AXIS_NUMBER];
    uint16_t gyro_span [LSM6DS3_AXIS_NUMBER];   /* max - min per axis, the motion detector */
    uint16_t accel_span[LSM6DS3_AXIS_NUMBER];
} LSM6DS3_still_measure;
```

The **spans** are what make the measurement judgeable: a mean alone cannot tell a robot standing on a floor from one being carried across the arena. Whether the window was still enough, and what the numbers mean, is `fac_imu`'s decision ([§8.13](#813-fac_imu--motion-sensing)).

The averages are **true averages** accumulated on `int32_t` and divided once at the end — not the `average = (average + sample) / 2` pattern, which is an exponential filter whose residual noise is that of three readings whatever the sample count (issue #22). 128 is a power of two so the division folds to a shift instead of an `__aeabi_idiv`. The call blocks ~400 ms, refreshes the IWDG in its loop, and requires the robot to stand still. It **zeroes `gyro_offsets[]` first**, so what it measures is the bare sensor and not what a previous calibration already corrected; on any failed read it returns `HAL_ERROR` and leaves them at zero, since half an average would be subtracted from every later reading — putting the previous ones back is the caller's decision, and `FAC_IMU_calibrate()` does exactly that.

`LSM6DS3_SET_gyro_offsets` installs the per-axis corrections the update functions add to every reading — summed on `int32_t` and saturated back, so a reading near the negative full scale plus a negative offset cannot wrap into a large positive one. They are **corrections, not measurements**: the caller passes the *negated* mean.

### 8.15 `Libraries/DMApwm` — soft-PWM engine

```c
void    initDMApwm(uint16_t freq);
uint8_t setDMApwmDuty(GPIO_TypeDef *port, uint16_t pin, uint16_t duty);
void    FAC_DMA_pwm_change_freq(uint16_t freq);
```

Generates PWM on **all six motor pins simultaneously** by DMA-ing a 1000-word bit-pattern buffer into `GPIOA->BSRR`, paced by TIM1 update events. No timer channels are consumed, so any GPIO can be a PWM pin — but:

> **Only port A is supported.** The port-B buffer exists in the source but is commented out; `setDMApwmDuty` returns `0` for any other port.

| Function | Description |
|---|---|
| `initDMApwm` | Sets the timer period for `freq`, starts TIM1 and the DMA stream, zeroes the buffer. |
| `setDMApwmDuty` | Rewrites the bit pattern for one pin. `duty` is `0 … PWM_STEPS-1`. Returns `1` on success, `0` if the port is unsupported. |
| `FAC_DMA_pwm_change_freq` | Changes the frequency on the fly by rewriting `ARR` — this is how tone generation works. |

Frequency relation: `ARR = TIMER_FREQ / (PWM_STEPS × freq) - 1`, with `TIMER_FREQ` = 48 MHz and `PWM_STEPS` = 1000.

### 8.16 `jingles` — startup melodies

```c
void FAC_jingle_simple_scale(void);
void FAC_jingle_Tequila(void);
void FAC_jingle_Tequila_long(void);
void FAC_jingle_neverGiveYouUp(void);
```

Melodies played through the motor coils via `FAC_motor_make_noise`. All are **blocking** and only suitable at boot. Note frequencies come from `jingles/notes.h`; new melodies can be generated with `TOOLS/FAC_jingle_composer.html` in the parent repository.

### 8.17 USB CDC

```c
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
```

Returns `USBD_BUSY` if the previous transfer has not completed — **the firmware does not retry**, so a response can be silently dropped if the host polls faster than the device drains.

### 8.18 `fac_math.h` — normalized integer math primitives

Header-only (`static inline`), no makefile regeneration needed. This is the integer math a mix or special function is meant to be built out of instead of arbitrary C — **no floats anywhere in the mix/function/mapper chain**, since the M0 has no FPU and every float op is a software library call.

```c
typedef int32_t fac_value_t;
#define FAC_VALUE_MAX  1000
#define FAC_VALUE_MIN  (-1000)
#define FAC_VALUE_ZERO 0
```

The `±1000` scale is not arbitrary: it equals `RECEIVER_CHANNEL_RESOLUTION`, `MOTOR_SPEED_RESOLUTION` and `SERVO_POSITION_RESOLUTION`, so conversions at both ends of the chain are exact. **Integer division truncates toward zero** (`-7/2` is `-3`, not `-4`) — anything simulating this math off-device (e.g. a future browser-based mix editor) must use `Math.trunc`, never `Math.floor`, to stay bit-identical.

**1) Normalized values** — operate on `[-1000, +1000]` and always saturate:

```c
fac_value_t FAC_math_clamp (fac_value_t v);                                   // 0 divisions
fac_value_t FAC_math_abs   (fac_value_t v);                                   // 0
fac_value_t FAC_math_add   (fac_value_t a, fac_value_t b);                    // 0
fac_value_t FAC_math_sub   (fac_value_t a, fac_value_t b);                    // 0
fac_value_t FAC_math_mul   (fac_value_t a, fac_value_t b);                    // 1  — a*b/1000
fac_value_t FAC_math_scale (fac_value_t v, int32_t percent);                  // 1  — v*percent/100, |percent| <= 10000
fac_value_t FAC_math_min   (fac_value_t a, fac_value_t b);                    // 0
fac_value_t FAC_math_max   (fac_value_t a, fac_value_t b);                    // 0
fac_value_t FAC_math_blend (fac_value_t a, fac_value_t b, fac_value_t weight); // 1  — weight 0=all a, 1000=all b
fac_value_t FAC_math_deadzone(fac_value_t v, fac_value_t size);               // 1  — ignores the first `size` units of travel, restretches the rest
fac_value_t FAC_math_expo  (fac_value_t v, fac_value_t amount);               // 3  — RC expo, cubic blend, amount 0=linear .. 1000=full cubic
int32_t     FAC_math_to_range  (fac_value_t v, int32_t out_min, int32_t out_max); // 1  — -1000..+1000 -> out_min..out_max
fac_value_t FAC_math_from_range(int32_t x, int32_t in_min, int32_t in_max);       // 1  — in_min..in_max -> -1000..+1000, 0 if the range is empty
```

**2) Raw fixed point** — the whole `int32_t` range, does **not** saturate. For gyro/accel processing, where clamping to 1000 early would throw the signal away; normalize at the end with `FAC_math_from_range`:

```c
int32_t FAC_math_mul_scaled(int32_t a, int32_t b, int32_t scale); // 1 division — a*b/scale, 0 if scale is 0
int32_t FAC_math_div_scaled(int32_t a, int32_t b, int32_t scale); // 1 division — a*scale/b, 0 if b is 0
int32_t FAC_math_clamp_to  (int32_t v, int32_t min, int32_t max); // 0 divisions
int32_t FAC_math_sqrt      (int32_t v);                           // 0 divisions, but 16 steps — see below
```

`FAC_math_sqrt` is **exact**, unlike the trigonometry below it: it returns the largest `r` with `r*r <= v`, i.e. the real square root truncated toward zero, and `0` for a negative `v`. Verified against a reference over 439 116 values — every integer up to 300 000 plus the neighbourhood of **every** perfect square across the whole `int32_t` range — with no disagreement. It is implemented by the binary restoring method (shift, compare, subtract only), so it emits **no library call whatsoever**, not even `__aeabi_idiv`; it is not free either, since it always walks 16 steps, so budget it like a couple of divisions.

> **Scaling is the caller's job.** `sqrt(x × scale)` is `sqrt(x) × sqrt(scale)`, so a root taken of a scaled value comes back on **half** the scale. To keep the result on the scale the input was in, multiply the input by that scale once more before calling. The catch is the `int32_t` ceiling: after that pre-multiplication the argument must still fit, i.e. stay under ~2×10⁹ — which is exactly where a caller has to choose its units. For the centripetal speed of a melty brain (`ω = √(a/r)`), milli-radians per second overflow and centi-radians per second do not.

**3) Angles and trigonometry** — a full turn is `FAC_ANGLE_TURN` = 4096 units (so wrapping is one `AND`, not a modulo); no lookup table, polynomial approximations instead:

```c
int32_t     FAC_math_angle_wrap(int32_t angle);        // 0 divisions
fac_value_t FAC_math_sin(int32_t angle);                // 4 divisions
fac_value_t FAC_math_cos(int32_t angle);                // 4 (calls sin with a quarter-turn offset)
int32_t     FAC_math_atan2(int32_t y, int32_t x);        // 6 divisions — full turn, 0 when x=y=0
```

Measured against the real functions over a whole turn: `sin`/`cos` within 2 units out of 1000 (0.2 %) and exact at the quadrant points; `atan2` within 2 angle units, i.e. 0.18°. These three are approximations; `FAC_math_sqrt` in group 2 is not — it is exact.

**Cost model**: the M0 has no hardware divider and no long multiply, so the compiler cannot fold a constant `/1000` into a multiply-and-shift — even that becomes an `__aeabi_idiv` call. The division counts above are exact for each primitive; `clamp`/`abs`/`add`/`sub`/`min`/`max`/`clamp_to`/`angle_wrap` cost none, which is why a mix built only out of those (the simple tank mix, for instance) costs **no division at all**. `sqrt` is the one entry not to read as a cost: it pays no division but is not free, being a fixed 16 iterations.

---

### 8.19 `fac_debug_utils` — on-target profiling

```c
void     FAC_debug_utils_crono_init (void);
void     FAC_debug_utils_crono_start(void);
uint16_t FAC_debug_utils_crono_stop (void);   // elapsed microseconds, 0 on overflow
```

Compiled only when `DEBUG_UTILS` and `FUNCTION_CLONOMETER` are defined in `config.h`, which are themselves inside `#ifdef DEBUG` — a Release build contains none of this.

A stopwatch built on **TIM6**, configured by CubeMX as a free-running 16-bit counter at 1 MHz, so **one tick is 1 µs** and the longest interval it can measure is **65 535 µs**. `crono_start()` stops any measurement still running, clears the counter *and the update flag*, then starts the timer; `crono_stop()` reads the counter, stops the timer, and returns the elapsed time — or **`0` if TIM6 overflowed**, meaning the block took longer than 65.5 ms. Clearing the update flag on every start is what keeps a single overflow from poisoning every later measurement.

| Function | Description |
|---|---|
| `FAC_debug_utils_crono_init` | Stops and clears TIM6. Called once from `FAC_app_init()`. |
| `FAC_debug_utils_crono_start` | Begins a measurement. **Not reentrant** — there is one counter, so a measurement started inside another one resets it and both results are wrong. |
| `FAC_debug_utils_crono_stop` | Ends it and returns microseconds, `0` on overflow. |

**How it is used.** The measurement points live in the code they measure, each behind its own switch in `config.h` (`CRONOMETER_ENTIRE_FAC_APP`, `CRONOMETER_FAC_APP`, `CRONOMETER_FAC_MAPPER`), and write into `static volatile uint16_t` file-scope variables meant to be watched live from the debugger. `volatile` is not about concurrency here: without it, `-O3` deletes a variable that is only ever written. A compile-time check in `config.h` counts how many switches are enabled and raises `#error` on more than one, since nesting two measurements silently corrupts both.

Each block accumulates into plain locals and publishes to the `volatile` variables only at the end of the function, so a live-watch read never catches a value mid-update. The totals are **sums of the measured parts**, not a single enclosing measurement — the counter cannot do both at once — and every part carries the few microseconds of `start`/`stop` overhead.

This module is what produced the numbers behind the optimization work: it is how the soft-PWM buffer rewrite was identified as 56 % of the mapper, rather than guessed at.

---

## 9. USB protocol reference

Virtual COM port (CDC). The host sends a small command packet; the device answers. **Multi-byte values are big-endian on the wire** (MSB first), while the MCU is little-endian — conversions are explicit in `FAC_settings_uint16_to_bytes()` and `FAC_settings_bytes_to_uint16()`, which are exact inverses, so callers hand the wire bytes over in order without swapping.

### Command codes (`enum FAC_USB_COMMAND_CODE`)

| Code | Name | Host sends | Device replies |
|---|---|---|---|
| 0 | `READ_VALUE` | `[0, code]` | `[0, code, valMSB, valLSB]` |
| 1 | `READ_RANGE` | `[1, code]` | `[1, code, minMSB, minLSB, maxMSB, maxLSB]` |
| 2 | `WRITE` | `[2, code, valMSB, valLSB]` | `73` (ack) |
| 3 | `PING` | `[3]` | `73` (ack) |
| 4 | `TELEMETRY_REQUEST` | `[4]` | 34-byte telemetry packet (27 bytes up to 2.0.x) |
| 5 | `TELEMETRY_RESPONSE` | — | (marker byte of the telemetry packet) |
| 6 | `SAVE_TO_EEPROM` | `[6]` | `73` (ack) |
| 7 | `APPLY_SETTINGS` | `[7]` | `73` (ack) |
| 8 | `BOOTLOADER` | `[8, 0, 0, 0]` query / `[8, 1, 'B', 'L']` enter | query: `[8, protocol, blVerMSB, blVerLSB]` (all `0` without bootloader); enter: `73`, then reset into the bootloader |

`WRITE` only updates RAM. `SAVE_TO_EEPROM` persists; `APPLY_SETTINGS` re-runs `FAC_app_init_all_modules()` so changes take effect without a reboot. The ack byte is `73` (`0x49`).

`BOOTLOADER` (from 2.1.0) reads the bootloader information block at `0x080000C0` for the query; with the key `'B','L'` it writes the "stay" request into the block shared with the bootloader (`0x200000C0`, survives a reset) and resets. A wrong key gets no reply. Firmware without the command (2.0.x) never answers, which is how the FAC Tool knows an update needs the DFU recovery.

### Telemetry packet (34 bytes)

| Offset | Size | Content |
|---|---|---|
| 0 | 1 | `FAC_USB_COMMAND_TELEMETRY_RESPONSE` (5) |
| 1–16 | 16 | Channels 1–8, 2 bytes each, MSB first |
| 17–18 | 2 | Pack voltage in mV |
| 19 | 1 | Battery type: 0 = USB, 1–4 = cells, 5 = unknown |
| 20 | 1 | FAC state: 0 = DISARMED, 1 = NORMAL, 2 = CUTOFF, 3 = NO_LINK (`TELEMETRY_STATE_NO_LINK`: DISARMED *because* the receiver link is lost — a wire-only value, the state machine is in `FAC_STATE_DISARMED`) |
| 21–22 | 2 | Accel X in mg (**signed**) |
| 23–24 | 2 | Accel Y in mg (**signed**) |
| 25–26 | 2 | Accel Z in mg (**signed**) |
| 27–28 | 2 | Gyro X in 0.1 dps (**signed**) |
| 29–30 | 2 | Gyro Y in 0.1 dps (**signed**) |
| 31–32 | 2 | Gyro Z in 0.1 dps (**signed**) |
| 33 | 1 | IMU status: bit 0 `WORKING`, bit 1 `CALIBRATED`, bits 2–7 reserved (sent as 0) |

Bytes 27–33 were added in **2.1.0** and are appended, so the first 27 bytes are exactly the packet a 2.0.x board sends; the FAC Tool chooses the length it expects from `FIRMWARE_VERSION` (code 62). The command and the version number are unchanged.

- **Accel and gyro are the levelled values**, the ones a mix works with: calibration offsets applied and projected on the world frame built by the arming calibration (`FAC_IMU_GET_accel_level_raw()` / `_gyro_level_raw()`) — X forward, Y left, **Z truly vertical whatever the mounting**, positive rotation counter-clockwise looking from the tip of the axis. A still robot reads accel `(0, 0, +1000)` and gyro Z is the real yaw rate. **Before the first calibration** (`CALIBRATED` clear) the frame is the identity, so they are the board's own axes (X towards the front edge, opposite the USB; Y left; Z towards the component side). Up to the first release with this change they were the body axes in every case.
- Accel is `level_raw × 488 / 1000` mg, gyro is `level_raw × 70 / 100` (0.1 dps), both **saturated to `int16_t`**: a levelled axis is a projection and can exceed a single sensor axis full scale (`±22937` for the gyro) when two axes are saturated.
- `WORKING` = `FAC_IMU_GET_is_initialized() && FAC_IMU_GET_status() == HAL_OK`, evaluated **after** the `FAC_IMU_update()` of the same request, so it describes the values in this packet. `CALIBRATED` = `FAC_IMU_GET_is_calibrated()`. The bit masks are `TELEMETRY_IMU_STATUS_*` in `fac_settings.h`.
- With `WORKING = 0` accel and gyro are **sent as 0**: a dead sensor keeps its last reading, which would otherwise look like a robot standing perfectly still.

> Keep this table, the comment above `FAC_settings_USB_SEND_telemetry()`, and the FAC Tool in sync.

With `IM_TESTING_FAC_TOOL` defined, all telemetry fields are **simulated** (channels ramp, voltage cycles through 1S–4S values, state cycles, accel ramps, gyro ramps on `-500…499` tenths of dps, IMU status fixed at `0x03`) so the tool can be developed without a robot.

---

## 10. Extending the firmware

> For the full contract a **generated** mix or special function has to respect — the value scale, the immutable boilerplate, every callable primitive with its cost and range limits, the sensor and state/time API, and the registration problem — see [README_MIX_EDITOR_API.md](README_MIX_EDITOR_API.md). It is written for the planned graphical mix/function editor, but it is the authoritative reference for a hand-written mix too.

### Adding a mix

Templates: `Core/{Src,Inc}/FAC_Code/mixes_functions/mixes/fac_template_mix.{c,h}.template`. A **9-step recipe** is in the header comment of `fac_simple_tank_mix.c` — follow it literally; the numbered markers show exactly where to edit. Summary:

1. Copy and rename both template files; update the include guards.
2. Add an ID to `enum FAC_MIXES_ID` in `fac_mixes.h` (before `FAC_MIX_LAST`).
3. Add a `case` in `FAC_mix_update()` and the `#include` in `fac_mixes.c`.
4. Document your inputs/outputs with `#define INPUT_*` / `OUTPUT_*` names.
5. Write your logic between the `/* INSERT YOUR CODE HERE */` markers only — the surrounding boilerplate (input fetch, clamping, write-back) must stay.

The `max` of `FAC_SETTINGS_CODE_ACTIVE_MIX` tracks `FAC_MIX_LAST-1` automatically.

### Adding a special function

Same idea; templates under `.../functions/`, recipe in the header of `fac_direct_link_function.c`. If the function is meant to be usable several times, add several consecutive IDs with `1ST`/`2ND`/… suffixes and group their `case` labels without `break` except on the last.

### Adding a setting

Append to `enum FAC_SETTINGS_CODE` **before** `FAC_SETTINGS_CODE_LAST`, append the matching `{code, default, min, max}` row in the same position in `settings[]`, and consume it in the relevant module's `init()` (so that *apply settings* picks it up).

> **Never insert a code in the middle.** The FAC Tool addresses settings by numeric code and the EEPROM address is `code*2`, so inserting shifts every later setting and silently corrupts stored configurations.

### Adding a receiver protocol

Add a `RECEIVER_TYPE_*` entry, then handle it in the three `switch` statements: `FAC_std_reciever_init()`, `FAC_std_receiver_GET_channel()` and `HAL_GPIO_EXTI_Callback()`. Your backend pushes decoded values through `FAC_std_receiver_new_channel_value()`. `NRF24` and `ELRS` are reserved placeholders — the hardware supports ELRS but it is not implemented.

### Build note

Adding a new `.c` file requires regenerating the STM32CubeIDE build files (`Debug/**/subdir.mk`), otherwise it is silently not compiled. See [CLAUDE.md](CLAUDE.md).

---

## 11. Known issues

Found while documenting the code. Numbering is kept stable, so entries move to [11.1 Fixed](#111-fixed) or [11.2 Withdrawn](#112-withdrawn-not-bugs) instead of being renumbered. The same list is tracked in [CLAUDE.md](CLAUDE.md).

What remains open is one enum entry whose feature was never written; everything else is closed — including #19–#21 and #30, found from live reports rather than from reading the code, and #22–#29, found during the IMU pass that converted that module to integers:

| # | Severity | Location | Issue |
|---|---|---|---|
| 8 | **Not a defect** | `fac_functions.c` | `FAC_SPECIAL_FUNCTION_DC_SERVO_1ST/2ND/3RD` are declared in the enum and reachable via the mapper (`200+8` … `200+10`), but have no `case` in `FAC_functions_update()`, so they output a constant `FAC_VALUE_ZERO`. The DC-servo function was simply never implemented — this is a feature to write, not a bug to fix. The read stays in bounds (the outputs array holds 20 entries). |

### 11.1 Fixed

| # | Severity | Location | Issue | Fix |
|---|---|---|---|---|
| 1 | **High** | `fac_std_receiver.c` `FAC_std_receiver_is_connected()` | The round-robin index reached `0` once every 9 calls, because the `if (channelToCheck == 0) channelToCheck++` guard corrected the *previous* value while the check used the *new* one. `FAC_std_receiver_GET_channel(0)` then read `channels[-1]`, and in PWM mode also called `FAC_pwm_receiver_calculate_channel_value(0)` — which reads `channels_t2[-1]`, i.e. `channels_t1[3]`, and on a passing range check writes `receiver.channels[-1]`, `pwmReceiver.channels_t1[-1]` and zeroes CH4's rising-edge timestamp. Garbage in the adjacent word could make the board report "receiver connected" and arm without an RC link. | The index now cycles with `channelToCheck = (channelToCheck % RECEIVER_CHANNELS_NUMBER) + 1`, which can only produce `1 … RECEIVER_CHANNELS_NUMBER`. `FAC_std_receiver_GET_channel()` additionally returns `0` for any `chNumber` outside that range, before touching any backend. |
| 2 | **High** | `fac_battery.c` `FAC_battery_GET_cell_voltage()` | Returned `battery.voltage` (pack) instead of `single_cell_voltage`, and `FAC_battery_calculate_cell_voltage()` never divided by the cell count — so `single_cell_voltage` was write-only dead state. Low-battery detection compared the pack voltage against a per-cell threshold (clamped to 2800…4000 mV), so on 2S and above **low battery could never trigger**: a 2S at 3.4 V/cell reads 6800 mV, well above a 3400 mV threshold. | `FAC_battery_calculate_cell_voltage()` now divides the pack voltage by the cell count held in `battery.type`, falling back to a divider of 1 when the type is `BATTERY_TYPE_USB` (value 0 — would be a division by zero) or `BATTERY_TYPE_NONE`. The getter returns `battery.single_cell_voltage`. `fac_app.c` renamed its local to `vcell` and now feeds both the low-battery and the cut-off comparisons with it. |
| 3 | **High** | `LSM6DS3.h` / `fac_imu.h` | `int16_t gyro_offsets[]` was a flexible array member, so it contributed 0 to `sizeof(LSM6DS3)` (28 bytes) and had no storage — yet `LSM6DS3` is embedded **by value** inside `Gyro`. Verified against the committed build: `gyro` sat at `0x200003e0` with `sizeof(Gyro) == 0x20`, `gyro_status` at offset 28, and `.bss.motors` immediately after at `0x20000400`. `LSM6DS3_calculate_offset()` (the offset loop of the time, since replaced by `LSM6DS3_measure_still()`) stored `[0]`→bytes 28-29 (**over `gyro_status`**), `[1]`→30-31 (padding), `[2]`→32-33 (**past `gyro`, onto the low half-word of `motors[0]`, the Motor 1 pointer**). Latent only by luck of init ordering: `FAC_IMU_GET_status()` is read before the calibration and `FAC_motor_init()` reassigns `motors[0]` right after it. Also a C99/C11 constraint violation (§6.7.2.1p3) that GCC accepts silently. | The array is now sized: `int16_t gyro_offsets[LSM6DS3_AXIS_NUMBER]`, with the new `LSM6DS3_AXIS_NUMBER` (3) also replacing the hardcoded `3` in the three axis loops. `sizeof(LSM6DS3)` 28 → 36, `sizeof(Gyro)` 32 → 40; 8 bytes of RAM, no signature or protocol change. |
| 4 | **Medium** | `fac_settings.c` `FAC_settings_SET_value()` and the USB send helpers | The setting code arrives straight from USB (`comSerialBuffer[1]`, so `0…255`) and was never checked against `FAC_SETTINGS_CODE_LAST` (64), giving an out-of-bounds read/write on `settings[]` from a single malformed 4-byte packet. `Setting` is 8 bytes and the committed build placed `.data.settings` at `0x20000000`, the very first object in RAM, so `settings[code].value` reached `SystemCoreClock` at code 64, `uwTickPrio` at 65, and the USB CDC configuration descriptors from 66 on — and the value stored was arbitrary anyway, since the clamp read a garbage `min`/`max`. `FAC_settings_GET_value()` already checked. | The same guard added to all three: `if (code >= FAC_SETTINGS_CODE_LAST) return;`. An unknown code is now ignored on write and gets no reply on the two read commands. The `WRITE` ack byte is unchanged — `command_response()` still sends it — since a NACK convention would be a FAC Tool protocol change. |
| 6 | **Medium** | `fac_jingles.c` | Called `FAC_motor_make_noise()` without including `FAC_Code/fac_motors.h`; it compiled only via implicit declaration (a `-Wall` warning, and an error under C99+ strictness). | Fixed by the author: `#include "FAC_Code/fac_motors.h"` added to `fac_jingles.c`. |
| 7 | **Low** | `fac_servo.c` `FAC_servo_apply_settings()` | `((max-min)/100) * position / 10` truncated the span before scaling, losing up to ~100 µs of travel at full deflection, and a span below 100 µs made `span/100` evaluate to `0` — pinning the servo at `min_us` for every stick position. The settings ranges permit a span as small as 2 µs (`min ≤ 1499`, `max ≥ 1501`). The `/100` was there to avoid a 16-bit overflow, since `span × position` can reach ≈ 2.8 M. The default 1000/2000 configuration hid the bug entirely: `span/100 = 10` exactly, so the result was exact. | Single division on a 32-bit intermediate: `p = ((uint32_t) span * position) / MAX_SERVO_VALUE`. `MAX_SERVO_VALUE` was `RECEIVER_CHANNEL_RESOLUTION-1` **without parentheses** — harmless in the existing comparison/subtraction uses but wrong as a divisor, so it is now parenthesised. At full deflection the default config now reaches `CCR = 2000` instead of 1999. |
| 9 | **Low** | `fac_settings.c` | `FAC_settings_uint16_to_bytes()` wrote MSB-first while `FAC_settings_bytes_to_uint16()` read LSB-first, and the latter's comment claimed MSB-first. They were not inverses, and the single caller compensated by building a swapped temporary (`{comSerialBuffer[3], comSerialBuffer[2]}`). Harmless but a trap for anyone using them as a pair. | `bytes_to_uint16()` is now MSB-first (`array[0] << 8 | array[1]`), matching its comment and the wire format, so the two are exact inverses. The caller passes `&comSerialBuffer[2]` straight through — no temporary, no swap. |
| 10 | **Low** | `fac_app.c` cut-off check | `BATTERY_TYPE_NONE` has the value 5 and was used directly as a cell-count multiplier (`CUTOFF_VOLTAGE_MV × batteryType`), giving a 14000 mV threshold that can never be reached — so an unrecognised pack forced CUTOFF after the detection time. Safe, but accidental. | The multiplication is gone: the per-cell threshold is now compared against the per-cell voltage, and the three special cases are explicit — threshold `0` (user-disabled) and `BATTERY_TYPE_USB` always reset the timer, `BATTERY_TYPE_NONE` never does, so an unknown pack still ends in CUTOFF but **on purpose**. The enum values themselves are unchanged (the FAC Tool depends on them). |
| 11 | **Low** | `fac_functions.c` `FAC_functions_update_inputs()` | Did not reset disabled slots to `0.0f`, unlike the equivalent mix function, so a stale input could persist. No observable effect: the input channels only change through `FAC_functions_init()`, which zeroes every input, so a disabled slot always read `0.0f` anyway. | `else { FAC_functions_SET_input(i, 0.0f); }` added, matching `FAC_mixes_update_mix_inputs()`. |
| 12 | **Low** | `fac_mixes.c` | `mix_input_reversed[]` was populated in `init()` but never read — `FAC_mixes_GET_input_reversed()` had no callers at all (a `-Wunused-function` warning), and `FAC_mixes_update_mix_inputs()` re-read the setting on every input, every loop. | The cached field is now the one used: `if (FAC_mixes_GET_input_reversed(i))`. That drops 8 `FAC_settings_GET_value()` calls per loop and makes the flag consistent with `mix_input_channels_number`, which was already cached. **Behaviour note**: reversal now takes effect on *apply* rather than on the USB write, exactly like the input channel already did. |
| 13 | **Low** | `fac_mixes.h` | `FAC_mixes_update_mix_outputs()` was declared with empty parentheses but defined taking `float[]` — legal C but no type checking at call sites, and a hard error under C23 where `()` means `(void)`. | Declared as `void FAC_mixes_update_mix_outputs(float mix_output[]);`. |
| 14 | **Low** | `fac_std_receiver.c` | `FAC_std_receiver_new_channel_value()` compared the pre-deadzone input against the post-deadzone stored value, so it reported "out of range" whenever the deadzone changed the value — which, with any non-zero deadzone, is almost always. Every caller ignored the return. | The function returns `void`. The two receiver backends' `@note` lines referring to the return value were removed. |
| 15 | **Info** | `fac_motors.h`, `fac_servo.h` | `FAC_motor_GET_*` and `FAC_servo_GET_servo_freq()` were non-static but absent from the headers — unusable without a manual `extern`. | Declared in their headers, matching the other modules (`fac_servo`, `fac_battery` and `fac_app` all expose their `GET_` accessors). `FAC_motor_GET_reverse()` also returned `uint16_t` for a `uint8_t` field; it now returns `uint8_t`. |
| 16 | **Info** | `fac_battery.h` | `FAC_battery_GET_voltage()` and `FAC_battery_SET_calibration_offset()` were each declared twice; `FAC_battery_GET_type()` returned `uint16_t` for a `uint8_t` value. | Duplicates removed, return type narrowed to `uint8_t` in both the header and `fac_battery.c`. Callers were already assigning it to `uint8_t`. |
| 17 | **Medium** | `fac_mapper.c`, `fac_mixes.c`, `fac_functions.c` | Found while investigating #8, not part of the original list. The mapper settings have a single range of `0…210`, but only `100…109` (mix outputs) and `200…210` (function outputs) decode to something real. A value in **`110…199`** passed validation, entered the mix branch, and produced `FAC_mixes_GET_output(10…99)` — up to 90 floats read past the end of a 10-element array. The garbage float became a motor speed (`\|val\| × 1000`, then clamped to `MAX_DMA_PWM_VALUE`), so a mapper value of e.g. 150 could **spin a motor at full speed** in an arbitrary direction, and the value persisted to EEPROM. | `FAC_mixes_GET_output/_GET_input` and `FAC_functions_GET_output/_GET_input/_SET_output` bounds-check their index and return `FAC_VALUE_ZERO` (or ignore the write) when it is out of range, so an invalid link resolves to "no output" for every caller. `FAC_mapper_apply_to_devices()` additionally guards its `functionsUpdated[]` index. The settings range is unchanged — it cannot express a gap, which is why the check belongs in the accessors. |
| 18 | **Info** | `fac_mapper.c` `FAC_mapper_apply_to_devices()` | Found later, outside the original list. The loop over the link array used `for (int i = 0; i < sizeof(links); i++)` on `uint8_t links[5]`, i.e. a **byte count** used as an element count. Correct only because the element size happens to be 1 byte; changing the array's type to anything wider would silently iterate past its end and read `functionsUpdated[]` indices out of a stale stack. | The element count is now explicit: `i < sizeof(links) / sizeof(links[0])`, the same idiom already used in `DMApwm.c`. Same 5 iterations today, but correct for any element type. |
| 19 | **High** | `fac_std_receiver.c`, `Libraries/DMApwm.c`, `fac_servo.c` | Found from a live hardware report — motors and servos kicking hard enough to spike current draw and occasionally brown out the supply on every FAC Tool "apply" — not from reading the code. `FAC_app_init_all_modules()` (USB command 06) unconditionally re-ran the boot-time init of every output module on a robot that could be armed and moving. `FAC_std_reciever_init()` zeroed `receiver.channels[]`; a channel of `0` decodes to `-1000` (`FAC_math_from_range(0,0,1000)`), i.e. full negative travel, not "no signal", so every mix/function briefly commanded full reverse / servo end-stop until the next RC frame (~20 ms). `initDMApwm()` zeroed the soft-PWM buffer via `zeroSoftPWM()`; a zeroed BSRR entry writes nothing, so the six motor pins **froze** at whatever level they held at that instant instead of resuming a duty cycle. `FAC_servo_apply_new_freq()` called `HAL_TIM_Base_Init()`, whose `TIM_Base_SetConfig()` ends with `EGR = TIM_EGR_UG`, an immediate update event that restarts TIM3's counter mid-pulse, truncating or doubling whichever pulse was in flight. | Each of the three modules now carries a `static uint8_t <module>Initialized` flag. `FAC_std_reciever_init()` returns immediately when the receiver `type` is unchanged. `FAC_motor_init()` only calls the buffer-clearing `initDMApwm()` on the first call; a later frequency change goes through `FAC_DMA_pwm_change_freq()` alone. `FAC_servo_init()` only calls `FAC_servo_apply_new_freq()` when the frequency setting actually changed, and its two safety `FAC_servo_disable()` calls are boot-only. Speed, direction, servo-enable and servo-position are never re-applied by these inits — the mapper rewrites them on the next loop pass regardless. See [§6.4](#64-applying-settings-without-disturbing-a-live-robot). |
| 20 | **High** | `fac_eeprom.c` `FAC_eeprom_write_byte()` | Found alongside #19, while auditing `FAC_settings_STORE_ALL_to_eeprom()` after the same hardware report. `FAC_eeprom_write_byte()` blocks ~10 ms per byte and nothing on the EEPROM path refreshed the IWDG (~400 ms timeout — this file previously stated 500 ms, which was also wrong; see [§7](#7-timing-and-the-watchdog)). A save with ~20 or more **changed** settings (20 ms each) already exceeds the timeout and resets the board mid-write, leaving the EEPROM with new values up to the setting it reached and stale ones after it, silently. **Not confirmed as the cause of any specific report** — a save of only a handful of settings, with the FAC Tool waiting for each write's ack before sending the next, stays far under the threshold — but a real, independent defect on any larger save regardless. | `HAL_IWDG_Refresh(&hiwdg)` added inside `FAC_eeprom_write_byte()`, immediately before the blocking `HAL_Delay(10)`. The main-loop refresh cannot substitute for it, since it only runs after the whole USB command has already returned. |
| 21 | **Medium** | `fac_mapper.c` `FAC_mapper_apply_to_devices()` | Found alongside #19. The `if (mN_link) { … }` blocks for the three DC motors had no `else`, unlike the servo blocks a few lines below, which already forced a disabled servo's PWM off on every pass. A motor that was mapped, then unmapped (link value set to `0`) through the FAC Tool, kept running at its last commanded speed and direction forever — the mapper simply stopped writing to it instead of stopping it. | Each motor block now has an `else FAC_motor_set_speed_direction(n, FORWARD, 0);`, mirroring the servo disable a few lines below and matching what the function's own doc comment already claimed ("unmapped devices are forced safe"). |
| 22 | **High** | `LSM6DS3.c` `LSM6DS3_calculate_offset()` (since replaced by `LSM6DS3_measure_still()`, which keeps the true average) | Found during the IMU pass. The loop body was `avg = avg + sample; avg = avg / 2;`, which is **not an average of 200 samples** but an exponential filter with a weight of one half. Its residual noise is that of averaging **three** readings, whatever the sample count — so the function spent ~1 s of boot and 600 I²C transactions to buy almost nothing, and each `/2` truncated toward zero, biasing the result. The `int16_t` accumulator could also overflow (`avg + sample` reaches twice full scale) if the robot was moved while powering up, which is signed overflow, i.e. UB. | A true average: `int32_t sum[]` accumulated over **128** samples, divided once at the end with round-to-nearest and saturated back into `int16_t`. 128 is a power of two, so the division is a shift rather than an `__aeabi_idiv`. Sampling is spaced 3 ms, just above the 2.4 ms of the 416 Hz output data rate, so no sample is counted twice: boot cost drops from ~1 s to ~400 ms **and** the residual offset error is divided by about 11. A failed read now aborts and leaves the offsets at zero rather than committing a partial average. |
| 23 | **Medium** | `LSM6DS3.c` gyro offset application | `int16_t axis_g = read(...) + offset` computed the sum on `int` and then **truncated it to 16 bits**. With a reading near the negative full scale and a negative offset the result wraps into a large positive value: at ±2000 dps that is the gyroscope reporting a full-speed spin **in the wrong direction**, precisely when the robot is spinning hardest. | The sum is done on `int32_t` and saturated back with `saturate_to_int16()`, so the reading pins at full scale instead of changing sign. The same helper guards the stored offset. |
| 24 | **Medium** | `fac_imu.c` | `FAC_IMU_init_accelerometer()` / `_init_gyroscope()` overwrote `gyro_status` unconditionally — their `if (FAC_IMU_GET_status() != HAL_ERROR)` guards were commented out — and `fac_app.c` discards the return value of `FAC_IMU_init()`. Net effect: **the `WHO_AM_I` check was disarmed**. Any chip that answered at `0x6A` and acknowledged a register write came back `HAL_OK`, with no 20-blink diagnostic, even though identification had failed. Symmetrically, `FAC_IMU_init()` set the status only on failure, so the success path worked purely because the struct is zero-initialised and `HAL_OK` is `0`. | The guards are restored as real code: both init steps return early when the status is already `HAL_ERROR`, and `FAC_IMU_init()` now sets the status on **both** outcomes. `FAC_IMU_compute_gyro_offset()` got the same guard (that function has since been replaced by `FAC_IMU_calibrate()`, which carries the guard forward). |
| 25 | **Medium** | `LSM6DS3.h` | Only `0x6A` was accepted, with a commented-out note about "a Chinese clone" answering `0x69`. `0x69` is in fact the id of the **original LSM6DS3** and `0x6A` that of the **LSM6DS3TR-C**; the two share the register map this driver uses. A board populated with the other part failed identification and booted with no IMU at all. | Both ids are accepted (`WHO_AM_I_VALUE_LSM6DS3` / `_LSM6DS3TRC`) and the one that actually answered is kept in `obj->who_am_i`, so which part is fitted stays visible in the debugger instead of being a boot failure. |
| 26 | **Medium** | `LSM6DS3.c` all read helpers | The return status of `HAL_I2C_Mem_Read` was **discarded everywhere**. A sensor that dropped off the bus left the previous values in the buffer and kept reporting them for the rest of the run, with `gyro_status` still `HAL_OK` — indistinguishable from a sensor holding perfectly still, which is exactly the reading a self-righting or stabilisation function would trust. | Every read returns its status and every caller checks it. A failed read propagates to `gyro_status`, leaves the last values in place, and `FAC_IMU_GET_status()` is documented as the way to tell fresh data from stale. |
| 27 | **Low** | `LSM6DS3.h` `TIMEOUT_I2C` | 100 ms per transaction against a **~400 ms watchdog**: three axis reads on a locked bus (300 ms) already came within one main-loop pass of a reset, and the telemetry path did exactly three. | Reduced to 10 ms, about 60× what a 12-byte burst legitimately needs on this bus. Paired with the once-a-second retry backoff in `FAC_IMU_update()`, a dead sensor now costs one 10 ms timeout per second instead of one per read. |
| 28 | **Info** | `LSM6DS3.c` `LSM6DS3_init()` | Called `HAL_I2C_Init()` on the shared bus handle, from inside a device driver, on a peripheral already brought up by `MX_I2C1_Init()` and already in use by the EEPROM. Harmless in effect (the re-init lands on the same configuration) but a layering violation: a device driver briefly disabling the bus every other device shares. | Removed. The bus is initialised once by CubeMX-generated code, as for every other peripheral. |
| 29 | **Info** | `fac_imu.c`, `fac_settings.c` | Performance, not a defect. Each `FAC_IMU_GET_accel_*()` performed its own blocking I²C transaction, so telemetry cost **three** round trips for data that lives in six contiguous registers. The values were then converted raw → g in floats (`× 0.488f / 1000.0f`) only for the telemetry to convert them straight back with `× 1000.0f` — a float multiply, divide and two conversions per axis, on a core with no FPU, to recover what is `raw × 488 / 1000` in integers. The IMU was the last float island left after the fixed-point conversion of the mix/function/mapper chain. | `FAC_IMU_update()` fetches all six axes in **one** transaction and the accessors became free field reads. The driver stores raw counts and `fac_imu` converts with `fac_math.h` group 2, whose header already named gyro/accel processing as its purpose. Verified on the generated code: **zero soft-float calls** in `LSM6DS3.c` and `fac_imu.c`, zero divisions in the driver, and one division per `_mg` accessor with **none** in `_mdps`. |
| 30 | **Medium** | `fac_settings.c` `FAC_settings_STORE_new_firmware_version()`, `FAC_settings_init()` | Found from a user report: a board running 2.1.0 reported **2.0.0** to the FAC Tool. Three defects stacked on the same value. (a) The function wrote the packed version to the **EEPROM only**, never to `settings[]` — and `settings[]` is what `FAC_settings_USB_SEND_setting_value()` answers with, so the tool kept getting the value loaded at boot. (b) It ran **first** in `FAC_settings_init()`, before `FAC_eeprom_init()` and the load/defaults branch, so its write was immediately undone: on a version bump the tag mismatch makes `FAC_settings_STORE_ALL_to_eeprom()` rewrite the whole EEPROM from the defaults, version included. (c) The default in the `settings[]` table was the literal `20000`, a hardcoded `2.0.0` left behind by an earlier release — which is exactly the value the reset in (b) wrote back. Net effect: after flashing 2.1.0 the EEPROM and the array both held `20000`, and every later boot loaded that same stale value. | The packed form is now `FIRMWARE_VERSION_VALUE` in `config.h` (`major*10000 + minor*100 + patch`), used as the **table default** so a factory reset writes the running version. `FAC_settings_STORE_new_firmware_version()` takes that value, updates **`settings[]` via `FAC_settings_SET_value()` as well as** the EEPROM, and is called at the **end** of `FAC_settings_init()`, after the load. On a version bump the defaults branch already writes the right version, so the EEPROM write is skipped as unchanged; on a normal boot after an update the loaded version differs once, costing a single 20 ms EEPROM write. See [§6.2](#62-persistence). |

### 11.2 Withdrawn (not bugs)

| # | Location | Was reported as | Why it is not a bug |
|---|---|---|---|
| 5 | `fac_motors.c` `FAC_motor_make_noise()` | The `for` loop of `HAL_Delay(0)` consumes the whole `duration`, so the audible part is near-zero while the call blocks for ~2× `duration`. | Verified on hardware: the jingles sound correct. The report assumed the tone comes from the direction-toggling `while` loop, but **the tone is the soft-PWM repetition rate itself** — `FAC_DMA_pwm_change_freq(freq)` drives the coils with a 5 % duty pulse train at `freq`, which keeps sounding until the frequency and speed are restored. So the note is heard *during* the supposedly wasted wait loop, for its full `duration`. Total blocking is ≈ `duration`, not 2×, and the direction loop only gets the leftover (≤ ~1 ms of a 125 ms note). Removing the wait loop would have shortened every note to nothing and hammered the IN/IN driver with kHz-rate reversals. The mechanism is now documented in [§ 8.9](#89-fac_motors--dc-motor-outputs) and in a comment above the function. |

---

*© The Floppy Lab™ — F.A.C. V2 firmware.*
