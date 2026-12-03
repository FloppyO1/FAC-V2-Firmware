# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Firmware for the **F.A.C. V2 (Floppy Ant Controller)** — a combat-robot (antweight) control board by Floppy Lab. Target MCU is an **STM32F072CBT6** (Cortex-M0, 48 MHz, no FPU → `-mfloat-abi=soft`). The board drives 3 DC motors, 2 HV servo outputs, reads a PWM/PPM RC receiver, and is configured over USB CDC by the external [FAC Tool](https://factool.floppylab.it/).

This directory is a **git submodule** of the `Floppy-Ant-Controller` repo (parent holds `/docs` manuals, `/HARDWARE V2`, `/TOOLS` python helpers + jingle composer, and the top-level `Readme.md`).

[docs/README_API.md](docs/README_API.md) is the full architecture + API reference for this firmware — read it before making non-trivial changes, and keep it in sync when you change a public function signature or the USB protocol.

**All code comments, documentation and READMEs in this project are written in English**, regardless of the language of the conversation.

## Build / flash / debug

STM32CubeIDE (Eclipse CDT) project — `.project`, `.cproject`, `FAC_Firmware_V2.ioc`. Two configurations exist: `Debug` and `Release`.

**A CMake build lives alongside it** (branch `vs-code`), for VS Code with the official *STM32Cube for Visual Studio Code* extension: `CMakeLists.txt`, `CMakePresets.json` (presets `Debug` / `Release`, output in `build/<preset>/`, git-ignored), `cmake/gcc-arm-none-eabi.cmake`, `.vscode/launch.json`.
- It **mirrors `.cproject`**, it does not replace it: same source set (every `.c`/`.s` under `Core`, `Drivers`, `Middlewares`, `USB_DEVICE`, globbed with `CONFIGURE_DEPENDS`, so **a new `.c` needs no regeneration here**), same flags (Debug `-O3 -g3 -DDEBUG`, Release `-Os -g0`). Verified: built with the same GCC 13.3 it produces the same 429 symbols with the same sizes as the CubeIDE build — only the link order differs. **Keep the flags in `cmake/gcc-arm-none-eabi.cmake` and `.cproject` in sync while both exist.**
- The extension ships its own GCC (14.3 at the time of writing), which produces ~600 B more code than CubeIDE's 13.3; behaviour is not expected to change, but a size or timing comparison between the two builds is not like for like.
- CLI build without VS Code, using the extension's bundles (`%LOCALAPPDATA%/stm32cube/bundles/{cmake,ninja,gnu-tools-for-stm32}/<ver>/bin` on PATH): `cmake --preset Debug && cmake --build --preset Debug`. This is a **full build with link**, so it is the better check than the single-file compile below.
- `FAC_Firmware_V2.ioc` still targets the STM32CubeIDE toolchain, so regenerating from CubeMX leaves the CMake files alone; a peripheral that adds a new HAL `.c` is picked up by the glob automatically.

- **Normal workflow is the IDE**: build with STM32CubeIDE, flash/debug over ST-LINK using `FAC_Firmware_V2 Debug.launch`. **`*.launch` / `*.cfg` are git-ignored**: they pin one ST-LINK serial number and embed absolute paths, so each machine keeps its own (a mismatched serial makes CubeIDE report "no ST-LINK found" while CubeProgrammer works fine).
- **CLI build**: `make -C Debug all` (needs `arm-none-eabi-gcc` from *GNU Tools for STM32 13.3.rel1* and `make` on PATH — neither is on PATH by default).
- **Compile-checking a single file without the IDE**: the toolchain ships inside STM32CubeIDE, at `<CubeIDE>/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.*/tools/bin`. Prepending that to `PATH` lets you run `arm-none-eabi-gcc -c` on one `.c` with the flags below plus `-ICore/Inc -IDrivers/... -IUSB_DEVICE/... -IMiddlewares/...`, which needs **none** of the generated `Debug/` makefiles. Worth doing on every file you touch before handing work over — it catches typos and `-Wall` warnings. It is not a link, so it proves nothing about the final binary; full builds still go through the IDE.
- `Debug/makefile` and `Debug/**/subdir.mk` are **auto-generated and contain absolute paths** (`D:\GITHUB\Floppy-Ant-Controller\...`). Never hand-edit them; adding a new `.c` file requires regenerating them from the IDE (refresh/rebuild the project), otherwise the file silently isn't compiled.
- Compile flags: `-mcpu=cortex-m0 -mthumb -mfloat-abi=soft -std=gnu11 -O3 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F072xB -ffunction-sections -fdata-sections **-Wall** -fstack-usage -fcyclomatic-complexity --specs=nano.specs`. Linker script `STM32F072CBTX_FLASH.ld`. **`-Wall` is on**, so an unused `static` function or variable is a real warning in the build log — treat those as defects to clean up, not noise.
- **`Debug/` and `Release/` are git-ignored** (see `.gitignore`) — build artifacts and the generated makefiles are not versioned, so a fresh clone has to be built from the IDE once before `make -C Debug all` works. They were tracked up to and including commit `ac46e5f`, so `.o`/`.elf`/`.map` from older revisions are still reachable in history.
- There are **no unit tests** and no host-side test harness. Verification is on hardware (or via the FAC Tool with `IM_TESTING_FAC_TOOL`, see below).

### Bootloader (from 2.1.0, branch `with-bootloader`)

The application is linked at **`0x08004000`** and runs under the USB CDC bootloader (own repository `FAC-V2-Bootloader`, spec `bootloader.md` / `firmware-bootloader.md` in the FAC Tool docs). What the application side does, all in `fac_boot.c`:
- `fac_app_header` (16 bytes) at `0x080040C0`, right after the 48 vectors, placed by `KEEP(*(.fac_app_header))` in the linker script and checked by an `ASSERT` there. Debug builds set the `DEBUG` flag in it, so the bootloader starts them without the "app valid" record: **build, flash and debug over ST-LINK keeps working**, but only with the bootloader already on the board.
- `FAC_boot_relocate_vectors()` first thing in `main()`: Cortex-M0 has no VTOR, so the vectors are copied to SRAM and SRAM is remapped at 0. RAM for the application starts at `0x20000100`; the first 256 bytes are the vector copy and the block shared with the bootloader. **Never call `HAL_DeInit()` or reset APB2**: it would undo the SYSCFG remap.
- `FAC_boot_confirm()` in the main loop, after 1 s: clears the boot counter. Three resets in a row without confirmation keep the board in the bootloader.
- USB command 8 `BOOTLOADER` (query / enter), see `docs/README_API.md` §9.
- `fac_boot_shared.h` is **copied unchanged** from the bootloader repository: addresses and layouts must never diverge.
- A **Release** written with ST-LINK over an application installed by the FAC Tool finds a stale record (CRC mismatch) and the board stays in the bootloader: reinstall it from the tool. The last flash page (`0x0801F800`) holds that record and is outside the application region.

### Regenerating from CubeMX

`FAC_Firmware_V2.ioc` regenerates `Core/Src/{main,gpio,tim,adc,dma,i2c,spi,usart,iwdg}.c`, `USB_DEVICE/`, `Drivers/`, `Middlewares/`. Edits to those files must live inside `/* USER CODE BEGIN X */ … /* USER CODE END X */` blocks or they will be lost. All application logic lives in `Core/Src/FAC_Code/` and is untouched by regeneration.

## Architecture

Bare-metal superloop, no RTOS. `main()` inits peripherals → `FAC_app_init()` → `FAC_app_main_loop()` forever (~1 ms/iteration ≈ 1 kHz).

### Signal chain

```
RC receiver ──EXTI+TIM2──> fac_pwm_receiver / fac_ppm_receiver
                                  │  (raw µs pulse widths)
                                  ▼
                          fac_std_receiver          channels[] 0..1000, deadzone applied
                                  │
                                  ▼
              fac_mixes  /  fac_functions           normalized integers [-1000, +1000]
                                  │
                                  ▼
                             fac_mapper             resolves link values → devices
                                  │
                       ┌──────────┴──────────┐
                       ▼                     ▼
                 fac_motors             fac_servo
              (DMA soft-PWM)          (TIM3 CH3/CH4)
```

- **`fac_std_receiver`** is the single abstraction all consumers use (`FAC_std_receiver_GET_channel(n)`, **1-based**). It lazily recalculates the channel from whichever receiver backend is active, applies the deadzone (center + extremes; channel 3 gets extremes only since throttle has no return spring), and clamps to `[0, RECEIVER_CHANNEL_RESOLUTION]` — **1001 values, exact centre 500**, so `FAC_math_from_range` resolves to the exact `2*rx - 1000` and full travel is reachable at both ends. The capture backends produce the same domain; the store clamp is a no-op in practice and is kept as a guard. Adding a receiver type = new `RECEIVER_TYPE_*` enum entry + `switch` cases in `FAC_std_reciever_init`, `FAC_std_receiver_GET_channel`, and `HAL_GPIO_EXTI_Callback`.
- **Timing capture**: TIM2 is a free-running 32-bit counter at **0.5 µs/tick** (prescaler 24-1 on 48 MHz). `MAX_TIM2_TEORETICAL_CHANNEL_COUNT 4000` = 2 ms. PWM mode uses 4 EXTI pins (CH1–CH4); PPM mode uses CH1 only, 8 channels.
- **Mixes vs. special functions**: a *mix* has up to 6 inputs, 4 numeric parameters (`int16_t`, set from the FAC Tool, read with `FAC_mixes_GET_param()`) and 10 outputs, and only **one is active at a time** (`FAC_SETTINGS_CODE_ACTIVE_MIX`). A *special function* has exactly 1 input / 1 output, and up to 20 can run simultaneously; a function slot is disabled when its input channel setting is 0. Both write normalized integers `[-1000, +1000]` (`fac_value_t`, see `fac_math.h`).
- **Mapper link encoding** (this is the crux of the configurability): each device setting (`FAC_SETTINGS_CODE_MAPPER_M1..S2`) stores `0` = unused, `100+i` = output *i* of the active mix, `200+i` = output of special function *i* (index into `FAC_SPECIAL_FUNCTIONS_ID`). `FAC_mapper_apply_to_devices()` runs each loop, updates only the mixes/functions actually referenced, then converts: motors get sign→direction + magnitude→speed; servos get `FAC_math_to_range(v, 0, MAX_SERVO_VALUE)` (`MAX_SERVO_VALUE`, not the resolution — it is the divisor of the pulse formula, which is what makes the map uniform over the travel). **Only `100..109` and `200..210` are meaningful**, but the setting's `{min, max}` is a single `0..210` interval that cannot express the gap, so `110..199` is accepted by the validation layer — `FAC_mixes_GET_output()` / `FAC_functions_GET_output()` therefore bounds-check the index themselves and return `FAC_VALUE_ZERO`. Keep that guard if you touch them.
- **Unmapped devices are forced safe**: motors to speed 0, servos PWM disabled.

### State machine (`FAC_app_main_loop`)

`FAC_STATE_DISARMED` → `FAC_STATE_NORMAL` → `FAC_STATE_CUTOFF`.

- Boot is always DISARMED. Arming additionally **requires the receiver to be seen connected** (`FAC_std_receiver_GET_is_connected()` — true once any channel reads non-zero). With `FAC_SETTINGS_CODE_ARMING_CHANNEL == 0` it arms immediately once connected; otherwise the channel must exceed `ARMING_THRESHOLD` (80%).
- **Arming is where the IMU is calibrated**, so the arming *request* and the arming *decision* are two separate things in the DISARMED branch. Once the request is up, `FAC_app_arming_calibration_passed()` runs **one** `FAC_IMU_calibrate()` attempt per loop pass — never a retry loop, since each attempt blocks ~400 ms and USB, receiver capture and the state machine have to keep running between two of them — spaced by `FAC_ARMING_CALIBRATION_RETRY_PERIOD`. What happens when the robot will not stand still depends on the arming channel, and the asymmetry is deliberate: **with** a channel the pilot asked explicitly, so it gives up after `FAC_ARMING_CALIBRATION_ATTEMPTS` and arms anyway with the previous offsets (a combat robot that refuses to arm is worse than one with an imprecise offset); **without** one the board would otherwise arm the instant the receiver sees the transmitter, possibly still in the operator's hand, so stillness becomes a real gate until `FAC_ARMING_CALIBRATION_STILLNESS_TIMEOUT`. A board whose IMU failed to init (`FAC_IMU_GET_status() == HAL_ERROR`) skips the gate entirely and arms immediately — the IMU is non-fatal by design. Feedback: LED solid during an attempt, one short high beep on success, fast blinks plus two low beeps when armed without a fresh calibration.
- **Receiver link loss disarms.** `FAC_std_receiver_GET_is_connected()` is latched, so it cannot see a transmitter switched off, and a FS2A without failsafe holds its outputs at the last position. `FAC_std_receiver_GET_is_link_ok()` is the non-latched test: no **valid** pulse (0.8–2.2 ms; a plain edge is not enough — a connector being plugged in made sparse edges on hardware) on any receiver pin for `RECEIVER_SIGNAL_TIMEOUT`, or (setting `LINK_DETECT_INPUT` = AUX1/AUX2) the receiver status LED wired to that pin changed level within `RECEIVER_LINK_LED_STEADY_TIME` — steady = bound, blinking = lost, polarity irrelevant. A lost link sends NORMAL to DISARMED before the mapper runs, at once; arming instead uses `FAC_std_receiver_GET_is_link_stable()` (link up for `RECEIVER_LINK_STABLE_TIME`, 500 ms); the re-arm after it **skips the IMU calibration** (`isDisarmedByLinkLoss`), keeping the last offsets. A FS2A blinks 1.0 s on / 1.0 s off, which is why the steady time is 1500 ms and must not go down to 1000; telemetry `[20]` reads `TELEMETRY_STATE_NO_LINK` (3), a wire-only value.
- CUTOFF is latched (no transition out) once the **cell** voltage stays at or below `CUTOFF_VOLTAGE_MV` for `CUTOFF_DETECTION_TIME` seconds. `LOW_BATTERY_VOLTAGE_MV` and `CUTOFF_VOLTAGE_MV` are both per-cell and are compared against `FAC_battery_GET_cell_voltage()`. Special cases are explicit: a `0` threshold (user-disabled) and `BATTERY_TYPE_USB` never cut off, while `BATTERY_TYPE_NONE` (unknown cell count → cells cannot be protected) always does.
- LED patterns and motor "beeps" per state are driven by the `*_LED_PERIOD` / `*_TONE_PERIOD` defines in `config.h`.

### Settings + EEPROM + USB protocol

`fac_settings.c` is the configuration hub. `enum FAC_SETTINGS_CODE` (in `fac_settings.h`) and the `settings[]` table (in `fac_settings.c`) are **positionally coupled** — the table is indexed by the enum value and must list rows in exactly the same order, each with `{code, default, min, max}`. `FAC_settings_SET_value()` rejects codes `>= FAC_SETTINGS_CODE_LAST` and clamps accepted values to `[min, max]`, so the table *is* the validation layer. The same bounds check guards `FAC_settings_GET_value()` and the two `FAC_settings_USB_SEND_setting_*()` helpers — the code byte arrives unvalidated from USB, so **any new function indexing `settings[]` must check it too**.

Adding a setting: append to the enum before `FAC_SETTINGS_CODE_LAST`, append the matching row, and consume it wherever needed (usually in a module's `init()`, since `FAC_app_init_all_modules()` re-runs all module inits when the tool sends *apply*).

**A module `init()` is therefore called on a live, possibly armed robot, and must not disturb an output it is not actually reconfiguring.** Each of the three output modules keeps a `static uint8_t <module>Initialized` flag and splits its body accordingly: the boot-only part (claiming the peripheral, clearing the soft-PWM buffer, the safety disables) runs once, and anything that glitches an output runs only when the setting it depends on really changed. The three traps, all of which used to fire on every *apply* and made the motors and servos kick hard enough to brown out the supply:

- `FAC_std_reciever_init()` clears `receiver.channels[]` and the backend capture timestamps. **A channel of 0 is not "no signal", it is the stick at full negative travel** — `FAC_math_from_range(0, 0, 1000)` is `-1000` — so a mix reading a freshly cleared channel commands full reverse until the next RC frame lands, up to ~20 ms later. It now returns immediately when the receiver type has not changed.
- `initDMApwm()` calls `zeroSoftPWM()`, and a zeroed entry is a BSRR word of `0`, which writes nothing: the six motor pins **freeze** at the level they held at that instant, a static drive instead of a duty cycle. It is boot-only now; a frequency change goes through `FAC_DMA_pwm_change_freq()`, which writes the timer reload alone.
- `FAC_servo_apply_new_freq()` goes through `HAL_TIM_Base_Init()`, whose `EGR = TIM_EGR_UG` restarts TIM3's counter mid-pulse (the servo sees a truncated or double-length pulse). It now runs only on a real frequency change, and the safety `FAC_servo_disable()` calls are boot-only.

Speed, direction, servo enable and servo position are **not** re-applied by these inits: they belong to the mapper, which rewrites them on the next loop pass ~1 ms later. The FAC Tool addresses settings by these numeric codes, so **inserting in the middle breaks tool compatibility and shifts every EEPROM slot**.

- **EEPROM** (I2C1, `fac_eeprom.c`): each setting is a `uint16_t` at byte address `code * 2`; ~125 settings fit in the 2 kbit part. Writes are skipped when the value is unchanged (wear reduction) and each byte write costs a 10 ms blocking delay.
- **Factory-reset mechanism**: `FAC_settings_init(FIRMWARE_VERSION_TAG)` compares a boot marker byte in EEPROM with `FIRMWARE_VERSION_TAG` (a hash of MAJOR/MINOR/PATCH from `config.h`). **Bumping the firmware version in `config.h` therefore wipes user settings back to defaults on the next boot** — intended when the settings layout changes, but be aware it happens for any version bump. Boot blink count tells them apart: 10 fast blinks = defaults written, 3 blinks = normal load.
- The version the FAC Tool displays is a *separate* thing from that tag: it is the ordinary setting `FAC_SETTINGS_CODE_FIRMWARE_VERSION`, packed as `FIRMWARE_VERSION_VALUE` (`major*10000 + minor*100 + patch`). Two rules keep it honest, and breaking either makes the board report the *previous* version (issue #30): the setting's **default in the table is `FIRMWARE_VERSION_VALUE` itself**, never a literal, because the factory reset above rewrites the whole EEPROM from the defaults; and `FAC_settings_STORE_new_firmware_version()` must run at the **end** of `FAC_settings_init()`, after the load/defaults branch that would otherwise overwrite it, and must update **`settings[]` as well as** the EEPROM — the array is what USB reads answer with, the EEPROM is not.
- **USB CDC protocol** (`FAC_USB_COMMAND_CODE`): host sends `[command, settingCode, valueMSB, valueLSB]`. Multi-byte values on the wire are **big-endian** while the MCU is little-endian — conversions are explicit in `FAC_settings_uint16_to_bytes` / `_bytes_to_uint16`, which are exact inverses (both MSB-first), so callers pass the wire bytes straight through without swapping. Most commands ack with a single byte `73`.
- Telemetry response is a **34-byte packet** (27 up to 2.0.x): `[0]` code, `[1..16]` 8 channels, `[17..18]` Vbat mV, `[19]` battery type, `[20]` FAC state, `[21..26]` accel X/Y/Z in mg, `[27..32]` gyro X/Y/Z in 0.1 dps, `[33]` IMU status (bit 0 `WORKING`, bit 1 `CALIBRATED`, `TELEMETRY_IMU_STATUS_*` in `fac_settings.h`). Bytes 27–33 came with 2.1.0 and are **appended** — the FAC Tool picks the expected length from `FIRMWARE_VERSION`, so never insert a field in the middle. Accel/gyro are the **levelled** values the mixes use (offsets applied, projected on the calibrated world frame; the board's own axes until the first calibration, since the frame is then the identity), saturated to `int16_t`, and are sent as 0 when `WORKING` is clear. The layout is documented above `FAC_settings_USB_SEND_telemetry()` — keep that comment in sync with the FAC Tool.
- `CDC_Receive_FS` (ISR context) only copies into `comSerialBuffer` and sets `newComSerialReceived`; the actual command handling runs from the main loop. Keep it that way — command handlers do blocking I2C/EEPROM work.

### Motor PWM (soft PWM via DMA)

`Core/Src/Libraries/DMApwm.c` generates PWM on **all 6 motor pins simultaneously** by DMA-ing a 1000-entry word buffer into `GPIOA->BSRR`, paced by TIM1 update events. Consequences:

- **Only port A pins work** (the port-B buffer is present but commented out). All motor pins are PA2–PA7.
- Frequency changes are done by writing `htim1.Instance->ARR = (TIMER_FREQ / (PWM_STEPS * freq)) - 1`, which is how `FAC_motor_make_noise()` turns the motors into a buzzer (blocking — it refreshes the IWDG in its loops). **The audible tone is that PWM repetition rate**, not the direction-toggling loop at the end of the function: the coils get a 5 % duty pulse train at `freq` and keep sounding for the whole wait loop (`HAL_Delay(0)` still costs ~1 ms per call because the HAL rounds up to the next tick). Don't "optimize away" that loop — it is what gives each note its length.
- Motor logic is **IN/IN driver, not PH/EN**. With brake enabled the duty is *inverted* (`PWM_STEPS - speed` on one pin, `PWM_STEPS` on the other); with brake disabled it's plain duty + 0. See the truth table in `FAC_motor_apply_settings()`. `PWM_STEPS`, **not** `MAX_DMA_PWM_VALUE`: `setSoftPWM` accepts `duty == PWM_STEPS` and drives the pin high for the whole period, so full stick is a true 100 % duty, and `FAC_motor_SET_speed` clamps to `MOTOR_SPEED_RESOLUTION` to match. The clamp and the pin pair must stay consistent — raising one alone makes `PWM_STEPS - 1 - speed` underflow `uint16` at full throttle and the motor brakes instead of running.

### Other modules

- **`fac_servo`**: TIM3 CH3/CH4, prescaler tuned for **1000 ticks per ms**, so `CCR = min_us_value + p` works at any frequency; period is recomputed as `(1000 * SERVO_RESOLUTION) / fs`. `p = (span * position) / MAX_SERVO_VALUE` with a **32-bit intermediate** — the widest span (2800 µs) times position 999 overflows 16 bit. The `FAC_servo_SET_position` clamp to `MAX_SERVO_VALUE` is **load-bearing, not defensive**: it is the divisor above, so position 1000 would push the pulse past `max_us`. Servos are disabled (CCR = 0) unless mapped and armed.
- **`fac_adc`**: 3 channels DMA-scanned (VBAT, AUX, VREFINT). VDDA is derived from the factory `VREFINT_CAL_ADDR` calibration value, which is what makes battery readings accurate across supply variation.
- **`fac_battery`**: `voltage_divider_ratio = 7692`; cell count is auto-detected once at boot from Vbat (USB ≈ 5.1 V is detected separately) and stored in `battery.type`. A user-settable `BATTERY_CALIBRATION` offset (stored as signed in a `uint16_t` slot) is added to readings. `enum BATTERY_TYPE` doubles as the cell count for `1S..4S` (values 1–4), which is what `FAC_battery_GET_cell_voltage()` divides by. **The numeric values are FAC Tool ABI** — they go out in telemetry byte `[19]`, so they must never be renumbered; guard the `USB` (0) and `NONE` (5) cases explicitly instead of doing arithmetic on them.
- **`fac_imu` / `Libraries/LSM6DS3`**: accel+gyro over I2C1, **integer only — no floats left in this module**. **Always check `FAC_IMU_GET_status() != HAL_ERROR` before trusting IMU data** — init failure is signalled by 20 LED blinks at boot and is non-fatal, and a *runtime* read failure sets the same status while leaving the last values in place, so the status is what tells fresh data from stale.
  - The read model is **`FAC_IMU_update()` then `GET`**: one I2C transaction fetches all six axes (the gyro and accel output registers are contiguous, `0x22`…`0x2D`), and every accessor afterwards is a free field read. It is safe to call unconditionally — it no-ops before init completes, no-ops on a second call in the same millisecond (the sensor only produces a sample every 2.4 ms at 416 Hz anyway, so consumers of one loop pass share a transaction), and after a failure retries only once a second so a dead sensor cannot spend a blocking timeout per pass.
  - `BDU` and `IF_INC` in `CTRL3_C` are **load-bearing**: `IF_INC` is what makes a burst read walk consecutive registers, `BDU` is what stops a multi-byte read from straddling two samples. Both `WHO_AM_I` values are accepted — `0x69` (LSM6DS3) and `0x6A` (LSM6DS3TR-C), which share this register map.
  - Units: the driver stores **raw counts and converts nothing**; `fac_imu` owns the conversion via `fac_math.h` group 2. `_mdps` (milli-deg/s) costs **no division** because the sensitivity is a whole 70 mdps/count — that is why it is milli and not whole dps; `_mg` costs one. A mix should generally take `_raw` and `FAC_math_from_range` instead.
  - **Gyro full scale is ±2000 dps ≈ 333 RPM** — enough for stabilisation or self-righting, but a melty brain saturates it well below working speed; the usual alternative is centripetal acceleration (`ω = √(a/r)`), bounded in turn by the ±16 g accelerometer and by the IMU's distance from the spin axis.
  - **Calibration happens at arming, not at boot** (`FAC_IMU_calibrate()`). At power-up the robot may still be in the operator's hand, and offsets measured on a moving body stay wrong for the whole run. `LSM6DS3_measure_still()` is the driver primitive under it: 128 samples, **one 12-byte burst per sample**, so gyro and accelerometer are averaged over the same window at no extra bus cost, and it reports the per-axis mean *and span* without deciding anything — `fac_imu` validates (`IMU_CALIBRATION_*` in `config.h`) and applies. **On any failure nothing changes**: the previous offsets are put back and the previous frame is left alone, which is what makes a mid-match re-arm safe.
  - **The calibration also builds a world frame** — three orthonormal basis vectors in body coordinates, scale `FAC_IMU_UNIT_SCALE` (1000), right-handed, X forward / Y left / **Z truly vertical whatever the mounting angle**. `up = normalize(accel_mean)`, `forward` = body +X projected on the horizontal plane (body **+Y** when `|up.x| > IMU_CALIBRATION_VERTICAL_LIMIT`, i.e. a FAC mounted on its side — a real mounting, not a theoretical case), `left = up × forward`. Two physical limits are structural and are not worked around: a stationary accelerometer fixes only **roll and pitch** — yaw is unobservable from gravity and there is no magnetometer, so `FAC_IMU_GET_heading()` is *integrated* and drifts, and its origin is the front of the board at the last calibration, not a compass bearing; and an **accelerometer bias cannot be calibrated from one pose** (bias and tilt are the same reading), which is why nothing tries to — the frame is what removes the apparent offset of a tilted mounting.
  - **`IMU_ACCEL_SIGN` (`config.h`, `+1`) is the accelerometer convention escape hatch**, applied at the source in `FAC_IMU_GET_accel_raw()` (and on the still-measure mean in `FAC_IMU_calibrate()`, which bypasses that accessor). At `+1` the multiply and its clamp compile away entirely — verified in the generated code. **Never "fix" a wrong sign by negating `up` inside `FAC_IMU_BUILD_frame()`**: the sign appears *twice* on the accelerometer path and cancels (`(−u)·(−s) = u·s`, and `forward` is invariant since its `(X·up)·up` term holds `up` twice), so negating only the frame leaves one uncancelled negation and `is_upside_down` reads TRUE with the robot upright. Counter-intuitively, an *unfixed* wrong sign leaves tilt, `is_upside_down` and levelled accel Y/Z all correct and only breaks the **gyro** side — `FAC_IMU_GET_yaw_rate_mdps()` and the heading run backwards — because an accelerometer convention does not negate the gyro, so nothing cancels there.
  - **Uncalibrated, the frame is the identity**, so `FAC_IMU_GET_accel_level_raw()` / `_gyro_level_raw()` degrade to the board's own axes instead of to zeros or garbage. Levelled data is only *meaningful* once `FAC_IMU_GET_is_calibrated()` is true. The concrete win is `FAC_IMU_GET_yaw_rate_mdps()`: the real rate about the calibrated vertical, instead of a gyro Z that is wrong as soon as the board is tilted.
  - **Laziness is a hard rule**: nothing here costs anything to a robot whose mix does not use the IMU. `FAC_IMU_update()` is untouched — one burst read and three guards, no projection. The projections happen **inside the accessors**, cached against `last_update_tick`, with a separate cache for accel and gyro so a mix asking only for the yaw rate does not pay for the accelerometer. The heading integrator lives **inside `FAC_IMU_GET_heading()`**: a mix calling it every pass gets a correct integral, a firmware where nobody calls it pays exactly zero. Same reasoning gives `FAC_IMU_GET_is_upside_down()` no trigonometry at all — the sign of the levelled Z *is* the ">90° tilt" test.
- **`jingles/`**: startup melodies played through the motors. The parent repo's `TOOLS/FAC_jingle_composer.html` generates these.

### Watchdog

IWDG is enabled with a **~400 ms** timeout (LSI 40 kHz, prescaler 32, reload 499 — *not* 500 ms, which this file used to claim) and refreshed once per main-loop pass. **Any loop or delay longer than ~400 ms must call `HAL_IWDG_Refresh(&hiwdg)` inside it** — existing code does this in EEPROM writes, IMU init, boot blink sequences, and `FAC_motor_make_noise`. `__HAL_DBGMCU_FREEZE_IWDG()` in `main()` keeps it from firing while halted in the debugger.

The EEPROM path is the tightest one and the refresh in it is **load-bearing, not decorative**: `FAC_eeprom_write_byte()` blocks 10 ms per byte, so a `FAC_settings_STORE_ALL_to_eeprom()` (USB command 06) costs 20 ms for every setting whose value actually changed, and ~20 changed settings already exceed the timeout. The main-loop refresh cannot cover it, because it only runs after the whole USB command has returned. Without the refresh a large save resets the board halfway through and leaves the EEPROM with the new values up to the setting it reached and the old ones after it — and since the mapper settings are codes 57–61 of 65, they are exactly what a truncated save loses.

## Extending: mixes and special functions

Both have a **9-step numbered recipe in the file header comments** — follow them literally, they mark the exact places to edit:

- New mix: copy `Core/{Src,Inc}/FAC_Code/mixes_functions/mixes/fac_template_mix.{c,h}.template` → recipe in `fac_simple_tank_mix.c`.
- New special function: copy `…/functions/fac_template_function.{c,h}.template` → recipe in `fac_direct_link_function.c`.

In both cases the touch points are: the ID enum (`FAC_MIXES_ID` / `FAC_SPECIAL_FUNCTIONS_ID`), a `case` in the dispatcher (`FAC_mix_update()` / `FAC_functions_update()`), the `#include` in `fac_mixes.c` / `fac_functions.c`, and — for mixes — the `max` of `FAC_SETTINGS_CODE_ACTIVE_MIX` follows `FAC_MIX_LAST-1` automatically. The `/* INSERT YOUR CODE HERE */` region is the only part of the generated body to modify; the boilerplate around it (input fetch, output clamping, write-back) must stay.

**Do not "simplify" the `diff` term in `fac_simple_tank_mix.c` into a plain saturated sum.** A transmitter gimbal moves in a *square* gate, so throttle and steering can both be at full travel at once. A clipped sum would behave as if the gate were circular and collapse every corner of the square to the same output; the `diff` term redistributes the leftover travel so the corners stay distinguishable and the robot still steers at full throttle. The rationale is repeated in the source, at the point where it is tempting to delete.

Step 3's `mix_id` / `first_special_function_id` is a **documentation marker only** — it records which enum ID the file implements, and step 5's `case` label uses the enum name directly (a `static const` from another translation unit is neither visible nor a valid `case` label). It is therefore deliberately never read, and carries `__attribute__((unused))` so `-Wall` stays quiet; keep the attribute when copying the template.

`*.old` files are the superseded pre-refactor mix implementations, kept for reference; the dead code at the bottom of `fac_mixes.c` is likewise historical.

### Math primitives (`fac_math.h`)

`Core/Inc/FAC_Code/mixes_functions/fac_math.h` is the integer math a mix or special function is meant to be built out of — **no floats**. It is header-only (`static inline`), so adding it needed no makefile regeneration. Three groups: normalized values on `[-1000, +1000]` that saturate, raw fixed point on the full `int32_t` that does not (for gyro/accel processing, where saturating at 1000 would throw the signal away), and binary angles with `sin`/`cos`/`atan2`.

Two things about it that are load-bearing:

- **The `±1000` scale is not arbitrary** — it equals `RECEIVER_CHANNEL_RESOLUTION`, `MOTOR_SPEED_RESOLUTION` and `SERVO_POSITION_RESOLUTION`, so the conversions at both ends of the chain are exact and nothing is rounded away.
- **Division is the expensive operation.** M0 has no divider *and* no long multiply, so the compiler cannot turn `/1000` into a multiply-and-shift — even a constant divisor becomes an `__aeabi_idiv` call. The per-primitive division count is documented in the file header; `clamp`/`abs`/`add`/`sub`/`min`/`max` cost none. **`FAC_math_sqrt` is the one entry not to read as a cost**: it pays no division but is a fixed 16 shift-and-subtract steps, so budget it like a couple of divisions.

Accuracy of the table-free trig, measured against the real functions over the whole turn: `sin`/`cos` within 2 units out of 1000 and exact at the quadrant points, `atan2` within 0.18°. `FAC_math_sqrt` is **exact**, not approximated — largest `r` with `r*r <= v`, verified over 439 116 values covering every integer to 300 000 plus the neighbourhood of every perfect square in `int32_t`.

`sqrt` exists because it is the one primitive the centripetal speed estimate needs (`ω = √(a/r)`) and the only one the set was missing. Its trap is scaling, not accuracy: `sqrt(x·scale)` lands on **half** the scale, so keeping the result on the input's scale means pre-multiplying by that scale again — and then the argument still has to fit `int32_t`, which is what forces the caller to pick its units (for a melty brain, centi-rad/s fits and milli-rad/s overflows).

The whole chain is converted: `Mixes`/`SpecialFunctions` store `fac_value_t`, the mapper consumes it, and the mix/function boilerplate uses `FAC_math_clamp`. Verified on the generated code: **zero soft-float calls** in `fac_mapper.c`, `fac_mixes.c`, `fac_functions.c`, `fac_simple_tank_mix.c` and `fac_direct_link_function.c`, and the tank mix now costs **no division at all**.

Group 2 (raw fixed point) has since acquired the consumer it was written for: `fac_imu.c` and `Libraries/LSM6DS3.c` are integer too — **zero soft-float calls**, zero divisions in the driver, one division per `_mg` accessor and none per `_mdps`. The IMU was the last float island in the firmware; what remains is `map_float` in `fac_app.c`, outside every hot path.

### Planned: graphical mix/function editor

The idea is a browser tool, in the spirit of the parent repo's `TOOLS/FAC_jingle_composer.html`, where a mix or special function is assembled **graphically from blocks**, simulated on the PC against synthetic stick input, and then exported as the `.c`/`.h` pair ready to drop into `mixes_functions/`.

What makes it feasible is exactly the `fac_math.h` step above: **a mix has to be a composition of a closed set of known integer primitives, not arbitrary C.** Arbitrary C cannot be simulated in a browser. Thirteen known integer operations can — and being integer, the browser and the MCU produce *bit-identical* results, which floats would never have given. The exactness rules a simulator must mirror (notably: integer division truncates toward zero, so `Math.trunc` and never `Math.floor`) are written at the top of `fac_math.h`.

The open problem is **registration, not generation**. Emitting the two files is the easy part; a new mix also needs edits in three *other* files (the ID enum, the dispatcher `case`, the `#include`), which a file generator cannot perform by dropping files in. Either the tool emits those edits as a patch, or the dispatch becomes table-driven so that adding a mix is adding one table row — the second is the cleaner target and is worth keeping in mind when touching `fac_mixes.c` / `fac_functions.c`.

**[docs/README_MIX_EDITOR_API.md](docs/README_MIX_EDITOR_API.md) is the API reference for this tool** — the full contract the generated code has to respect: execution model (the chain runs *only* in `FAC_STATE_NORMAL`, and only for a mix/function a device actually links to), the value contract and the exactness rules a simulator must mirror, the immutable boilerplate, every `fac_math` primitive with its exact semantics / division count / range limit, the sensor API (IMU, battery, ADC, receiver) with its failure modes, state and time for stateful blocks, the hard rules for generated code, and both registration paths. Keep it in sync when a signature in `fac_math.h`, `fac_mixes.h`, `fac_functions.h` or a sensor header changes. Two things it documents that are not obvious from anywhere else: **the main loop never calls `FAC_IMU_update()`** (only telemetry does, so a mix reading the IMU must call it itself or it gets arbitrarily stale data), and **the five mapper settings have a hardcoded `max` of `200+10`**, so a 12th special function would register and run but be unlinkable to any device with nothing warning about it.

## Conventions

- Naming: `FAC_<module>_<action>()`; **uppercase `GET_`/`SET_`** marks accessors, and setters are usually `static` — modules expose behavior, not state. Module state lives in a single `static` struct instance per file.
- **Motors, servos, channels, and mix inputs are 1-based in public APIs**, arrays are 0-based — hence the pervasive `[n - 1]`. Mix/function *output indices*, by contrast, are 0-based.
- `TRUE`/`FALSE` (from `main.h`), not `stdbool`.
- Values crossing module boundaries are normalized **integers** `[-1000, +1000]` of type `fac_value_t` — **no floats anywhere in the mix/function/mapper chain**, M0 has no FPU. `fac_math.h` holds the primitives; `map_int32`/`map_uint32` in `fac_app.c` remain for arbitrary range conversions, `map_float` is now only used outside this chain.
- Comments and identifiers contain non-native-English spellings (`PROTORYPES`, `PUBBLIC`, `outouts`, `SPECIAL_FUNCITONS_NUMBER`, `FAC_std_reciever_init`). Match the existing spelling when referencing them; don't "fix" them casually — several are part of the public API surface.
- Tabs for indentation, K&R braces, doc blocks use `@brief`/`@note`/`@retval`/`@IMPORTANT`.

## Known issues

The list found during the API documentation pass is **closed**: #1–#4, #6, #7 and #9–#30 are fixed, #5 was withdrawn as a misdiagnosis. Full descriptions, with the mechanism and the fix applied to each, in [README_API.md § 11](docs/README_API.md#11-known-issues). **Numbering is stable** — a closed issue keeps its number and moves to [§ 11.1 Fixed](docs/README_API.md#111-fixed) or [§ 11.2 Withdrawn](docs/README_API.md#112-withdrawn-not-bugs); never renumber the others.

**#22–#29 came out of the IMU pass.** The two worth remembering as patterns rather than as fixed bugs: #22, where `avg = (avg + sample) / 2` inside a loop *looks* like an average of N samples but is an exponential filter whose noise floor is that of three samples regardless of N — a whole second of boot buying nothing; and #24, where a status field overwritten by a later init step silently **disarmed the `WHO_AM_I` check upstream of it**, so identification could fail with no visible consequence. Both were invisible from the outside: the firmware behaved plausibly in each case.

**#30 came from a user report** — a board flashed with 2.1.0 telling the FAC Tool it was 2.0.0. Worth remembering as a pattern: the write went to the EEPROM and the *settings array was never updated*, so the value the tool reads back is not the value that was "saved". Whenever a setting is changed outside `FAC_settings_SET_value()`, ask which of the two copies the USB read actually serves.

**#19–#21 were found from a live hardware report** (motors and servos kicking hard enough to brown out the supply on every FAC Tool "apply"), not from code reading — a reminder that hardware symptoms are worth chasing even when the code looks locally correct. #19 is the module re-init trap described above under *A module `init()` is therefore called on a live...*; #20 is the missing watchdog refresh described under *Watchdog*; #21 is the mapper's unmapped-motor gap, now closed by the `else` branches in `FAC_mapper_apply_to_devices()` mirroring what it already did for servos.

Lesson worth keeping: that list was a set of *suspicions*, not verified defects. Issue #5 turned out to be a misreading of working code and "fixing" it would have broken the jingles, while #17 — the only one with a real safety consequence left — was found by reading the code around #8, not from the list. Confirm the mechanism, and ask the user (who has the hardware) before changing behaviour.

**Not a defect — unimplemented feature**
8. `FAC_SPECIAL_FUNCTION_DC_SERVO_1ST/2ND/3RD` are in the enum and mappable (`200+8`…`200+10`) but have no `case` in `FAC_functions_update()`, so they output a constant `FAC_VALUE_ZERO`. The function itself was never written — this is a feature to implement, not a bug to fix.

Verified as *not* problems: the `settings[]` table and `enum FAC_SETTINGS_CODE` match exactly (65 entries, same order).

Nothing else is open: #8 above is the only outstanding item, and it is a feature to write rather than a defect.

## Debug switches (`Core/Inc/FAC_Code/config.h`, `DEBUG` builds only)

- `IM_TESTING_FAC_TOOL` — runs only MCU + EEPROM: skips the state machine and receiver init, and makes telemetry emit **simulated** channel/voltage/state/accel data. Use for FAC Tool development without a robot attached.
- `SERIAL_DEBUG` — enables serial debug prints.
- `DEBUG_UTILS` → `FUNCTION_CLONOMETER` — compiles `fac_debug_utils` (see [README_API.md § 8.19](docs/README_API.md#819-fac_debug_utils--on-target-profiling)), a TIM6 stopwatch at 1 µs/tick that returns elapsed microseconds, or `0` if the measured block exceeded 65.5 ms. This is the tool the whole performance pass was driven by — **measure before optimizing, the two wrong guesses in this file's history were both corrected by it**.
  - The measurement points are selected by `CRONOMETER_ENTIRE_FAC_APP` / `CRONOMETER_FAC_APP` / `CRONOMETER_FAC_MAPPER`. **Exactly one at a time**: there is a single TIM6 counter, so a measurement started inside another resets it and both results are wrong. A `#if` in `config.h` *counts* the enabled switches and raises `#error` on more than one — it must stay a count, an `&&` chain would only fire when all of them are on and would miss the real hazard of two.
  - Results land in `static volatile uint16_t` file-scope variables to be watched live from the debugger. `volatile` is not about concurrency: without it `-O3` deletes a variable that is only ever written.
- Firmware version constants live here too, with the bump policy (MAJOR = breaking, MINOR = backward-compatible feature, PATCH = fix) — and see the EEPROM factory-reset side effect noted above.
