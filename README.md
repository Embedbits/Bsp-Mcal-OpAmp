# OPAMP Peripheral Driver

This module provides an abstraction layer for the **operational amplifiers** (`OPAMPx`) of STM32 MCUs: the standalone
amplifier, the voltage follower and the programmable gain amplifier (PGA) with the non-inverting and the inverting gain,
the routing of the inputs and of the output (pins, DAC, ADC, other analog blocks), the normal and the high-speed mode and the
**calibration of the input offset**. It is a low-level MCAL module: it owns the operational amplifier hardware, the
application and the other modules never touch the registers.

The public interface (`OpAmp_Port.h`, `OpAmp_Types.h`) is **identical for all supported families**. The implementation
for a family lives in its own branch (`Dev/<Family>` for development, `Releases/<Family>` for the released versions), so
a module or an application written against the interface does not change when the MCU family changes.

This README is the landing page and the **specification of the interface** (master). The family branches contain their
own README with everything that is specific to the family: the instances of the device, their settings and the status of
the implementation.

> **Status (STM32H7, branch `Dev/STM32H7`): implemented.** Port of the STM32H5 module to OPAMP1 and OPAMP2 of the STM32H7
> lines (the same registers OPAMPx_CSR / OTR / HSOTR and procedures: RM0433, RM0399, RM0455, RM0468 chapter Operational
> amplifiers): the standalone amplifier, the follower, the PGA (non-inverting gain 2 / 4 / 8 / 16, inverting gain -1 / -3 / -7 /
> -15), the input selection, the speed mode, the trimming and the offset calibration. STM32H7R / STM32H7S (Ral family STM32H7RS)
> have no amplifier. The module compiles without warnings for the 22 STM32H7 lines, for the Cortex-M4 of the 6 dual-core lines
> and for the 4 STM32H7R / STM32H7S lines. Unit tests (Unity + CMock + RegMem, 73 test cases) pass on STM32H723, H743, H755,
> H7A3, H7B3, H7R3 and H7S7 (both amplifiers: the pins of OPAMP2, the rejection of an item of the other amplifier, the shared
> clock and reset; on STM32H7R / STM32H7S only the case of a line without the amplifier runs). Integration tests: the firmware
> builds for every STM32H7 and STM32H7R / STM32H7S preset; on NUCLEO-H723ZG, NUCLEO-H7A3ZI-Q and NUCLEO-H755ZI-Q the 3 cases of
> the configuration pass (read-back, changes of a disabled amplifier, OPAMP2 initialized and deinitialized while OPAMP1 keeps
> its configuration). The 5 cases which enable OPAMP1 need the fixture feature `OPAMP_OUT` (an enabled amplifier drives its
> output pad PC4, which is ETH_RMII_RXD0 on NUCLEO-H723ZG / NUCLEO-H755ZI-Q) and are ignored on the boards without it; built
> with `OPAMP_OUT` they pass on NUCLEO-H7A3ZI-Q, where PC4 is free (start-up, follower, PGA 2 / 4 / 8 / 16, high-speed mode,
> calibration).
>
> **STM32H7 specifics and deviations from the proposal above** (the family branches of the other families follow the
> same interface, see the notes):
>
> - **Two amplifiers, pins per amplifier.** The inputs and the output are lists of pin items generated from the STM32CubeMX
>   database and checked against the tables of the reference manuals (`OpAmp_Pins.h`, `OpAmp_PinLut.h`); every item belongs to
>   one amplifier: OPAMP1 - `OPAMP_INPUT_PLUS_PIN_OPAMP1_PB0` (VP_SEL = 00), `OPAMP_INPUT_PLUS_DAC1_OUT1` (01),
>   `OPAMP_INPUT_MINUS_PIN_OPAMP1_PC5` (INM0), `OPAMP_INPUT_MINUS_PIN_OPAMP1_PA7` (INM1), `OPAMP_OUTPUT_PIN_OPAMP1_PC4`; OPAMP2 -
>   `OPAMP_INPUT_PLUS_PIN_OPAMP2_PE9`, `OPAMP_INPUT_PLUS_DAC1_OUT2`, `OPAMP_INPUT_MINUS_PIN_OPAMP2_PE8` (INM0),
>   `OPAMP_INPUT_MINUS_PIN_OPAMP2_PG1` (INM1), `OPAMP_OUTPUT_PIN_OPAMP2_PE7`; `OPAMP_INPUT_MINUS_FEEDBACK` (follower,
>   non-inverting PGA) belongs to both. The pins are the same on all 22 lines (union of the packages; the reference manuals
>   note that OPAMPx_VOUT does not exist on every package). An item of the other amplifier is rejected by `OpAmp_Init`,
>   `OpAmp_Set_InputPlus` and `OpAmp_Set_InputMinus` before any register is written, the getters return the item of the
>   amplifier. `OpAmp_InitInputPlusGpio`, `OpAmp_InitInputMinusGpio` and `OpAmp_InitOutputGpio` accept the items of both.
> - **Shared clock and reset.** The two amplifiers share one clock enable bit (OPAMPEN) and one reset bit (OPAMPRST) of the
>   RCC. `OpAmp_Init` of an amplifier resets the peripheral through the Rcc module only while the other amplifier is not in use,
>   otherwise it writes the reset value of the control register of the amplifier (the trimming registers keep their values).
>   `OpAmp_Deinit` resets the peripheral and disables its clock only when the last amplifier in use is deinitialized, otherwise
>   it writes the reset value of the control register of the amplifier.
> - **Waits measured with the cycle counter.** The amplifier has no ready flag and the calibration needs the time to verify
>   every trimming code. The waits are measured in time with the cycle counter of the `Dwt` module (`Dwt_Get_CycleCounter` at
>   the start of the wait, `Dwt_Get_ElapsedTime_us` in `OpAmp_Task`), so their length does not depend on how often
>   `OpAmp_Task` is called; the task only has to be called often enough to react soon after the wait. `OpAmp_Set_PeriphActive`
>   returns at once (state `OPAMP_STATE_STARTING` until `opAmp_Config_t::StartUpTime_us` elapsed, then `OPAMP_STATE_READY`)
>   and `OpAmp_Set_Calibration` starts a calibration, which `OpAmp_Task` advances (state `OPAMP_STATE_CALIBRATING`). The
>   default start-up time is 4 us (DS12110: tWAKEUP of the amplifier is 3.2 us at most in the normal and 2.8 us in the
>   high-speed mode, rounded up); every trimming code is verified for 1 ms (CALOUT needs up to 1 ms after a change of the
>   trimming value, tOFFTRIMmax, RM0433 29.3.5). `OpAmp_Init` returns an error when the cycle counter does not run
>   (`Dwt_Get_State`): the application initializes `Dwt` (`Dwt_Init` with the cycle counter active) and the clock (`Rcc_Init`,
>   which sets `SystemCoreClock`) first. Limits: `Dwt_Reset_CycleCounter` shall not be called while an amplifier starts or is
>   calibrated; when the counter stops (Sleep, Stop) the wait gets longer, never shorter; when `Dwt` is deinitialized during a
>   wait, the wait does not end.
> - **Calibration.** Binary search of the lowest code at which `CALOUT` is reset, first the NMOS pair (`CALSEL` = 11), then the
>   PMOS pair (`CALSEL` = 01), for the speed mode of the amplifier (the reference manual increments the code from 0, the binary
>   search finds the same first code with at most six codes per pair). A failing search restores the trimming registers and the
>   trimming source; a successful one selects `OPAMP_TRIM_USER`. `OpAmp_Get_CalibrationResult` (none, running, done, failed) and
>   `OpAmp_Get_TrimmingSource` as on STM32H5.
> - **ADC connection.** The output is permanently routed to the ADC (the Adc module selects the channel), so there is no
>   register: `OPAMP_FUNCTION_ACTIVE` is the only accepted value of `AdcConnection`, `OpAmp_Get_AdcConnection` returns it.
> - **Lock.** The amplifier has no lock register: `OpAmp_Set_Lock` and `OpAmp_Get_LockState` return `OPAMP_REQUEST_ERROR`, the
>   configuration with `Lock = OPAMP_FUNCTION_ACTIVE` is rejected.
> - **Gain codes.** Only the plain codes of the PGA (`PGA_GAIN` = 0000 to 0011 and 1000 to 1011) are used; the codes with the
>   filtering node (01xx, 11xx) are not part of this version.
> - **Changes.** `OpAmp_Set_Mode`, `OpAmp_Set_Gain`, `OpAmp_Set_InputPlus`, `OpAmp_Set_InputMinus` and `OpAmp_Set_SpeedMode`
>   work on a disabled amplifier only; `OpAmp_Set_Mode` sets the inverting input and the gain of the mode to their defaults
>   (INM0 of the amplifier or the internal feedback, the lowest gain). The trimming can be written while the amplifier is enabled.
> - **Lines without the amplifier.** STM32H7R / STM32H7S have no `OPAMP1`: every function checks the CMSIS definition, returns
>   `OPAMP_REQUEST_ERROR` and suppresses the parameters.
> - **Device errata of the STM32H7 lines (bug AB#2323).** ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used"
>   (STM32H742 / H743 / H750 / H753, revision Y only): signal limitations may be observed when `OPAHSM` is set, no workaround;
>   the module does not read the silicon revision, the application keeps `OPAMP_SPEED_NORMAL` on a device of revision Y.
>   ES0445 Rev 6, ES0478 Rev 12 and ES0491 Rev 9 list no OPAMP erratum.

---

## Intent and purpose

- An internal operational amplifier saves a component and a board area in the typical analog front ends of a
  microcontroller: the **amplification of a sensor signal** before the ADC (a thermocouple, a shunt, a bridge), the
  **buffering** of a high impedance source or of the DAC output, the **current sense** of a motor or a power converter
  (PGA directly connected to the ADC), a simple active filter around the amplifier with external parts.
- The configuration of an operational amplifier is a set of connected choices (which input goes where, which gain, which
  internal feedback), and the offset of the input stage has to be trimmed for a precise measurement. The user chooses *the
  function* (a follower, a PGA with the gain 8, a standalone amplifier), the module chooses the selection bits, enables the
  amplifier in the right order, waits for the start-up and runs the calibration.
- The module hides the differences between the families: the number of the amplifiers, the input multiplexers, the
  gain values, the connection to the ADC and the DAC, the speed modes and the calibration method differ, the interface stays the
  same.

What the module is **not**: it does not design the external network around a standalone amplifier, it does not measure the
voltage (the Adc module) and it does not generate the signal that is amplified (the Dac module). The pins that it uses are
put in the analog mode by the module; their assignment follows from the selected function.

---

## Concept

An instance is identified by `opAmp_PeriphId_t`. The function is selected by `opAmp_Mode_t`:

| Mode | Behaviour |
|---|---|
| `OPAMP_MODE_STANDALONE` | The amplifier with all three terminals on the pins (non-inverting input, inverting input, output); the gain is set by the external parts. |
| `OPAMP_MODE_FOLLOWER` | The output is connected to the inverting input inside the chip; the gain is 1, the inverting pin is free for another use. |
| `OPAMP_MODE_PGA_NON_INVERTING` | The internal feedback resistors give the non-inverting gain (`OPAMP_GAIN_2` ... the gains of the device). |
| `OPAMP_MODE_PGA_INVERTING` | The internal resistors with the signal on the inverting input give the inverting gain (negative values). |

Further items of `opAmp_Config_t`:

| Item | Meaning |
|---|---|
| **Non-inverting input** (`InputPlus`) | A pin, or the DAC output where the device has the connection (the DAC then feeds the amplifier directly). |
| **Inverting input** (`InputMinus`) | A pin, the internal feedback (PGA, follower). |
| **Gain** | The gain of the PGA from the list of the device. |
| **Speed mode** | `OPAMP_SPEED_NORMAL` or `OPAMP_SPEED_HIGH` (a better slew rate for a higher consumption). |
| **Output** | The pin, and/or the internal connection to the ADC (the output is converted without the pin). |
| **Trimming** | `OPAMP_TRIM_FACTORY` (the factory values, the default), `OPAMP_TRIM_USER` (the values found by `OpAmp_Set_Calibration` or given by the application). |
| **Lock** | The configuration is frozen until the next reset, where the device has it. |

Rules:

1. `OpAmp_Init` configures the instance and leaves it **disabled**; the output of a disabled amplifier is in the high impedance
   state. `OpAmp_Set_PeriphActive` enables it and waits for the start-up time; `OpAmp_Get_PeriphState` tells
   `OPAMP_STATE_DISABLED`, `OPAMP_STATE_STARTING`, `OPAMP_STATE_READY`, `OPAMP_STATE_CALIBRATING`.
2. The mode, the inputs, the gain and the speed mode are changed on a disabled amplifier (hardware rule of most families); the
   call on an enabled amplifier returns an error and nothing changes. Where the hardware allows a gain change on the fly
   the family README says so.
3. `OpAmp_Set_Calibration` runs the calibration of the input offset (the amplifier is disconnected from the pins during
   it, the output is undefined), finds the trimming values for both input pairs of the stage and stores them
   in the module so that `OPAMP_TRIM_USER` uses them; `OpAmp_Get_Trimming` returns them (the application can store them
   in the flash and write them back by `OpAmp_Set_Trimming` after the next reset).
4. The input signal of a PGA must stay below the supply divided by the gain, otherwise the output saturates; the module cannot
   check it.
5. All parameters are checked before a register is written; an amplifier of a lock configuration refuses every change.

---

## Supported families

Every family gets its own story, its own tasks and its own branches `Dev/<Family>` and `Releases/<Family>` cut from this
master.

| Family | Branch | Amplifiers | Status |
|---|---|---|---|
| STM32H5 | `Dev/STM32H5` | `OPAMP1` on STM32H503 and the H5E / H5F lines: rail-to-rail inputs, standalone, follower, PGA with the non-inverting gain 2 / 4 / 8 / 16 and the inverting gain -1 / -3 / -7 / -15, factory and application trimming, high-speed mode, the non-inverting input from the pin or the DAC output, the output to the ADC; no amplifier on the other STM32H5 lines, no lock | implemented |
| STM32G4 | `Dev/STM32G4` | `OPAMP1` ... `OPAMP6`, PGA with the higher gains, the connection to the ADC and the filtering inputs | planned |
| STM32L4 | `Dev/STM32L4` | `OPAMP1`, `OPAMP2`, PGA | planned |
| STM32H7 | `Dev/STM32H7` | `OPAMP1`, `OPAMP2` on the STM32H7 lines (none on STM32H7R / STM32H7S): standalone, follower, PGA with the non-inverting gain 2 / 4 / 8 / 16 and the inverting gain -1 / -3 / -7 / -15, pins per amplifier, speed mode, trimming and offset calibration, shared clock and reset of the RCC | implemented |
| STM32U5 | `Dev/STM32U5` | `OPAMP1` (and further instances on the lines that have them) | planned |
| STM32U3 | `Dev/STM32U3` | device dependent | planned |
| STM32F4, STM32F7 | `Dev/STM32F4`, `Dev/STM32F7` | no operational amplifier on the device - the module is a stub that returns `OPAMP_REQUEST_ERROR` | planned |

A function without a meaning in a family stays in the interface, returns `OPAMP_REQUEST_ERROR` and suppresses the unused
parameters (for example a gain or a mode that the device does not have, the second amplifier of a device that has one,
the lock on a family without it).

---

## Public interface in short (proposal)

| Group | Functions |
|---|---|
| Module management | `OpAmp_Get_ModuleVersion`, `OpAmp_Init`, `OpAmp_Deinit`, `OpAmp_Task`, `OpAmp_Get_DefaultConfig` |
| Control | `OpAmp_Set_PeriphActive`, `OpAmp_Set_PeriphInactive`, `OpAmp_Get_PeriphState` |
| Function | `OpAmp_Set_Mode` / `Get`, `OpAmp_Set_Gain` / `Get`, `OpAmp_Set_InputPlus` / `Get`, `OpAmp_Set_InputMinus` / `Get`, `OpAmp_Set_SpeedMode` / `Get`, `OpAmp_Set_AdcConnection` / `Get` |
| Calibration | `OpAmp_Set_Calibration`, `OpAmp_Get_Trimming`, `OpAmp_Set_Trimming`, `OpAmp_Set_TrimmingSource` |
| Lock | `OpAmp_Set_Lock`, `OpAmp_Get_LockState` |
| Pins | `OpAmp_InitInputPlusGpio`, `OpAmp_InitInputMinusGpio`, `OpAmp_InitOutputGpio` |

```c
opAmp_ModuleVersion_t OpAmp_Get_ModuleVersion  ( void );

opAmp_RequestState_t  OpAmp_Init               ( const opAmp_Config_t * const opAmpConfig );
opAmp_RequestState_t  OpAmp_Deinit             ( opAmp_PeriphId_t periphId );
void                  OpAmp_Task               ( void );
opAmp_RequestState_t  OpAmp_Get_DefaultConfig  ( opAmp_Config_t * const opAmpConfig );

opAmp_RequestState_t  OpAmp_Set_PeriphActive   ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Set_PeriphInactive ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Get_PeriphState    ( opAmp_PeriphId_t periphId, opAmp_State_t * const opAmpState );

opAmp_RequestState_t  OpAmp_Set_Mode           ( opAmp_PeriphId_t periphId, opAmp_Mode_t mode );
opAmp_RequestState_t  OpAmp_Set_Gain           ( opAmp_PeriphId_t periphId, opAmp_Gain_t gain );
opAmp_RequestState_t  OpAmp_Set_InputPlus      ( opAmp_PeriphId_t periphId, opAmp_InputPlus_t inputPlus );
opAmp_RequestState_t  OpAmp_Set_InputMinus     ( opAmp_PeriphId_t periphId, opAmp_InputMinus_t inputMinus );
opAmp_RequestState_t  OpAmp_Set_SpeedMode      ( opAmp_PeriphId_t periphId, opAmp_SpeedMode_t speedMode );

opAmp_RequestState_t  OpAmp_Set_Calibration    ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Get_Trimming       ( opAmp_PeriphId_t periphId, opAmp_Trimming_t * const trimming );
opAmp_RequestState_t  OpAmp_Set_Trimming       ( opAmp_PeriphId_t periphId, const opAmp_Trimming_t * const trimming );

opAmp_RequestState_t  OpAmp_Set_Lock           ( opAmp_PeriphId_t periphId );
```

Every function returns `OPAMP_REQUEST_OK` / `OPAMP_REQUEST_ERROR` and checks its parameters and the state of the module
before it touches a register.

| Type | Meaning |
|---|---|
| `opAmp_Config_t` | Instance, mode, gain, inputs, speed mode, ADC connection, trimming source, output pin, lock request |
| `opAmp_Gain_t` | `OPAMP_GAIN_2` ... for the non-inverting PGA, `OPAMP_GAIN_MINUS_1` ... for the inverting one - only the gains of the device are defined |
| `opAmp_Trimming_t` | The trimming values of the two input pairs of the stage (opaque numbers of the family) |
| `opAmp_State_t` | `OPAMP_STATE_DISABLED`, `OPAMP_STATE_STARTING`, `OPAMP_STATE_READY`, `OPAMP_STATE_CALIBRATING` |

---

## Usage

### Sensor amplifier: PGA with the gain 8, the output converted by the ADC

```c
#include "OpAmp_Port.h"

opAmp_Config_t opAmpConfig;

(void)OpAmp_Get_DefaultConfig( &opAmpConfig );

opAmpConfig.PeriphId      = OPAMP_PERIPH_1;
opAmpConfig.Mode          = OPAMP_MODE_PGA_NON_INVERTING;
opAmpConfig.Gain          = OPAMP_GAIN_8;
opAmpConfig.InputPlus     = OPAMP_INPUT_PLUS_OPAMP1_PIN0;      /* the sensor signal              */
opAmpConfig.AdcConnection = OPAMP_FUNCTION_ACTIVE;             /* the output goes to the ADC     */

(void)OpAmp_Init( &opAmpConfig );
(void)OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 );

/* the Adc module converts the internal channel of the amplifier output */
```

### Buffer for the DAC output with the offset calibration

```c
opAmpConfig.Mode      = OPAMP_MODE_FOLLOWER;
opAmpConfig.InputPlus = OPAMP_INPUT_PLUS_DAC_OUT1;             /* the DAC output feeds the amplifier */
(void)OpAmp_Init( &opAmpConfig );

(void)OpAmp_Set_Calibration( OPAMP_PERIPH_1 );                 /* user trimming, the values stay in the module */
(void)OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 );
```

---

## Behaviour and limits

- **Disabled output.** A disabled amplifier has a high impedance output; an enabled one drives the pin even when the
  rest of the firmware is not running - the pin must not be loaded by another driver.
- **Offset.** The factory trimming gives the offset of the order of 10 mV, the calibration of the application
  improves it to the order of 1 mV (the values are in the datasheet). The calibration depends on the temperature and the
  supply; repeat it when the conditions change. The calibration disconnects the pins - do not run it while the amplifier
  is a part of an active measurement.
- **Gain and saturation.** The output range is limited by the supply (rail-to-rail); with the gain `G` the input must
  stay below `VDDA / G`. The bandwidth (gain-bandwidth product) falls with the gain; the high-speed mode improves the
  slew rate.
- **Start-up.** The amplifier needs a start-up time after the enable; the module waits for it (the state
  `OPAMP_STATE_STARTING`), the output is valid in `OPAMP_STATE_READY` only.
- **Not part of the first version:** the dynamic switching between the input pairs (the timer controlled multiplexer of
  some families), the filtering inputs of the PGA of STM32G4 beyond the plain selection, the low-power mode in the
  Stop mode.

---

## Dependencies

- **Rcc** - peripheral clock and reset
- **Gpio** - input and output pins in the analog mode
- **Dwt** - cycle counter as the time base of the start-up and calibration waits (`Core/Dwt`)
- **Dac** - the DAC output as the non-inverting input (configured by its own module)
- **Adc** - the converter of the internal output channel (configured by its own module)
- **RAL (Register Abstraction Layer)** - used internally to access the registers

All mandatory RCC and GPIO configurations are handled internally.

---

## Testing

- **Unit tests** (host, Unity + CMock + RegMem): the combinations of the mode, the inputs and the gain (accepted and
  rejected), the order of the writes at the enable and at the disable, the calibration algorithm against a simulated
  comparison flag (the binary search of the trimming values, the failing calibration), the trimming storage, the rejected
  changes of an enabled and of a locked amplifier.
- **Integration tests** (target, probe-rs): the gain error of every PGA setting measured by the ADC with a DAC
  stimulus, the offset before and after the calibration, the follower with the DAC input, the high-speed mode slew rate.

---

## Interface conventions

The module follows the common rules of the MCAL layer, so that it behaves like the other modules:

- **Lists instead of free members.** Everything that the hardware restricts (the pins, the kernel clock sources, the DMA
  channels, the triggers and the other selectable sources) is a `typedef enum` list with exactly the items that are valid
  for the device line; a pin is an item `OPAMP_<SIGNAL>_PIN_<INSTANCE>_P<port><pin>` and there is an `*_UNUSED` item. A choice
  that is not in the list cannot be written.
- **Own peripheral only.** The module calls only the registers / LL functions of its own peripheral. The clocks, the
  interrupts, the pins, the DMA and the EXTI lines go through the API of the Rcc, Nvic, Gpio, Gpdma and Exti modules; a
  missing function is added to that module, it is not bypassed.
- **Init verifies itself.** `OpAmp_Init` checks the result at the end; when it is not as required, the module is
  deinitialized and an error is returned. The waiting for the hardware is a loop on the register state with a timeout,
  never a blind delay.
- **Transfer modes.** Where the module moves data, the POLL (served by `OpAmp_Task`), ISR and DMA modes have the same
  configuration structure, the same request and the same callbacks (error, half transfer, transfer complete).
- **Flags and states are enums of the module** (`opAmp_FunctionState_t`, `opAmp_FlagState_t`), the limits and the constants are
  named, there are no magic numbers in the interface.
- **Unsupported functions stay.** A function without a meaning in a family keeps its signature, suppresses the unused
  parameters and returns `OPAMP_REQUEST_ERROR`.
- **Documentation.** Every function and type has a Doxygen description, the main header has the `\defgroup`.

---

## Repository layout and branches

The master holds this README and the license. The family branches (`Dev/<Family>`, `Releases/<Family>`) hold:

| Path | Content |
|---|---|
| `README.md` | README of the family: the instances of the device, specifics, errata, status |
| `OpAmp_Port.h`, `OpAmp_Types.h` | Public interface (identical in all families) |
| `OpAmp*.c`, `OpAmp.h` | Implementation of the family |
| `CMakeLists.txt` | Library `OpAmp_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + CMock + RegMem) |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

A change of the public interface is made in all families.

---

## CMake integration

```cmake
target_link_libraries( User_Lib PRIVATE OpAmp_Lib )
```

1. Link `OpAmp_Lib` to your CMake library.
2. Include `OpAmp_Port.h` in your project.
3. Configure the module as needed for your hardware.

---

## License

This project is licensed under the **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** - [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.
