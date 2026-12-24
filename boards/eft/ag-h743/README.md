# EFT ag-h743 board (PX4)

Provisional name. The schematic is `WK_FMU-2.0`, and every pin here comes from its netlist.

STM32H743VIT6, 16 MHz HSE, board_id 9903. Build: `make eft_ag-h743_default`.

Status: application and bootloader build; not flashed or bench-tested. Scope is first flight only, without the PMU.

## Schematic labels to confirm

The hardware has been in service for over two years without problems, so these look like
schematic labelling issues. They do not block power-on or flight; hardware has been asked what
the boards actually carry.

- **C3 and C4 read 2.2 uF on the 16 MHz crystal**, which a distributor lists with a 12 pF load.
  If HSE ever fails to start, `stm32_stdclockconfig()` leaves the MCU on HSI without the PLL, so
  baud rates are wrong and the console looks garbled.
- **U4 (74LVC2G240) has 2A, 2OE# and 2Y grounded**, which as drawn drives the unused gate's
  output into ground. SBUS goes through its other gate.

## Flashing

There is no USB. The PX4 bootloader (`make eft_ag-h743_bootloader`, about 40 KB) fills the first
128 KB flash sector at `0x08000000`. It listens at 921600 baud on USART1, the GPS connector, and on
UART7, the REC pair on FMU1 pins 13/15, and stays on the one where an uploader introduces itself.
The application is linked at `0x08020000` and has 1920 KB.

First time, over SWD (P1: 3.3V, GND, PA14 CLK, PA13 DATA), write
`extras/eft_ag-h743_bootloader.bin` at `0x08000000` and `eft_ag-h743_default.bin` at
`0x08020000`. NRST and BOOT0 are not on the header, so do not reuse PA13/PA14 in firmware.

After that, over a 3.3 V USB-TTL adapter on the GPS connector (receiver unplugged) or on REC: type
`reboot -b` in the console or the MAVLink shell (57600), then

    Tools/px4_uploader.py --port /dev/ttyUSB0 --baud-bootloader 921600 build/eft_ag-h743_default/eft_ag-h743_default.px4

With no valid application the bootloader stays put, so a failed upload can be retried. Break
detection on the RX line is off, so a floating REC line cannot hold the board in the bootloader.
The bootloader leaves PE10 (PWM OE#) high, so the ESC lines stay high impedance.

## Storage

Parameters, calibration and logs live on the soldered SD NAND. `init/rc.board_early` mounts it,
retries once and never formats it on a failed mount; the vehicle then boots with defaults and no
airframe and refuses to arm. Format a new, blank chip once by hand with
`mkfatfs -F 32 /dev/mmcsd0`, or create `/fs/microsd/.format` and reboot to wipe a used one.

DTCM is kept out of the heap because the SDMMC1 DMA cannot reach it: a transfer from there fails
and leaves the storage unusable until reboot. NuttX does not rebuild its objects when only the
defconfig changes, so run `git clean -fdX` in both NuttX submodules after editing it.

## Serial ports

| NuttX | MCU | TX/RX | FMU1 pins (TX/RX) | Schematic | PX4 role |
|---|---|---|---|---|---|
| ttyS0 | USART1 | PB14/PB15 | 10/8 | UM482 (a UM982) | GPS1 |
| ttyS1 | USART2 | PD5/PD6 | 22/20 | PMU | none yet |
| ttyS2 | USART3 | PB10/PB11 | 16/14 | FMU | TEL1 |
| ttyS3 | UART7 | PE8/PE7 | 13/15 | REC | console, 57600 |
| ttyS4 | UART8 | -/PE0 | -/21 | SBUS | RC |

The nets `UM482_*` and `PMU_*` are named from the far end (`UM482_TX` goes to the MCU RX).
Hardware says the receiver on that net is a UM982 (RTK). USART2 stays enabled so the numbering
does not move when the PMU is added.
Using REC as the console is a bring-up choice: there is no dedicated debug port, and FMU1 is the
only way out, so the console needs whatever board FMU1 plugs into. What REC connects to is not
known yet; move the console if it is in use.

## PWM outputs

| Output | Pin | Timer | FMU1 | Output | Pin | Timer | FMU1 |
|---|---|---|---|---|---|---|---|
| 1 | PD15 | TIM4_CH4 | 25 | 5 | PA0 | TIM5_CH1 | 33 |
| 2 | PD14 | TIM4_CH3 | 27 | 6 | PA1 | TIM5_CH2 | 35 |
| 3 | PD13 | TIM4_CH2 | 29 | 7 | PA2 | TIM5_CH3 | 37 |
| 4 | PD12 | TIM4_CH1 | 31 | 8 | PA3 | TIM5_CH4 | 39 |

All outputs go through an 8-bit level shifter whose OE# is PE10 (active low, 4.7k pull-up). The
lines are high impedance from reset until the end of `board_app_initialize()`, and again on every
`board_on_reset()`. Nothing pulls the ESC side low while they are disconnected, so check how the
ESCs behave on a floating line. DIR is tied high, so bidirectional DShot cannot work.

If `stm32_sdio_initialize()` fails, `board_app_initialize()` returns before it drives PE10 low, so
the outputs stay disabled: no PWM points at the SD NAND first. PWM1 to PWM4 share TIM4 and PWM5 to
PWM8 share TIM5, so each group runs at one rate (`PWM_MAIN_TIM0`, `PWM_MAIN_TIM1`). Keep 50 Hz
pumps or servos out of a motor group.

## Sensors

| Device | Bus | CS | Start |
|---|---|---|---|
| BMI088 accel | SPI2 (PA9, PC1, PC2_C) | PC0 | `bmi088 -A -s -b 2 start` |
| BMI088 gyro | SPI2 | PA8 | `bmi088 -G -s -b 2 start` |
| SPL06 | SPI2 | PB4 | `spl06 -s -b 2 start` |

The BMI088 INT pins are not connected, so the driver reads on a timer. The PWM ESCs report no RPM,
so `gyro_fft` is built for a dynamic notch from the gyro spectrum (`IMU_GYRO_FFT_EN` 1, bit 1 of
`IMU_GYRO_DNF_EN`). The BMI088 has no heater, so `temperature_compensation` is built for a thermal
calibration (`TC_G_ENABLE`, `TC_A_ENABLE`). `mc_autotune_attitude_control` is built for tuning.
Rotation (`-R`) is not set. Hardware says the board is mounted vertically, perpendicular to the
ground; which edge faces the nose and which faces up is still open, and can be measured on the
board if no layout arrives.

## Simulation on the board (SIH)

SIH is built in for bench work without a flying field: set `SYS_HITL` to 2 and `SYS_AUTOSTART`
to 1100 (SIH quadrotor X), then reboot. The physics model runs on the FMU, QGroundControl shows the
vehicle as if it were flying, and `pwm_out_sim` replaces the real outputs, so the ESC lines stay
quiet. It adds about 43 KB; the application uses 71.8% of its 1920 KB partition. Set `SYS_HITL`
back to 0 before connecting ESCs. `Tools/bench_test/sih/flight_mission.py` drives a full mission
this way over TEL1.

## Hardware-specific behaviour

- PLL1 uses the 8 to 16 MHz input range and flash uses 4 wait states, as RM0433 asks for a 16 MHz
  reference and a 240 MHz ACLK. Other PX4 H7 boards use the 4 to 8 MHz range and 2 wait states, so
  compare CPU load if this board looks slower.
- `stm32_boardinitialize()` closes the PC2 analog switch; without that SPI2 may read nothing on
  MISO. Sources disagree on its reset state for this package, and this has not been tried on a board.
- SBUS is inverted by U4, so `RC_INVERT_INPUT` is defined as a no-op. Otherwise `rc_input` would
  invert the UART again while scanning for SBUS.
- No magnetometer and no I2C on this board. The airframe's compass is in the M9N module on
  GNSS_CAN, which needs DroneCAN (see below). Until then `rc.board_defaults` takes heading from
  dual antenna GNSS (`GPS_1_PROTOCOL` 6, `EKF2_GPS_CTRL` 15, `EKF2_MAG_TYPE` 5, `SYS_HAS_MAG` 0).
  The driver recognises the UM982 by `UNIAGRICA` and requests `UNIHEADINGA` from there, which
  matches the receiver hardware confirmed. Test it before relying on it. The heading is also
  dropped until `SENS_GNSS0_HDG` is 2 and both antenna positions are set (`SENS_GNSS0_OFFX/Y/Z`,
  `SENS_GNSS0_AUXX/Y/Z`), and while the receiver's baseline differs from them by more than 20%.
  Those depend on the airframe, so they are not board defaults.
- No battery measurement on the board, so `board_adc` and `battery_status` are not built. The
  battery voltage is available on the vehicle's CAN bus, but the firmware does not read it yet:
  that needs the bus, the protocol and a driver (PX4's UAVCAN battery driver if it is DroneCAN).
  **Until then PX4 arms without any battery data and has no low battery failsafe**: watch the
  voltage on the ground station or the pack itself. Leave `CBRK_BAT_CHK` at 0: it is not needed for
  arming, and it would also silence the battery that is connected later. The supply checks
  (`CBRK_SUPPLY_CHK`) are skipped, as the board can't sense its supply.
- There is no FRAM, so parameters live on the soldered SD NAND (`/fs/microsd/params`).
- Logs share that SD NAND (about 512 MB, no card slot). `rc.board_defaults` sets
  `SDLOG_MAX_SIZE` 40 and `SDLOG_ROTATE` 95: with the 1 GiB default the cleanup target exceeds
  the device, and each new log would delete every older one. Without USB, logs come out over
  MAVLink FTP on a serial port, which is slow at 57600 baud.
- LED cathodes are on PE4 to PE6. Their anode goes to 5V through 430R, so the pins are open drain:
  a 3.3V push-pull high could leave the red LED glowing. The schematic ties that anode to the net
  `+5V_BUS`, which connects to nothing else, so the LEDs may not light at all.

## Not enabled yet

`GPIO_CAN1_*` and `GPIO_CAN2_*` in `board.h` follow the pins, not the net names: net CAN2 is
FDCAN1 (Motor_CAN) and net CAN1 is FDCAN2 (GNSS_CAN). The S pins (PD8, PA10) are pulled high,
which is silent mode; drive them low before enabling `uavcan`. The M9N and compass module sits on
GNSS_CAN, which is FDCAN2, so `CONFIG_BOARD_UAVCAN_INTERFACES` has to be 2 to reach it.

Also not enabled: PMU protocol, RTCM input on PB5 (UART5 RX, receive only; not needed, since the
correction radio connects to the UM982 directly), W25Q16 on SPI4
(PE11 to PE14), hardware watchdog.

## Open items

The same core board flies a small indoor quad and the outdoor crop sprayer. ESCs can be PWM on
PWM1 to PWM4, or CAN on Motor_CAN (FDCAN1): CAN ESCs report RPM for the dynamic notch, and need
`uavcan` with both interfaces, since GNSS_CAN is FDCAN2. Each airframe gets its own parameter file.

The vehicle is a quad, so the four motors fit in the TIM4 group (PWM1 to PWM4) and PWM5 to PWM8
stay free for 50 Hz loads. Still open: board name; FMU1 power source; which edge faces the nose and
up for `-R` (`SENS_BOARD_ROT` until then); which motor is on which output; PWM rate and range
across the five or more PWM ESC models; which airframe uses CAN ESCs, and their protocol; which CAN
bus carries the battery data, and in what protocol; whether the M9N and compass module on GNSS_CAN
speaks DroneCAN, and at what bitrate; UM982 antenna baseline.