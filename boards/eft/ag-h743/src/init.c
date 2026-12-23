/****************************************************************************
 *
 *   Copyright (c) 2021 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file init.c
 *
 * FMU-specific early startup code. This file implements the
 * board_app_initialize() function that is called early by nsh during startup.
 *
 * Code here is run before the rcS script is invoked; it should start required
 * subsystems and perform board-specific initialisation.
 */

#include "board_config.h"

#include <syslog.h>

#include <nuttx/config.h>
#include <assert.h>
#include <nuttx/board.h>
#include <nuttx/clock.h>
#include <nuttx/wdog.h>
#include <nuttx/sdio.h>
#include <nuttx/mmcsd.h>
#include <arch/board/board.h>
#include "arm_internal.h"
#include "hardware/stm32_syscfg.h"
#include "stm32_pwr.h"
#include "stm32_rtc.h"
#include "stm32_wdg.h"

#include <drivers/drv_hrt.h>
#include <drivers/drv_board_led.h>
#include <systemlib/px4_macros.h>
#include <px4_arch/io_timer.h>
#include <px4_platform_common/init.h>
#include <px4_platform/gpio.h>
#include <px4_platform/board_dma_alloc.h>

#include <mpu.h>

__BEGIN_DECLS
extern void led_init(void);
extern void led_on(int led);
extern void led_off(int led);
__END_DECLS

/************************************************************************************
 * Name: board_peripheral_reset
 *
 * Description:
 *
 ************************************************************************************/
__EXPORT void board_peripheral_reset(int ms)
{
	UNUSED(ms);
}

/************************************************************************************
 * Name: board_on_reset
 *
 * Description:
 * Optionally provided function called on entry to board_system_reset
 * It should perform any house keeping prior to the rest.
 *
 * status - 1 if resetting to boot loader
 *          0 if just resetting
 *
 ************************************************************************************/
__EXPORT void board_on_reset(int status)
{
	/* Disconnect the ESC lines first; they are reconnected at the end of board_app_initialize() */
	px4_arch_configgpio(GPIO_PWM_OE_N);

	for (int i = 0; i < DIRECT_PWM_OUTPUT_CHANNELS; ++i) {
		/* Drive low until PWM takes the pin over: the ESC sees no throttle, and a neighbouring channel cannot couple into an unassigned one. */
		px4_arch_configgpio(io_timer_channel_get_gpio_output(i));
	}

	/*
	 * On resets invoked from system (not boot) ensure we establish a low
	 * output state on PWM pins to disarm the ESC and prevent the reset from potentially
	 * spinning up the motors.
	 */
	if (status >= 0) {
		up_mdelay(100);
	}
}

/************************************************************************************
 * Name: stm32_boardinitialize
 *
 * Description:
 *   All STM32 architectures must provide the following entry point.  This entry point
 *   is called early in the initialization -- after all memory has been configured
 *   and mapped but before any devices have been initialized.
 *
 ************************************************************************************/
__EXPORT void stm32_boardinitialize(void)
{
	/* Reset PWM first thing */
	board_on_reset(-1);

	/* configure LEDs */
	board_autoled_initialize();

	/* configure pins */
	const uint32_t gpio[] = PX4_GPIO_INIT_LIST;
	px4_gpio_init(gpio, arraySize(gpio));

	/*
	 * BMI_SDO is on PC2_C. This package has no separate PC2 pad, and SPI2_MISO only
	 * reaches PC2_C through the analog switch, so close it rather than rely on its reset state.
	 */
	modifyreg32(STM32_SYSCFG_PMC, SYSCFG_PMC_PC2SO, 0);

	/* configure SPI interfaces */
	stm32_spiinitialize();

}

/* Up for 10 s: reset the bootloader's count of failed boots (BOARD_BOOT_ATTEMPTS in hw_config.h) */
static void boot_succeeded(void *arg)
{
	stm32_pwr_enablebkp(true);
	putreg32(0, STM32_RTC_BK2R);
	stm32_pwr_enablebkp(false);
}

/* The output stall guard, all drivers and hrt_absolute_time() depend on the HRT interrupt, while the hardware watchdog is
 * fed by the system tick: reset if only the HRT stopped. Otherwise the timers would keep driving the ESCs at the last throttle. */
#define HRT_CHECK_INTERVAL MSEC2TICK(100)
#define HRT_CHECK_TIMEOUT  8 /* intervals */
static volatile uint32_t hrt_alive_count;

static void hrt_alive(void *arg)
{
	hrt_alive_count++;
}

static void hrt_check(wdparm_t arg)
{
	static uint32_t last_count;
	static unsigned stopped;

	stopped = (hrt_alive_count == last_count) ? stopped + 1 : 0;
	last_count = hrt_alive_count;

	if (stopped >= HRT_CHECK_TIMEOUT) {
		PANIC(); /* saves a crash log and resets */
	}

	wd_start((struct wdog_s *)arg, HRT_CHECK_INTERVAL, hrt_check, arg);
}

/****************************************************************************
 * Name: board_app_initialize
 *
 * Description:
 *   Perform application specific initialization.  This function is never
 *   called directly from application code, but only indirectly via the
 *   (non-standard) boardctl() interface using the command BOARDIOC_INIT.
 *
 * Input Parameters:
 *   arg - The boardctl() argument is passed to the board_app_initialize()
 *         implementation without modification.  The argument has no
 *         meaning to NuttX;
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   any failure to indicate the nature of the failure.
 *
 ****************************************************************************/
__EXPORT int board_app_initialize(uintptr_t arg)
{
	/* Need hrt running before using the ADC */
	px4_platform_init();

	static struct hrt_call boot_succeeded_call;
	hrt_call_after(&boot_succeeded_call, 10 * 1000 * 1000, boot_succeeded, NULL);

	/* Reset if the CPU locks up: a fault with a bad stack pointer never reaches the crash handler, so the timers
	 * would keep driving the ESCs at the last throttle. The system tick feeds it (WATCHDOG_AUTOMONITOR). */
	stm32_iwdginitialize(CONFIG_WATCHDOG_DEVPATH, STM32_LSI_FREQUENCY);

	static struct hrt_call hrt_alive_call;
	hrt_call_every(&hrt_alive_call, 50 * 1000, 50 * 1000, hrt_alive, NULL);
	static struct wdog_s hrt_check_wdog;
	wd_start(&hrt_check_wdog, HRT_CHECK_INTERVAL, hrt_check, (wdparm_t)&hrt_check_wdog);

	/* configure the DMA allocator */
	if (board_dma_alloc_init() < 0) {
		syslog(LOG_ERR, "[boot] DMA alloc FAILED\n");
	}

	/* initial LED state */
	drv_led_start();
	led_off(LED_RED);
	led_off(LED_BLUE);

	/* No prompt: a stray byte on the REC line would hold the boot after a crash until somebody presses B */
	if (board_hardfault_init(2, false) != 0) {
		led_on(LED_BLUE);
	}

#ifdef CONFIG_MMCSD
	int ret = stm32_sdio_initialize();

	if (ret != OK) {
		led_on(LED_BLUE);
		return ret;
	}

#endif

	/* Configure the HW based on the manifest */
	px4_platform_configure();

	/* Enable the level shifter. Until now its outputs were high impedance, so the ESC lines floated;
	 * the low level from board_on_reset() was on the MCU side only. */
	px4_arch_gpiowrite(GPIO_PWM_OE_N, 0);

	return OK;
}
