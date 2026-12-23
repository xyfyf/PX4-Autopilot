/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * @file OutputStallGuard.hpp
 *
 * Detects that the thread driving the outputs does not run anymore while they are active, or that it runs without getting
 * new commands. PWM timers keep generating the last pulse width on their own, and neither termination nor the kill switch can
 * get through a stalled output thread.
 *
 * tick() is called from a periodic timer interrupt, everything else from the output thread, in this order:
 * startFrame(), feed(), setActive(true) before writing outputs that can run a motor, write them if frameValid(), and only once safe
 * outputs are written setActive(false) and release().
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <px4_platform_common/atomic.h>

class OutputStallGuard
{
public:
	static constexpr hrt_abstime TICK_INTERVAL = 10000;   ///< expected interval of tick() [us]
	static constexpr hrt_abstime MIN_TIMEOUT = 150000;    ///< the output thread runs at least every 50 ms [us]

	/** @param timeout_us 0 disables the guard */
	void setTimeout(uint32_t timeout_us)
	{
		_timeout.store((timeout_us > 0 && timeout_us < MIN_TIMEOUT) ? MIN_TIMEOUT : timeout_us);
	}

	/** The output thread starts to compute new outputs */
	void startFrame() { _frame_trigger_count = _trigger_count.load(); }

	/** The output thread is alive and has up-to-date commands */
	void feed() { _feed_count.fetch_add(1); }

	/** @return false if the interrupt took over since startFrame(): the outputs computed since then are outdated, do not write them */
	bool frameValid() const { return _frame_trigger_count == _trigger_count.load(); }

	/** Watch the output thread */
	void setActive(bool active) { _active.store(active); }

	/** @return true after a stall: the outputs must stay stopped until release() */
	bool latched() const { return _latched.load(); }

	/** Allow outputs again after a stall. Only call this while not active */
	void release() { _latched.store(false); }

	/**
	 * @return true if the outputs must be stopped now
	 */
	bool tick(const hrt_abstime &now)
	{
		const uint32_t feed_count = _feed_count.load();
		const uint32_t timeout = _timeout.load();
		// Only count time during which this interrupt was running too: if the whole CPU was stopped (e.g. flash erase),
		// the output thread did not get the chance to run yet
		const hrt_abstime elapsed = now - _last_tick;
		_last_tick = now;

		if (feed_count != _last_feed_count || !_active.load() || timeout == 0) {
			_last_feed_count = feed_count;
			_stalled_time = 0;
			_triggered = false;
			return false;
		}

		_stalled_time += (elapsed < 2 * TICK_INTERVAL) ? elapsed : 2 * TICK_INTERVAL;

		if (_stalled_time > timeout && !_triggered) {
			_triggered = true;
			_latched.store(true);
			_trigger_count.fetch_add(1);
		}

		return _triggered;
	}

	uint32_t triggerCount() const { return _trigger_count.load(); }

private:
	px4::atomic<uint32_t> _timeout{0};
	px4::atomic<uint32_t> _feed_count{0};
	px4::atomic<uint32_t> _trigger_count{0};
	px4::atomic_bool _active{false};
	px4::atomic_bool _latched{false};

	uint32_t _frame_trigger_count{0}; ///< only accessed from the output thread

	// only accessed from tick()
	uint32_t _last_feed_count{0};
	hrt_abstime _last_tick{0};
	hrt_abstime _stalled_time{0};
	bool _triggered{false};
};
