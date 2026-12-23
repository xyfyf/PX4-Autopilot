/****************************************************************************
 *
 *   Copyright (C) 2021 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include <array>

#include <parameters/param.h>
#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_test.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mixer_module.hpp"

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#define PARAM_PREFIX "PWM_MAIN"
#else
#define PARAM_PREFIX "HIL_ACT"
#endif

static constexpr int MAX_NUM_OUTPUTS = 8;
static constexpr int DISARMED_VALUE = 900;
static constexpr int FAILSAFE_VALUE = 800;
static constexpr int MIN_VALUE = 1000;
static constexpr int CENTER_VALUE = 1500;
static constexpr int MAX_VALUE = 2000;

class MixerModuleTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
	}

	int update(MixingOutput &mixing_output)
	{
		mixing_output.update();
		// make sure output_limit switches to ON (if outputs enabled)
		px4_usleep(50000 * 2);
		mixing_output.update();
		mixing_output.update();
		return 3; // expected number of output updates
	}

};

class OutputModuleTest : public OutputModuleInterface
{
public:
	OutputModuleTest() : OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default) {};

	~OutputModuleTest() override
	{
		// Hide this test's commands from the next test: a zero actuator command is not inert
		_actuator_motors_pub.unadvertise();
		_actuator_servos_pub.unadvertise();
		_actuator_armed_pub.unadvertise();
	}

	void Run() override
	{
		was_scheduled = true;

		if (stall_ms > 0) {
			px4_usleep(stall_ms * 1000);
			stall_ms = 0;
		}

		if (mixing_output_to_run) {
			mixing_output_to_run->update();
		}
	}

	void stalledOutputs(const uint16_t failsafe_values[MAX_ACTUATORS], unsigned num_outputs_) override
	{
		for (unsigned i = 0; i < num_outputs_; ++i) {
			outputs[i] = failsafe_values[i];
		}

		++num_stalled_outputs;
	}

	bool updateOutputs(float outputs_[MAX_ACTUATORS], unsigned num_outputs_, unsigned num_control_groups_updated) override
	{
		memcpy(outputs, outputs_, sizeof(outputs));
		num_outputs = num_outputs_;
		++num_updates;
		return true;
	}

	void mixerChanged() override
	{
		mixer_changed = true;
	}

	void configureFunctions(const std::array<int32_t, MAX_NUM_OUTPUTS> &functions)
	{
		for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
			char buffer[17];

			snprintf(buffer, sizeof(buffer), "%s_FUNC%u", PARAM_PREFIX, i + 1);
			param_set(param_find(buffer), &functions[i]);
		}

		updateParams();
	}

	void sendMotors(const std::array<float, actuator_motors_s::NUM_CONTROLS> &motors, uint16_t reversible = 0)
	{
		actuator_motors_s actuator_motors{};
		actuator_motors.timestamp = hrt_absolute_time();
		actuator_motors.reversible_flags = reversible;

		for (unsigned i = 0; i < motors.size(); ++i) {
			actuator_motors.control[i] = motors[i];
		}

		_actuator_motors_pub.publish(actuator_motors);
	}

	void sendServos(const std::array<float, actuator_servos_s::NUM_CONTROLS> &servos)
	{
		actuator_servos_s actuator_servos{};
		actuator_servos.timestamp = hrt_absolute_time();

		for (unsigned i = 0; i < servos.size(); ++i) {
			actuator_servos.control[i] = servos[i];
		}

		_actuator_servos_pub.publish(actuator_servos);
	}

	void sendActuatorMotorTest(int function, float value, bool release_control)
	{
		actuator_test_s actuator_test{};
		actuator_test.timestamp = hrt_absolute_time();
		actuator_test.function = function;
		actuator_test.value = value;
		actuator_test.action = release_control ? actuator_test_s::ACTION_RELEASE_CONTROL : actuator_test_s::ACTION_DO_CONTROL;
		actuator_test.timeout_ms = 0;
		_actuator_test_pub.publish(actuator_test);
	}

	void sendActuatorArmed(bool armed, bool termination = false, bool kill = false, bool prearm = false)
	{
		actuator_armed_s actuator_armed{};
		actuator_armed.timestamp = hrt_absolute_time();
		actuator_armed.armed = armed;
		actuator_armed.termination = termination;
		actuator_armed.kill = kill;
		actuator_armed.prearmed = prearm;
		_actuator_armed_pub.publish(actuator_armed);
	}

	void reset()
	{
		memset(outputs, 0, sizeof(outputs));
		num_outputs = 0;
		num_updates = 0;
		mixer_changed = false;
	}

	float outputs[MAX_ACTUATORS] {};
	int num_outputs{0};
	int num_updates{0};
	bool was_scheduled{false};
	bool mixer_changed{false};
	volatile int stall_ms{0}; ///< block the next Run() for this long
	volatile int num_stalled_outputs{0};
	MixingOutput *mixing_output_to_run{nullptr}; ///< if set, updated from Run() like in an output driver

private:
	uORB::Publication<actuator_test_s> _actuator_test_pub{ORB_ID(actuator_test)};
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<actuator_servos_s> _actuator_servos_pub{ORB_ID(actuator_servos)};
	uORB::Publication<actuator_armed_s> _actuator_armed_pub{ORB_ID(actuator_armed)};
};

TEST_F(MixerModuleTest, basic)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllCenterValues(CENTER_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	EXPECT_EQ(test_module.num_updates, 0);

	// all functions disabled: expect to get one single update to process disabling the output signal
	mixing_output.update();
	mixing_output.updateSubscriptions(false);
	mixing_output.update();
	EXPECT_EQ(test_module.num_updates, 1);
	mixing_output.update();
	mixing_output.updateSubscriptions(false);
	mixing_output.update();
	EXPECT_EQ(test_module.num_updates, 1);
	test_module.reset();

	// configure motor, ensure all still disarmed
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	mixing_output.updateSubscriptions(false);
	EXPECT_TRUE(test_module.mixer_changed);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// send motors -> still disarmed
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.configureFunctions({
		0,
		(int)OutputFunction::Motor3,
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Motor5});

	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();


	// actuator test
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor5, 1.f, false);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// stop
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor5, 0.f, true);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

TEST_F(MixerModuleTest, arming)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({
		0,
		(int)OutputFunction::Motor3,
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Motor5,
		(int)OutputFunction::Servo3});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllCenterValues(CENTER_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);

	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(false);

	// ensure all disarmed
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// arming
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(true);

	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.1f + MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.5f + MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// update motors
	test_module.sendMotors({0.9f, 1.f, 0.24f, 0.2f, 0.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.24f + MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.9f + MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// failsafe
	test_module.sendActuatorArmed(true, true);
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], FAILSAFE_VALUE);
	}

	test_module.reset();

	// restore
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i >= 1 && i <= 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// manual lockdown
	test_module.sendActuatorArmed(true, false, true);
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// restore
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i >= 1 && i <= 3) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// set motor 5 reversible: expect output to be in center when commanding to 0
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f}, 1u << 4);
	mixing_output.update();
	EXPECT_EQ(mixing_output.reversibleOutputs(), 1u << 3);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.5f + MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// disarm
	test_module.sendActuatorArmed(false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f}, 1u << 4);
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

TEST_F(MixerModuleTest, prearm)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Servo1});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);

	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendServos({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(false, false, false, true);

	// ensure all disarmed, except the servo
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

/** Keeps the work queue thread alive between tests, it exits with its last work item */
class WorkQueueKeeper : public px4::WorkItem
{
public:
	WorkQueueKeeper() : px4::WorkItem("wq_keeper", px4::wq_configurations::hp_default) {}
	void Run() override {}
};

static void startWorkQueues()
{
	// The gtest harness starts no platform threads, the delayed schedule needs the hrt worker and the work queues.
	static bool started = false;

	if (!started) {
		hrt_init();
		hrt_work_queue_init();
		ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
		started = true;
	}

	const hrt_abstime wq_wait_start = hrt_absolute_time();

	while (px4::WorkQueueFindOrCreate(px4::wq_configurations::hp_default) == nullptr) {
		ASSERT_LT(hrt_elapsed_time(&wq_wait_start), 10_s) << "work queue manager did not start";
		px4_usleep(100_ms);
	}

	static WorkQueueKeeper *keeper = new WorkQueueKeeper();
	ASSERT_NE(keeper, nullptr);
}

TEST_F(MixerModuleTest, terminationWithoutMotorUpdates)
{
	// If the controllers stop (e.g. no gyro data), actuator_motors is not published anymore and the callback never
	// comes. The backup schedule must still apply termination, instead of holding the last motor command.
	startWorkQueues();

	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Auto, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);

	test_module.sendMotors({1.f});
	test_module.sendActuatorArmed(true);
	test_module.mixing_output_to_run = &mixing_output;
	mixing_output.updateSubscriptions(false);

	px4_usleep(300000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);

	// no motor updates from here on: the last command is held while there is no termination
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);

	test_module.sendActuatorArmed(true, true);
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], FAILSAFE_VALUE);

	mixing_output.unregister();
	test_module.ScheduleClear();
	px4_usleep(100000);
	test_module.mixing_output_to_run = nullptr;
}

TEST_F(MixerModuleTest, stalledOutputThread)
{
	startWorkQueues();

	const float timeout = 0.3f;
	param_set(param_find("OUT_STALL_T"), &timeout);

	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Auto, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	mixing_output.enableStallGuard();

	test_module.sendMotors({1.f});
	test_module.sendActuatorArmed(true);
	test_module.mixing_output_to_run = &mixing_output;
	mixing_output.updateSubscriptions(false);

	// no motor updates, but the thread runs: not a stall
	px4_usleep(600000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);
	EXPECT_EQ(test_module.num_stalled_outputs, 0);

	// short stall: the output is held
	test_module.stall_ms = 150;
	px4_usleep(400000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);
	EXPECT_EQ(test_module.num_stalled_outputs, 0);

	// longer than the timeout: failsafe during the stall, control resumes after it
	test_module.stall_ms = 700;
	px4_usleep(600000);
	EXPECT_EQ(test_module.outputs[0], FAILSAFE_VALUE);
	EXPECT_GT(test_module.num_stalled_outputs, 0);
	px4_usleep(400000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);

	// much longer: stays at failsafe even if the thread recovers...
	test_module.stall_ms = 1700;
	px4_usleep(2200000);
	EXPECT_EQ(test_module.outputs[0], FAILSAFE_VALUE);

	// ...until disarmed
	test_module.sendActuatorArmed(false);
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);
	test_module.sendActuatorArmed(true);
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);

	// a stall while disarmed is harmless
	test_module.sendActuatorArmed(false);
	px4_usleep(200000);
	test_module.num_stalled_outputs = 0;
	test_module.stall_ms = 600;
	px4_usleep(800000);
	EXPECT_EQ(test_module.num_stalled_outputs, 0);

	// but not during an actuator test
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor1, 1.f, false);
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], MAX_VALUE);
	test_module.stall_ms = 600;
	px4_usleep(500000);
	EXPECT_EQ(test_module.outputs[0], FAILSAFE_VALUE);
	px4_usleep(300000);
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor1, 0.f, true);
	px4_usleep(200000);
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);

	mixing_output.unregister();
	test_module.ScheduleClear();
	px4_usleep(100000);
	test_module.mixing_output_to_run = nullptr;
}

TEST(OutputStallGuardTest, timing)
{
	OutputStallGuard guard;
	guard.setTimeout(500000);
	hrt_abstime now = 1000000;
	const hrt_abstime dt = OutputStallGuard::TICK_INTERVAL;
	guard.tick(now);
	guard.feed(true);

	auto run = [&](hrt_abstime duration, bool feed) {
		bool active = false;

		for (hrt_abstime t = 0; t < duration; t += dt) {
			now += dt;

			if (feed) { guard.feed(true); }

			active = guard.tick(now);
		}

		return active;
	};

	EXPECT_FALSE(run(10000000, true));
	EXPECT_FALSE(run(490000, false));
	EXPECT_TRUE(run(40000, false));
	EXPECT_FALSE(guard.feed(true)); // recovered in time
	EXPECT_FALSE(guard.tick(now += dt));
	EXPECT_EQ(guard.triggerCount(), 1u);

	// whole CPU stopped for 3 s, then the periodic timer catches up with a burst: not a stall of the output thread
	now += 3000000;

	for (int i = 0; i < 300; ++i) {
		EXPECT_FALSE(guard.tick(now += 2));
	}

	guard.feed(true);
	EXPECT_FALSE(guard.tick(now += dt));

	// latched after the timeout + 1 s, released by disarming
	EXPECT_TRUE(run(1600000, false));
	EXPECT_TRUE(guard.feed(true));
	EXPECT_FALSE(guard.feed(false));
	EXPECT_FALSE(guard.feed(true));

	// disabled
	guard.setTimeout(0);
	EXPECT_FALSE(run(5000000, false));

	// too short for the 50 ms backup schedule: limited
	guard.setTimeout(20000);
	guard.feed(true);
	EXPECT_FALSE(run(100000, false));
	EXPECT_TRUE(run(100000, false));
}

class TestMixingOutput : public MixingOutput
{
public:
	TestMixingOutput(const char *param_prefix, uint8_t max_num_outputs, OutputModuleInterface &interface,
			 SchedulingPolicy scheduling_policy,
			 bool support_esc_calibration, bool ramp_up = true)
		: MixingOutput(param_prefix, max_num_outputs, interface, scheduling_policy, support_esc_calibration, ramp_up)
	{};
	float output_limit_calc_single(int i, float value) const { return MixingOutput::output_limit_calc_single(i, value); }
};

TEST_F(MixerModuleTest, OutputLimitCalcSingle)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	TestMixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};

	mixing_output.setAllMinValues(MIN_VALUE); // default range [1000,2000]
	mixing_output.setAllMaxValues(MAX_VALUE);
	mixing_output.setAllCenterValues(CENTER_VALUE); // Set center to middle value
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 1000); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 1250);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 1500);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 1750);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 1000); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 1000); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.0005), 1500.25f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.0005))), 1500); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.0015), 1500.75f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.0015))), 1501); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.002), 1501); // Exact value

	mixing_output.setAllMinValues(0); // lower range [0,20]
	mixing_output.setAllMaxValues(20);
	mixing_output.setAllCenterValues(10); // Set center to middle value
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 0); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 5);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 10);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 15);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 0); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 0); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.025), 10.25f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.025))), 10); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.075), 10.75f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.075))), 11); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.1), 11); // Exact value

	mixing_output.setAllMinValues(20); // inverted range [20,0]
	mixing_output.setAllMaxValues(0);
	mixing_output.setAllCenterValues(10); // Set center to middle value
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 20); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 15);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 10);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 5);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 20); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 20); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.025), 9.75f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.025))), 10); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.075), 9.25f);
	EXPECT_EQ(static_cast<uint16_t>(lroundf(mixing_output.output_limit_calc_single(0, 0.075))), 9); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.1), 9); // Exact value
}
