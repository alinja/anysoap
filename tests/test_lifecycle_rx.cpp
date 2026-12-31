#include <cstdint>
#include <stdexcept>
#include <vector>

#include <SoapySDR/Constants.h>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

const size_t kBlock = 4096;
const double kTone = 0.05;
const double kAmp = 10000.0;

}

TEST(Lifecycle_Rx_Constructor,
	"RxThread::RxThread block size validation",
	"a zero block size is rejected with std::invalid_argument and a positive block size is accepted")
{
	set_context("RxThread(0) -> expect std::invalid_argument");
	CHECK_THROWS_AS(anysoap::RxThread(0), std::invalid_argument);

	set_context("RxThread(1) is accepted");
	CHECK_NO_THROW(anysoap::RxThread(1));
}

TEST(Lifecycle_Rx_StartNullArguments,
	"RxThread::start argument validation",
	"a null callback or a null Soapy is rejected with std::invalid_argument before anything is "
	"started, and the thread is still usable afterwards")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	set_context("start(&sdr, nullptr) -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.start(&sdr, nullptr), std::invalid_argument);

	set_context("start(nullptr, &callback) -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.start(nullptr, &probe), std::invalid_argument);

	set_context("valid start after the rejected ones -> streams normally");
	rx.start(&sdr, &probe);
	CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();
}

TEST(Lifecycle_Rx_StartWithoutSetup,
	"RxThread::start -> Soapy::start_rx when there is no usable stream",
	"starting without setup_rx(), or on a closed device, throws std::runtime_error, leaves the "
	"thread stopped, and start() works once a stream is set up")
{
	FakeSdrState& fake = fake_state();

	set_context("device open, setup_rx() never called -> start() throws");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		CHECK_THROWS_AS(rx.start(&sdr, &probe), std::runtime_error);
		CHECK(!rx.running());
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		CHECK(!sdr.is_rx_active());

		set_context("after setup_rx(), start() streams");
		sdr.setup_rx();
		rx.start(&sdr, &probe);
		CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
		rx.stop();
	}

	set_context("stream set up, then device closed with close() -> start() throws");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		sdr.close();
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		CHECK_THROWS_AS(rx.start(&sdr, &probe), std::runtime_error);
		CHECK(!rx.running());
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		rx.stop();
	}
}

TEST(Lifecycle_Rx_StartActivateFails,
	"RxThread::start -> Soapy::start_rx when the device refuses to activate the stream",
	"a failing activateStream() makes start() throw std::runtime_error and leaves the thread "
	"stopped; once the device recovers a new start() streams")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.fail_activate_rx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	set_context("activateStream() fails -> start() throws");
	CHECK_THROWS_AS(rx.start(&sdr, &probe), std::runtime_error);
	CHECK(!rx.running());
	CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
	CHECK(!sdr.is_rx_active());
	CHECK_EQ(fake.rx_activations.load(), 0);
	rx.stop();

	set_context("device recovers -> start() again streams");
	fake.fail_activate_rx = false;
	probe.begin_run();
	rx.start(&sdr, &probe);
	CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();
	CHECK_EQ(fake.rx_activations.load(), 1);
	CHECK_EQ(fake.rx_deactivations.load(), 1);
}

TEST(Lifecycle_Rx_CloseDeviceWhileRunning,
	"Soapy::close while RxThread is streaming (wrong teardown order)",
	"closing the device under a running RX thread must not crash: the worker notices the closed "
	"stream and ends, callbacks stop, and a later stop() still joins")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	set_context("close() while the RX thread is streaming");
	sdr.close();

	settle(std::chrono::milliseconds(100));
	const size_t after_close = probe.callbacks();
	settle();
	CHECK_EQ(probe.callbacks(), after_close); // the stream is gone, nothing more is delivered
	CHECK(fake.rx_closed.load());
	CHECK(!rx.running());
	CHECK(!rx.last_error().empty());

	set_context("stop() after the device was closed");
	rx.stop();
	CHECK(!rx.last_error().empty());
}

TEST(Lifecycle_Rx_Restart,
	"RxThread::start after stop",
	"an RxThread can be started again after stop(): each of 3 runs delivers data, no callback "
	"arrives after a stop(), and the device sees matching activations and deactivations")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	for(int run = 1; run <= 3; run++) {
		set_context(cat("run ", run, " of 3: start, stream, stop"));
		probe.begin_run();
		rx.start(&sdr, &probe);
		REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
		rx.stop();

		const size_t after_stop = probe.callbacks();
		settle(std::chrono::milliseconds(30));
		CHECK_EQ(probe.callbacks(), after_stop);
		CHECK(!sdr.is_rx_active());
	}

	set_context("device activity after 3 runs");
	CHECK_EQ(fake.rx_activations.load(), 3);
	CHECK_EQ(fake.rx_deactivations.load(), 3);
}

TEST(Lifecycle_Rx_RestartConfiguration,
	"RxThread::start after stop, and clear_decimation() releasing configured DSP stages",
	"configuration set before a restart takes effect and survives stop(); clear_decimation() "
	"clears it so the next run is unshifted")
{
	const size_t kCapture = 4096;
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	enum class Action { Configure, Keep, Clear };
	struct Run { const char* what; Action action; double shift; double expected; };
	const Run runs[] = {
		{"shift +0.1 configured", Action::Configure, +0.10, kTone + 0.10},
		{"no configuration after stop() -> shift persists", Action::Keep, 0.0, kTone + 0.10},
		{"after clear_decimation() -> unshifted", Action::Clear, 0.0, kTone},
		{"shift -0.1 configured", Action::Configure, -0.10, kTone - 0.10},
	};

	for(const Run& r : runs) {
		set_context(cat(r.what, " -> expect tone at ", r.expected));
		if(r.action == Action::Configure) {
			rx.set_frequency_shift(r.shift);
		} else if(r.action == Action::Clear) {
			rx.clear_decimation();
		}
		probe.begin_run(kCapture);
		rx.start(&sdr, &probe);
		REQUIRE(probe.wait_for_samples(kCapture, kTimeout));
		rx.stop();

		const std::vector<int16_t> head = probe.head();
		REQUIRE_EQ(head.size(), kCapture * 2);
		CHECK_NEAR(estimate_freq(head.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}
}

TEST(Lifecycle_Rx_DoubleStart,
	"RxThread::start twice",
	"starting an already-started RxThread throws std::runtime_error; the stream keeps running "
	"and a single stop() cleans up")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	set_context("second start() while already running -> expect std::runtime_error");
	CHECK_THROWS_AS(rx.start(&sdr, &probe), std::runtime_error);

	set_context("stream is unaffected by the rejected start()");
	probe.begin_run();
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	rx.stop();
}

TEST(Lifecycle_Rx_DoubleStop,
	"RxThread::stop idempotent",
	"stop() may be called without a prior start(), or called twice, without throwing or crashing")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	set_context("stop() before any start()");
	rx.stop(); // never started, must not throw or crash

	set_context("stop() twice in a row");
	rx.stop(); // must not throw or crash

	set_context("normal start+stop, then stop() again");
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();
	CHECK(!sdr.is_rx_active());
	rx.stop(); // second stop after a completed one: must not throw or double-join
}

TEST(Lifecycle_Rx_RestartWithoutReconfigure,
	"RxThread::start again without reconfiguring stages",
	"a configured decimation survives stop() and still applies on the next start(); after "
	"clear_decimation() the next start() streams passthrough")
{
	const size_t kCapture = 4096;
	const double tone = 0.01;
	reset_fake_with_rx_tone(tone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.set_decimation(16, anysoap::UsableOBw::OutNyq85);

	struct Run { const char* what; bool clear; double expected; };
	const Run runs[] = {
		{"first run with decimation by 16 configured", false, wrap_freq(tone * 16.0)},
		{"restart without reconfiguring -> still decimated by 16", false, wrap_freq(tone * 16.0)},
		{"after clear_decimation() -> passthrough", true, tone},
	};

	for(const Run& r : runs) {
		set_context(cat(r.what, " -> expect tone at ", r.expected));
		if(r.clear) {
			rx.clear_decimation();
		}
		probe.begin_run(kCapture);
		rx.start(&sdr, &probe);
		REQUIRE(probe.wait_for_samples(kCapture, kTimeout));
		rx.stop();

		const std::vector<int16_t> head = probe.head();
		REQUIRE_EQ(head.size(), kCapture * 2);
		CHECK_NEAR(estimate_freq(head.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}
}

TEST(Lifecycle_Rx_CallbackMetadata,
	"RxThread -> RxCallbackIf flags/timeNs",
	"the RX callback receives the device flags and timestamp of the first input sample in the block")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	FakeSdrState& fake = fake_state();
	fake.rx_read_flags_out = SOAPY_SDR_HAS_TIME;
	fake.rx_read_timeNs_out = 123456789LL;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();

	CHECK_EQ(probe.last_flags(), SOAPY_SDR_HAS_TIME);
	CHECK_EQ(probe.last_time_ns(), 123456789LL);
}

TEST(Lifecycle_Rx_IntegerPolySetter,
	"RxThread::set_decimation_poly_i",
	"integer ratios 2..15 configure, 0 and 1 disable the integer stage, invalid values throw "
	"std::invalid_argument, and the thread still streams after accepted and rejected setups")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	set_context("negative integer ratio -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation_poly_i(-1), std::invalid_argument);
	set_context("integer ratio above 15 -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation_poly_i(16), std::invalid_argument);

	set_context("valid integer ratios 2..15 accepted, 0 and 1 disable");
	for(int ratio = 2; ratio <= 15; ++ratio) {
		CHECK_NO_THROW(rx.set_decimation_poly_i(ratio));
	}
	CHECK_NO_THROW(rx.set_decimation_poly_i(1));
	CHECK_NO_THROW(rx.set_decimation_poly_i(0));

	set_context("configure poly0, clear poly1 with 1, start/stream/stop");
	rx.set_decimation_poly(0x20000000); // ratio 2
	rx.set_decimation_poly_i(1);
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(200, kTimeout));
	rx.stop();
}

TEST(Lifecycle_Rx_IntegerPolyStageRestart,
	"RxThread start/stop with integer pre-stage configured directly and by set_decimation",
	"a pipe with halfband + integer poly1 + fractional poly0 keeps its decimation across stop() "
	"and clear_decimation() resets it; reconfiguring with an auto high-ratio setup streams again")
{
	const double tone = 0.001;
	const size_t kCapture = 4096;
	reset_fake_with_rx_tone(tone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.set_decimation_hb(2, anysoap::RxThread::UsableHbBw::InFsDiv16);
	rx.set_decimation_poly_i(5);
	rx.set_decimation_poly(0x20000000);

	struct Run {
		const char* what;
		bool configure;
		bool clear;
		double expected;
	};
	const Run runs[] = {
		{"run 1: halfband 2 + integer 5 + fractional 2 (total 20)", false, false, wrap_freq(tone * 20.0)},
		{"run 2: no reconfiguration after stop -> total 20 persists", false, false, wrap_freq(tone * 20.0)},
		{"run 3: set_decimation(300) configures halfband + integer + fractional stages", true, false, wrap_freq(tone * 300.0)},
		{"run 4: after stop, total 300 persists", false, false, wrap_freq(tone * 300.0)},
		{"run 5: after clear_decimation() -> passthrough", false, true, tone},
	};

	for(const Run& r : runs) {
		set_context(cat(r.what, " -> expect tone at ", r.expected));
		if(r.configure) {
			rx.set_decimation(300, anysoap::UsableOBw::OutNyq85);
		} else if(r.clear) {
			rx.clear_decimation();
		}
		probe.begin_run(kCapture);
		rx.start(&sdr, &probe);
		REQUIRE(probe.wait_for_samples(kCapture, kTimeout));
		rx.stop();

		const std::vector<int16_t> head = probe.head();
		REQUIRE_EQ(head.size(), kCapture * 2);
		CHECK_NEAR(estimate_freq(head.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}

	set_context("clear_decimation() can be called repeatedly on a fresh object");
	anysoap::RxThread fresh(kBlock);
	CHECK_NO_THROW(fresh.clear_decimation());
	CHECK_NO_THROW(fresh.clear_decimation());
}

TEST(Lifecycle_Rx_IntegerPolyTune,
	"RxThread::tune_decimation with the integer poly stage active",
	"tuning the fractional polyphase stage works while poly1 is configured and the stream remains "
	"usable; after clearing poly1, single-stage tuning works as before")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.set_decimation_poly(0x20000000); // ratio 2
	rx.set_decimation_poly_i(4);

	set_context("tune with poly1 active -> expect no throw");
	CHECK_NO_THROW(rx.tune_decimation(0x21000000));

	set_context("stream still usable after tune");
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(200, kTimeout));
	rx.stop();

	set_context("configure again, clear poly1, tune single stage");
	rx.set_decimation_poly(0x20000000);
	rx.set_decimation_poly_i(0);
	CHECK_NO_THROW(rx.tune_decimation(0x21000000));
}

TEST(Lifecycle_Rx_FailedAutoSetupPreservesConfiguration,
	"RxThread::set_decimation failure atomicity",
	"a rejected automatic reconfiguration leaves the previously configured halfband and polyphase "
	"stages untouched and the fractional stage tunable")
{
	const double tone = 0.001;
	const size_t kCapture = 4096;
	reset_fake_with_rx_tone(tone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	const uint32_t poly0_q28 = rx.set_decimation(20.0, anysoap::UsableOBw::OutNyq85);

	set_context("rejected set_decimation calls");
	CHECK_THROWS_AS(rx.set_decimation(0.5), std::invalid_argument);
	CHECK_THROWS_AS(rx.set_decimation(4.0, static_cast<anysoap::UsableOBw>(99),
		anysoap::OBwSpec::Pass02Attn65), std::invalid_argument);
	CHECK_THROWS_AS(rx.set_decimation(4.0, anysoap::UsableOBw::OutNyq85,
		static_cast<anysoap::OBwSpec>(99)), std::invalid_argument);

	set_context("previously configured fractional stage is still tunable");
	CHECK_NO_THROW(rx.tune_decimation(poly0_q28));

	set_context("previously configured decimation by 20 still applies");
	probe.begin_run(kCapture);
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kCapture, kTimeout));
	rx.stop();

	const std::vector<int16_t> head = probe.head();
	REQUIRE_EQ(head.size(), kCapture * 2);
	CHECK_NEAR(estimate_freq(head.data(), kCapture, kSkipTransient), wrap_freq(tone * 20.0), kFreqTol);
}

TEST(Lifecycle_Rx_FailedAutoSetupLeavesClearedState,
	"RxThread::set_decimation failure leaves no partial stage",
	"a rejected automatic setup on a cleared thread does not leave a polyphase stage behind, so "
	"tune_decimation still reports that no fractional stage is configured")
{
	anysoap::RxThread fresh(kBlock);

	set_context("rejected set_decimation on a fresh thread");
	CHECK_THROWS_AS(fresh.set_decimation(3601.0), std::invalid_argument);
	CHECK_THROWS_AS(fresh.tune_decimation(0x10000000), std::runtime_error);

	set_context("configure, clear, then reject another automatic setup");
	fresh.set_decimation(16.0);
	fresh.clear_decimation();
	CHECK_THROWS_AS(fresh.set_decimation(0.5), std::invalid_argument);
	CHECK_THROWS_AS(fresh.tune_decimation(0x10000000), std::runtime_error);
}

TEST(Lifecycle_Rx_HbSetterFailurePreservesChain,
	"RxThread::set_decimation_hb failure atomicity",
	"a rejected halfband setter leaves the existing halfband chain working rather than clearing it")
{
	const double tone = 0.01;
	const size_t kCapture = 4096;
	reset_fake_with_rx_tone(tone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.set_decimation_hb(2, anysoap::RxThread::UsableHbBw::InFsDiv16);

	set_context("rejected halfband configurations");
	CHECK_THROWS_AS(rx.set_decimation_hb(2, static_cast<anysoap::RxThread::UsableHbBw>(99)),
		std::invalid_argument);
	CHECK_THROWS_AS(rx.set_decimation_hb(3, anysoap::RxThread::UsableHbBw::InFsDiv16),
		std::invalid_argument);

	set_context("existing halfband-by-2 chain still applies");
	probe.begin_run(kCapture);
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kCapture, kTimeout));
	rx.stop();

	const std::vector<int16_t> head = probe.head();
	REQUIRE_EQ(head.size(), kCapture * 2);
	CHECK_NEAR(estimate_freq(head.data(), kCapture, kSkipTransient), wrap_freq(tone * 2.0), kFreqTol);
}
