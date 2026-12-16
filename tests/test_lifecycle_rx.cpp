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
	"starting without setup_rx(), or on a closed device, must not terminate the process: start() may "
	"throw (accepted), otherwise the worker ends without delivering data and stop() still joins")
{
	FakeSdrState& fake = fake_state();

	set_context("device open, setup_rx() never called");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		attempt("start without setup_rx", [&] { rx.start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		rx.stop();
	}

	set_context("stream set up, then device closed with close_all()");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		sdr.close_all();
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		attempt("start on a closed device", [&] { rx.start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		rx.stop();
	}
}

TEST(Lifecycle_Rx_StartActivateFails,
	"RxThread::start -> Soapy::start_rx when the device refuses to activate the stream",
	"a failing activateStream() must not terminate the process: start() may throw (accepted), "
	"otherwise no data arrives and stop() joins; once the device recovers a new start() streams")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.fail_activate_rx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	set_context("activateStream() fails");
	attempt("start with failing activateStream", [&] { rx.start(&sdr, &probe); });
	settle();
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
	"Soapy::close_all while RxThread is streaming (wrong teardown order)",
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

	set_context("close_all() while the RX thread is streaming");
	sdr.close_all();

	settle(std::chrono::milliseconds(100));
	const size_t after_close = probe.callbacks();
	settle();
	CHECK_EQ(probe.callbacks(), after_close); // the stream is gone, nothing more is delivered
	CHECK(fake.rx_closed.load());

	set_context("stop() after the device was closed");
	rx.stop();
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
	"RxThread::start after stop, and stop() releasing the configured DSP stages",
	"configuration set before a restart takes effect, and stop() clears the previous one: a shift "
	"configured for one run is gone in the next run unless it is configured again")
{
	const size_t kCapture = 4096;
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	struct Run { const char* what; bool configure; double shift; double expected; };
	const Run runs[] = {
		{"shift +0.1 configured", true, +0.10, kTone + 0.10},
		{"no configuration after stop() -> unshifted", false, 0.0, kTone},
		{"shift -0.1 configured", true, -0.10, kTone - 0.10},
	};

	for(const Run& r : runs) {
		set_context(cat(r.what, " -> expect tone at ", r.expected));
		if(r.configure) {
			rx.set_frequency_shift(r.shift);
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
	"after stop() releases the configured filters, a new start() still streams (passthrough) "
	"because stop() resets the stage counter")
{
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.set_decimation(16, anysoap::UsableBw::InFsDiv64);

	set_context("first run with decimation configured");
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();

	set_context("second run without reconfiguring: still streams (passthrough)");
	probe.begin_run();
	rx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	rx.stop();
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
