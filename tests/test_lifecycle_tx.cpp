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

TEST(Lifecycle_Tx_Constructor,
	"TxThread::TxThread block size validation",
	"a zero block size is rejected with std::invalid_argument and a positive block size is accepted")
{
	set_context("TxThread(0) -> expect std::invalid_argument");
	CHECK_THROWS_AS(anysoap::TxThread(0), std::invalid_argument);

	set_context("TxThread(1) is accepted");
	CHECK_NO_THROW(anysoap::TxThread(1));
}

TEST(Lifecycle_Tx_StartNullArguments,
	"TxThread::start argument validation",
	"a null callback or a null Soapy is rejected with std::invalid_argument before anything is "
	"started, and the thread is still usable afterwards")
{
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	set_context("start(&sdr, nullptr) -> expect std::invalid_argument");
	CHECK_THROWS_AS(tx.start(&sdr, nullptr), std::invalid_argument);

	set_context("start(nullptr, &callback) -> expect std::invalid_argument");
	CHECK_THROWS_AS(tx.start(nullptr, &probe), std::invalid_argument);

	set_context("valid start after the rejected ones -> streams normally");
	tx.start(&sdr, &probe);
	CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
	tx.stop();
}

TEST(Lifecycle_Tx_StartWithoutSetup,
	"TxThread::start -> Soapy::start_tx when there is no usable stream",
	"starting without setup_tx(), or on a closed device, throws std::runtime_error, leaves the "
	"thread stopped, and start() works once a stream is set up")
{
	FakeSdrState& fake = fake_state();

	set_context("device open, setup_tx() never called -> start() throws");
	{
		reset_fake_for_free_tx();
		anysoap::Soapy sdr("driver=fake");
		TxProbe probe(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		CHECK_THROWS_AS(tx.start(&sdr, &probe), std::runtime_error);
		CHECK(!tx.running());
		CHECK_EQ(probe.calls(), static_cast<size_t>(0));
		CHECK_EQ(fake.tx_activations.load(), 0);
		CHECK(!sdr.is_tx_active());

		set_context("after setup_tx(), start() streams");
		sdr.setup_tx();
		tx.start(&sdr, &probe);
		CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
		tx.stop();
	}

	set_context("stream set up, then device closed with close() -> start() throws");
	{
		reset_fake_for_free_tx();
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		sdr.close();
		TxProbe probe(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		CHECK_THROWS_AS(tx.start(&sdr, &probe), std::runtime_error);
		CHECK(!tx.running());
		CHECK_EQ(probe.calls(), static_cast<size_t>(0));
		CHECK_EQ(fake.tx_activations.load(), 0);
		tx.stop();
	}
}

TEST(Lifecycle_Tx_StartActivateFails,
	"TxThread::start -> Soapy::start_tx when the device refuses to activate the stream",
	"a failing activateStream() makes start() throw std::runtime_error and leaves the thread "
	"stopped; once the device recovers a new start() streams")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	fake.fail_activate_tx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	set_context("activateStream() fails -> start() throws");
	CHECK_THROWS_AS(tx.start(&sdr, &probe), std::runtime_error);
	CHECK(!tx.running());
	CHECK_EQ(probe.calls(), static_cast<size_t>(0));
	CHECK(!sdr.is_tx_active());
	CHECK_EQ(fake.tx_activations.load(), 0);
	tx.stop();

	set_context("device recovers -> start() again streams");
	fake.fail_activate_tx = false;
	probe.begin_run();
	tx.start(&sdr, &probe);
	CHECK(probe.wait_for_samples(kBlock * 2, kTimeout));
	tx.stop();
	CHECK_EQ(fake.tx_activations.load(), 1);
	CHECK_EQ(fake.tx_deactivations.load(), 1);
}

TEST(Lifecycle_Tx_CloseDeviceWhileRunning,
	"Soapy::close while TxThread is streaming (wrong teardown order)",
	"closing the device under a running TX thread must not crash: the worker notices the closed "
	"stream and ends, the callback stops being called, and a later stop() still joins")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);
	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	set_context("close() while the TX thread is streaming");
	sdr.close();

	settle(std::chrono::milliseconds(100));
	const size_t after_close = probe.calls();
	settle();
	CHECK_EQ(probe.calls(), after_close); // the stream is gone, the worker has ended
	CHECK(fake.tx_closed.load());
	CHECK(!tx.running());
	CHECK(!tx.last_error().empty());

	set_context("stop() after the device was closed");
	tx.stop();
	CHECK(!tx.last_error().empty());
}

TEST(Lifecycle_Tx_Restart,
	"TxThread::start after stop",
	"a TxThread can be started again after stop(): each of 3 runs calls the callback and writes "
	"data, nothing is called after a stop(), and the device sees matching activations and deactivations")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	for(int run = 1; run <= 3; run++) {
		set_context(cat("run ", run, " of 3: start, stream, stop"));
		probe.begin_run();
		fake.clear_tx();
		tx.start(&sdr, &probe);
		REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
		REQUIRE(fake.wait_for_tx_samples(kBlock, kTimeout));
		tx.stop();

		const size_t after_stop = probe.calls();
		settle(std::chrono::milliseconds(30));
		CHECK_EQ(probe.calls(), after_stop);
		CHECK(!sdr.is_tx_active());
	}

	set_context("device activity after 3 runs");
	CHECK_EQ(fake.tx_activations.load(), 3);
	CHECK_EQ(fake.tx_deactivations.load(), 3);
}

TEST(Lifecycle_Tx_RestartConfiguration,
	"TxThread::start after stop, and stop() keeping the configured DSP stages",
	"configuration set before a restart takes effect, and stop() keeps the previous one: a shift "
	"configured for one run persists into the next run unless it is configured again")
{
	const size_t kCapture = 4096;
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx(kCapture);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	struct Run { const char* what; bool configure; double shift; double expected; };
	const Run runs[] = {
		{"shift +0.1 configured", true, +0.10, kTone + 0.10},
		{"no configuration after stop() -> shift retained", false, +0.10, kTone + 0.10},
		{"shift -0.1 reconfigured", true, -0.10, kTone - 0.10},
	};

	for(const Run& r : runs) {
		set_context(cat(r.what, " -> expect tone at ", r.expected));
		if(r.configure) {
			tx.set_frequency_shift(r.shift);
		}
		fake.clear_tx();
		tx.start(&sdr, &probe);
		REQUIRE(fake.wait_for_tx_samples(kCapture, kTimeout));
		tx.stop();

		std::vector<int16_t> capture;
		{
			std::lock_guard<std::mutex> lock(fake.mtx);
			capture = fake.tx_capture;
		}
		REQUIRE_EQ(capture.size(), kCapture * 2);
		CHECK_NEAR(estimate_freq(capture.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}
}

TEST(Lifecycle_Tx_DoubleStart,
	"TxThread::start twice",
	"starting an already-started TxThread throws std::runtime_error; the stream keeps running "
	"and a single stop() cleans up")
{
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	set_context("second start() while already running -> expect std::runtime_error");
	CHECK_THROWS_AS(tx.start(&sdr, &probe), std::runtime_error);

	set_context("stream is unaffected by the rejected start()");
	probe.begin_run();
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));

	tx.stop();
}

TEST(Lifecycle_Tx_DoubleStop,
	"TxThread::stop idempotent",
	"stop() may be called without a prior start(), or called twice, without throwing or crashing")
{
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	set_context("stop() before any start()");
	tx.stop(); // never started, must not throw or crash

	set_context("stop() twice in a row");
	tx.stop(); // must not throw or crash

	set_context("normal start+stop, then stop() again");
	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	tx.stop();
	CHECK(!sdr.is_tx_active());
	tx.stop(); // second stop after a completed one: must not throw or double-join
}

TEST(Lifecycle_Tx_RestartWithoutReconfigure,
	"TxThread::start again without reconfiguring stages",
	"stop() keeps the configured interpolation, so a new start() streams with the retained x2 "
	"interpolation: the callback is asked for block_size/2 samples per block, and the device "
	"receives about twice as many samples as the callback produced")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.set_interpolation(2.0);
	const size_t expected_request = (kBlock * 99 / 100) / 2;

	set_context("first run with interpolation configured");
	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	CHECK_EQ(probe.last_requested(), expected_request);
	tx.stop();

	set_context("second run without reconfiguring: retained x2 interpolation still active");
	probe.begin_run();
	fake.clear_tx();
	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	CHECK_EQ(probe.last_requested(), expected_request);
	REQUIRE(fake.wait_for_tx_samples(kBlock * 2, kTimeout));
	settle();
	// x2 interpolation: the device total is about twice the callback total (one buffer may be in flight)
	size_t tx_total = 0;
	{
		std::lock_guard<std::mutex> lock(fake.mtx);
		tx_total = fake.tx_total;
	}
	CHECK(tx_total * 2 >= probe.samples() * 3);
	tx.stop();
}

TEST(Lifecycle_Tx_ClearInterpolation,
	"TxThread::clear_interpolation",
	"clear_interpolation() on a never-configured thread is a no-op; after configuring interpolation "
	"it resets to passthrough: the callback is asked for block_size samples again and the device "
	"never receives more than the callback produced")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	set_context("clear_interpolation() on a never-configured thread");
	tx.clear_interpolation(); // must not throw or crash

	set_context("configure interpolation 2.0, then clear_interpolation()");
	tx.set_interpolation(2.0);
	tx.clear_interpolation();

	set_context("start after clear: passthrough, callback asked for block_size samples");
	fake.clear_tx();
	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock, kTimeout));
	CHECK_EQ(probe.last_requested(), kBlock);
	REQUIRE(fake.wait_for_tx_samples(kBlock, kTimeout));
	// passthrough: the device total never exceeds the callback total
	size_t tx_total = 0;
	{
		std::lock_guard<std::mutex> lock(fake.mtx);
		tx_total = fake.tx_total;
	}
	CHECK(tx_total <= probe.samples());
	tx.stop();
}

TEST(Lifecycle_Tx_CallbackMetadata,
	"TxCallbackIf -> TxThread -> writeStream flags/timeNs",
	"flags and timestamp set by the TX callback are passed to the device unchanged")
{
	reset_fake_for_free_tx();
	FakeSdrState& fake = fake_state();

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	probe.set_metadata(SOAPY_SDR_HAS_TIME, 555555LL);
	anysoap::TxThread tx(kBlock);

	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	tx.stop();

	CHECK_EQ(fake.tx_write_flags_in, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_in, 555555LL);
}

TEST(Lifecycle_Tx_PartialWrites,
	"TxThread -> Soapy::write_tx_blocking partial writes",
	"a device that accepts only part of each buffer does not stall the TX thread; the whole buffer "
	"is eventually written")
{
	reset_fake_for_free_tx();
	FakeSdrState& fake = fake_state();
	fake.tx_ret_override = 100; // device accepts at most 100 samples per writeStream call

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.start(&sdr, &probe);
	REQUIRE(probe.wait_for_samples(kBlock * 2, kTimeout));
	tx.stop();

	CHECK(fake.tx_total >= kBlock * 2);
	CHECK(fake.tx_write_calls > 2);
}
