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
	"RxThread::Start argument validation",
	"a null callback or a null Soapy is rejected with std::invalid_argument before anything is "
	"started, and the thread is still usable afterwards")
{
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	setContext("Start(&sdr, nullptr) -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.Start(&sdr, nullptr), std::invalid_argument);

	setContext("Start(nullptr, &callback) -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.Start(nullptr, &probe), std::invalid_argument);

	setContext("valid Start after the rejected ones -> streams normally");
	rx.Start(&sdr, &probe);
	CHECK(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();
}

TEST(Lifecycle_Rx_StartWithoutSetup,
	"RxThread::Start -> Soapy::StartRx when there is no usable stream",
	"starting without SetupRx(), or on a closed device, must not terminate the process: Start() may "
	"throw (accepted), otherwise the worker ends without delivering data and Stop() still joins")
{
	FakeSdrState& fake = fakeState();

	setContext("device open, SetupRx() never called");
	{
		resetFakeWithRxTone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		attempt("Start without SetupRx", [&] { rx.Start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		rx.Stop();
	}

	setContext("stream set up, then device closed with CloseAll()");
	{
		resetFakeWithRxTone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		sdr.SetupRx();
		sdr.CloseAll();
		RxProbe probe;
		anysoap::RxThread rx(kBlock);

		attempt("Start on a closed device", [&] { rx.Start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
		CHECK_EQ(fake.rx_activations.load(), 0);
		rx.Stop();
	}
}

TEST(Lifecycle_Rx_StartActivateFails,
	"RxThread::Start -> Soapy::StartRx when the device refuses to activate the stream",
	"a failing activateStream() must not terminate the process: Start() may throw (accepted), "
	"otherwise no data arrives and Stop() joins; once the device recovers a new Start() streams")
{
	FakeSdrState& fake = fakeState();
	resetFakeWithRxTone(kTone, kAmp);
	fake.fail_activate_rx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	setContext("activateStream() fails");
	attempt("Start with failing activateStream", [&] { rx.Start(&sdr, &probe); });
	settle();
	CHECK_EQ(probe.callbacks(), static_cast<size_t>(0));
	CHECK(!sdr.isRxActive());
	CHECK_EQ(fake.rx_activations.load(), 0);
	rx.Stop();

	setContext("device recovers -> Start() again streams");
	fake.fail_activate_rx = false;
	probe.beginRun();
	rx.Start(&sdr, &probe);
	CHECK(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();
	CHECK_EQ(fake.rx_activations.load(), 1);
	CHECK_EQ(fake.rx_deactivations.load(), 1);
}

TEST(Lifecycle_Rx_CloseDeviceWhileRunning,
	"Soapy::CloseAll while RxThread is streaming (wrong teardown order)",
	"closing the device under a running RX thread must not crash: the worker notices the closed "
	"stream and ends, callbacks stop, and a later Stop() still joins")
{
	FakeSdrState& fake = fakeState();
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);
	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	setContext("CloseAll() while the RX thread is streaming");
	sdr.CloseAll();

	settle(std::chrono::milliseconds(100));
	const size_t after_close = probe.callbacks();
	settle();
	CHECK_EQ(probe.callbacks(), after_close); // the stream is gone, nothing more is delivered
	CHECK(fake.rx_closed.load());

	setContext("Stop() after the device was closed");
	rx.Stop();
}

TEST(Lifecycle_Rx_Restart,
	"RxThread::Start after Stop",
	"an RxThread can be started again after Stop(): each of 3 runs delivers data, no callback "
	"arrives after a Stop(), and the device sees matching activations and deactivations")
{
	FakeSdrState& fake = fakeState();
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	for (int run = 1; run <= 3; run++) {
		setContext(cat("run ", run, " of 3: Start, stream, Stop"));
		probe.beginRun();
		rx.Start(&sdr, &probe);
		REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
		rx.Stop();

		const size_t after_stop = probe.callbacks();
		settle(std::chrono::milliseconds(30));
		CHECK_EQ(probe.callbacks(), after_stop);
		CHECK(!sdr.isRxActive());
	}

	setContext("device activity after 3 runs");
	CHECK_EQ(fake.rx_activations.load(), 3);
	CHECK_EQ(fake.rx_deactivations.load(), 3);
}

TEST(Lifecycle_Rx_RestartConfiguration,
	"RxThread::Start after Stop, and Stop() releasing the configured DSP stages",
	"configuration set before a restart takes effect, and Stop() clears the previous one: a shift "
	"configured for one run is gone in the next run unless it is configured again")
{
	const size_t kCapture = 4096;
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	struct Run { const char* what; bool configure; double shift; double expected; };
	const Run runs[] = {
		{"shift +0.1 configured", true, +0.10, kTone + 0.10},
		{"no configuration after Stop() -> unshifted", false, 0.0, kTone},
		{"shift -0.1 configured", true, -0.10, kTone - 0.10},
	};

	for (const Run& r : runs) {
		setContext(cat(r.what, " -> expect tone at ", r.expected));
		if (r.configure) {
			rx.SetFrequencyShift(r.shift);
		}
		probe.beginRun(kCapture);
		rx.Start(&sdr, &probe);
		REQUIRE(probe.waitForSamples(kCapture, kTimeout));
		rx.Stop();

		const std::vector<int16_t> head = probe.head();
		REQUIRE_EQ(head.size(), kCapture * 2);
		CHECK_NEAR(estimateFreq(head.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}
}

TEST(Lifecycle_Rx_DoubleStart,
	"RxThread::Start twice",
	"starting an already-started RxThread throws std::runtime_error; the stream keeps running "
	"and a single Stop() cleans up")
{
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	setContext("second Start() while already running -> expect std::runtime_error");
	CHECK_THROWS_AS(rx.Start(&sdr, &probe), std::runtime_error);

	setContext("stream is unaffected by the rejected Start()");
	probe.beginRun();
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	rx.Stop();
}

TEST(Lifecycle_Rx_DoubleStop,
	"RxThread::Stop idempotent",
	"Stop() may be called without a prior Start(), or called twice, without throwing or crashing")
{
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	setContext("Stop() before any Start()");
	rx.Stop(); // never started, must not throw or crash

	setContext("Stop() twice in a row");
	rx.Stop(); // must not throw or crash

	setContext("normal Start+Stop, then Stop() again");
	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();
	CHECK(!sdr.isRxActive());
	rx.Stop(); // second Stop after a completed one: must not throw or double-join
}

TEST(Lifecycle_Rx_RestartWithoutReconfigure,
	"RxThread::Start again without reconfiguring stages",
	"after Stop() releases the configured filters, a new Start() still streams (passthrough) "
	"because Stop() resets the stage counter")
{
	resetFakeWithRxTone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.SetDecimation(16, anysoap::UsableBw::InFsDiv64);

	setContext("first run with decimation configured");
	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();

	setContext("second run without reconfiguring: still streams (passthrough)");
	probe.beginRun();
	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();
}

TEST(Lifecycle_Rx_CallbackMetadata,
	"RxThread -> RxCallbackIf flags/timeNs",
	"the RX callback receives the device flags and timestamp of the first input sample in the block")
{
	resetFakeWithRxTone(kTone, kAmp);
	FakeSdrState& fake = fakeState();
	fake.rx_read_flags_out = SOAPY_SDR_HAS_TIME;
	fake.rx_read_timeNs_out = 123456789LL;

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	RxProbe probe;
	anysoap::RxThread rx(kBlock);

	rx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	rx.Stop();

	CHECK_EQ(probe.lastFlags(), SOAPY_SDR_HAS_TIME);
	CHECK_EQ(probe.lastTimeNs(), 123456789LL);
}
