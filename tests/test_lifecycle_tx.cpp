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

TEST(Lifecycle_Tx_StartNullArguments,
	"TxThread::Start argument validation",
	"a null callback or a null Soapy is rejected with std::invalid_argument before anything is "
	"started, and the thread is still usable afterwards")
{
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	setContext("Start(&sdr, nullptr) -> expect std::invalid_argument");
	CHECK_THROWS_AS(tx.Start(&sdr, nullptr), std::invalid_argument);

	setContext("Start(nullptr, &callback) -> expect std::invalid_argument");
	CHECK_THROWS_AS(tx.Start(nullptr, &probe), std::invalid_argument);

	setContext("valid Start after the rejected ones -> streams normally");
	tx.Start(&sdr, &probe);
	CHECK(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();
}

TEST(Lifecycle_Tx_StartWithoutSetup,
	"TxThread::Start -> Soapy::StartTx when there is no usable stream",
	"starting without SetupTx(), or on a closed device, must not terminate the process: Start() may "
	"throw (accepted), otherwise the worker ends without calling the callback and Stop() still joins")
{
	FakeSdrState& fake = fakeState();

	setContext("device open, SetupTx() never called");
	{
		resetFakeForFreeTx();
		anysoap::Soapy sdr("driver=fake");
		TxProbe probe(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		attempt("Start without SetupTx", [&] { tx.Start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.calls(), static_cast<size_t>(0));
		CHECK_EQ(fake.tx_activations.load(), 0);
		tx.Stop();
	}

	setContext("stream set up, then device closed with CloseAll()");
	{
		resetFakeForFreeTx();
		anysoap::Soapy sdr("driver=fake");
		sdr.SetupTx();
		sdr.CloseAll();
		TxProbe probe(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		attempt("Start on a closed device", [&] { tx.Start(&sdr, &probe); });
		settle();
		CHECK_EQ(probe.calls(), static_cast<size_t>(0));
		CHECK_EQ(fake.tx_activations.load(), 0);
		tx.Stop();
	}
}

TEST(Lifecycle_Tx_StartActivateFails,
	"TxThread::Start -> Soapy::StartTx when the device refuses to activate the stream",
	"a failing activateStream() must not terminate the process: Start() may throw (accepted), "
	"otherwise the callback is never called and Stop() joins; once the device recovers a new Start() streams")
{
	FakeSdrState& fake = fakeState();
	resetFakeForFreeTx();
	fake.fail_activate_tx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	setContext("activateStream() fails");
	attempt("Start with failing activateStream", [&] { tx.Start(&sdr, &probe); });
	settle();
	CHECK_EQ(probe.calls(), static_cast<size_t>(0));
	CHECK(!sdr.isTxActive());
	CHECK_EQ(fake.tx_activations.load(), 0);
	tx.Stop();

	setContext("device recovers -> Start() again streams");
	fake.fail_activate_tx = false;
	probe.beginRun();
	tx.Start(&sdr, &probe);
	CHECK(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();
	CHECK_EQ(fake.tx_activations.load(), 1);
	CHECK_EQ(fake.tx_deactivations.load(), 1);
}

TEST(Lifecycle_Tx_CloseDeviceWhileRunning,
	"Soapy::CloseAll while TxThread is streaming (wrong teardown order)",
	"closing the device under a running TX thread must not crash: the worker notices the closed "
	"stream and ends, the callback stops being called, and a later Stop() still joins")
{
	FakeSdrState& fake = fakeState();
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);
	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	setContext("CloseAll() while the TX thread is streaming");
	sdr.CloseAll();

	settle(std::chrono::milliseconds(100));
	const size_t after_close = probe.calls();
	settle();
	CHECK_EQ(probe.calls(), after_close); // the stream is gone, the worker has ended
	CHECK(fake.tx_closed.load());

	setContext("Stop() after the device was closed");
	tx.Stop();
}

TEST(Lifecycle_Tx_Restart,
	"TxThread::Start after Stop",
	"a TxThread can be started again after Stop(): each of 3 runs calls the callback and writes "
	"data, nothing is called after a Stop(), and the device sees matching activations and deactivations")
{
	FakeSdrState& fake = fakeState();
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	for (int run = 1; run <= 3; run++) {
		setContext(cat("run ", run, " of 3: Start, stream, Stop"));
		probe.beginRun();
		fake.clearTx();
		tx.Start(&sdr, &probe);
		REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
		REQUIRE(fake.waitForTxSamples(kBlock, kTimeout));
		tx.Stop();

		const size_t after_stop = probe.calls();
		settle(std::chrono::milliseconds(30));
		CHECK_EQ(probe.calls(), after_stop);
		CHECK(!sdr.isTxActive());
	}

	setContext("device activity after 3 runs");
	CHECK_EQ(fake.tx_activations.load(), 3);
	CHECK_EQ(fake.tx_deactivations.load(), 3);
}

TEST(Lifecycle_Tx_RestartConfiguration,
	"TxThread::Start after Stop, and Stop() releasing the configured DSP stages",
	"configuration set before a restart takes effect, and Stop() clears the previous one: a shift "
	"configured for one run is gone in the next run unless it is configured again")
{
	const size_t kCapture = 4096;
	FakeSdrState& fake = fakeState();
	resetFakeForFreeTx(kCapture);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	struct Run { const char* what; bool configure; double shift; double expected; };
	const Run runs[] = {
		{"shift +0.1 configured", true, +0.10, kTone + 0.10},
		{"no configuration after Stop() -> unshifted", false, 0.0, kTone},
		{"shift -0.1 configured", true, -0.10, kTone - 0.10},
	};

	for (const Run& r : runs) {
		setContext(cat(r.what, " -> expect tone at ", r.expected));
		if (r.configure) {
			tx.SetFrequencyShift(r.shift);
		}
		fake.clearTx();
		tx.Start(&sdr, &probe);
		REQUIRE(fake.waitForTxSamples(kCapture, kTimeout));
		tx.Stop();

		std::vector<int16_t> capture;
		{
			std::lock_guard<std::mutex> lock(fake.mtx);
			capture = fake.tx_capture;
		}
		REQUIRE_EQ(capture.size(), kCapture * 2);
		CHECK_NEAR(estimateFreq(capture.data(), kCapture, kSkipTransient), r.expected, kFreqTol);
	}
}

TEST(Lifecycle_Tx_DoubleStart,
	"TxThread::Start twice",
	"starting an already-started TxThread throws std::runtime_error; the stream keeps running "
	"and a single Stop() cleans up")
{
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	setContext("second Start() while already running -> expect std::runtime_error");
	CHECK_THROWS_AS(tx.Start(&sdr, &probe), std::runtime_error);

	setContext("stream is unaffected by the rejected Start()");
	probe.beginRun();
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));

	tx.Stop();
}

TEST(Lifecycle_Tx_DoubleStop,
	"TxThread::Stop idempotent",
	"Stop() may be called without a prior Start(), or called twice, without throwing or crashing")
{
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	setContext("Stop() before any Start()");
	tx.Stop(); // never started, must not throw or crash

	setContext("Stop() twice in a row");
	tx.Stop(); // must not throw or crash

	setContext("normal Start+Stop, then Stop() again");
	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();
	CHECK(!sdr.isTxActive());
	tx.Stop(); // second Stop after a completed one: must not throw or double-join
}

TEST(Lifecycle_Tx_RestartWithoutReconfigure,
	"TxThread::Start again without reconfiguring stages",
	"after Stop() releases the configured interpolator, a new Start() still streams "
	"(passthrough) because Stop() resets the stage counter")
{
	resetFakeForFreeTx();
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.SetInterpolation(2.0);

	setContext("first run with interpolation configured");
	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();

	setContext("second run without reconfiguring: still streams (passthrough)");
	probe.beginRun();
	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();
}

TEST(Lifecycle_Tx_CallbackMetadata,
	"TxCallbackIf -> TxThread -> writeStream flags/timeNs",
	"flags and timestamp set by the TX callback are passed to the device unchanged")
{
	resetFakeForFreeTx();
	FakeSdrState& fake = fakeState();

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	probe.setMetadata(SOAPY_SDR_HAS_TIME, 555555LL);
	anysoap::TxThread tx(kBlock);

	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();

	CHECK_EQ(fake.tx_write_flags_in, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_in, 555555LL);
}

TEST(Lifecycle_Tx_PartialWrites,
	"TxThread -> Soapy::WriteTxBlocking partial writes",
	"a device that accepts only part of each buffer does not stall the TX thread; the whole buffer "
	"is eventually written")
{
	resetFakeForFreeTx();
	FakeSdrState& fake = fakeState();
	fake.tx_ret_override = 100; // device accepts at most 100 samples per writeStream call

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();
	TxProbe probe(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	tx.Start(&sdr, &probe);
	REQUIRE(probe.waitForSamples(kBlock * 2, kTimeout));
	tx.Stop();

	CHECK(fake.tx_total >= kBlock * 2);
	CHECK(fake.tx_write_calls > 2);
}
