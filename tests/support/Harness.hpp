#ifndef ANYSOAP_TEST_HARNESS_HPP
#define ANYSOAP_TEST_HARNESS_HPP

#include <chrono>
#include <functional>
#include <thread>
#include <vector>

#include <anysoap/Soapy.hpp>
#include <anysoap/RxThread.hpp>
#include <anysoap/TxThread.hpp>

#include "Check.hpp"
#include "FakeSdrDevice.hpp"
#include "Probes.hpp"
#include "RxCollector.hpp"
#include "TxSource.hpp"

//
// run_rx()/run_tx() run a complete pipeline thru the fake device and return what came out, so a data
// path test is just: build input, pick configuration, check output. Tests of setup/teardown
// behaviour should not use these, and drive Soapy/RxThread/TxThread by hand instead.
//
// Tolerances, with the worst error measured on the current implementation for reference.
// The processing is deterministic (no timing involved), so the margins only cover quantization:
//   kFreqTol       absolute error of a measured tone frequency, cycles/sample at the measured rate
//                  (measured: <= 2e-7)
//   kGainTol       relative error of tone amplitude, only a sanity check and not a filter spec
//                  (measured: <= 3e-4)
//   kPhaseStepTol  largest per-sample phase step error, cycles, for continuity checks; dominated
//                  by the 12-bit shift oscillator table (measured: 1.6e-4). A phase reset at a
//                  block boundary is orders of magnitude larger.
//

namespace anysoap_test {

constexpr double kFreqTol = 2e-5;
constexpr double kGainTol = 0.05;
constexpr double kPhaseStepTol = 1e-3;

constexpr size_t kSkipTransient = 64;

const std::chrono::milliseconds kTimeout(5000);

// Lets other threads run for a while, e.g. to see that a stopped stream stays quiet
inline void settle(std::chrono::milliseconds ms = std::chrono::milliseconds(50))
{
	std::this_thread::sleep_for(ms);
}

// Resets the fake device and makes RX an endless tone at f cycles/sample
inline void reset_fake_with_rx_tone(double f, double amp)
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.rx_tone_enabled = true;
	fake.rx_tone_f = f;
	fake.rx_tone_amp = amp;
}

// Resets the fake device for a free-running TX thread: writes are paced and nothing is stored,
// unless capture_limit asks for the first samples
inline void reset_fake_for_free_tx(size_t capture_limit = 0)
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.tx_pace_after = 0;
	fake.tx_capture_limit = capture_limit;
}

struct RxResult {
	std::vector<int16_t> data;
	std::vector<size_t> callback_lens;
};

// Feeds input (interleaved CS16) thru Soapy -> RxThread configured by configure -> callback.
// Returns once all input was consumed and delivered.
inline RxResult run_rx(const std::vector<int16_t>& input, size_t block,
	const std::function<void(anysoap::RxThread&)>& configure)
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.rx_samples = input;

	// Declaration order matters: rx is destroyed first, so it stops and joins while cb and sdr are alive
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();

	RxCollector cb;
	anysoap::RxThread rx(block);
	if(configure) {
		configure(rx);
	}
	rx.start(&sdr, &cb);

	const bool consumed = fake.wait_for_rx_consumed(kTimeout);
	rx.stop();
	sdr.close();
	REQUIRE(consumed);

	return RxResult{cb.data(), cb.callback_lens()};
}

struct TxResult {
	std::vector<int16_t> capture;
	size_t write_calls = 0;
	size_t max_write = 0;
};

// Runs TxThread configured by configure, with source as the user callback, until the fake device
// captured at least target_samples. Everything the source produced is accounted for in source.
inline TxResult run_tx(anysoap::TxCallbackIf& source, size_t block, const std::function<void(anysoap::TxThread&)>& configure,
	size_t target_samples)
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.tx_pace_after = target_samples;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();

	anysoap::TxThread tx(block);
	if(configure) {
		configure(tx);
	}
	tx.start(&sdr, &source);

	const bool reached = fake.wait_for_tx_samples(target_samples, kTimeout);
	tx.stop();
	sdr.close();
	REQUIRE(reached);

	TxResult r;
	std::lock_guard<std::mutex> lock(fake.mtx);
	r.capture = fake.tx_capture;
	r.write_calls = fake.tx_write_calls;
	r.max_write = fake.tx_max_write;
	return r;
}

}

#endif // ANYSOAP_TEST_HARNESS_HPP
