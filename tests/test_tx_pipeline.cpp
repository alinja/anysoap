#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

const size_t kBlock = 4096;

// rms of the captured tone relative to the source tone amplitude, after the filter transient
double gain_of(const std::vector<int16_t>& capture, double amp)
{
	const size_t n = capture.size() / 2;
	return rms(capture.data() + kSkipTransient * 2, n - kSkipTransient) / amp;
}

}

TEST(Tx_PassThroughBitExact,
	"TxThread -> Soapy::write_tx_blocking (no DSP stages configured)",
	"what the user callback produces is what the device receives, unchanged, and the callback is "
	"asked for exactly one block per call")
{
	set_context(cat("pattern source, blocks of ", kBlock, " -> expect identical capture"));
	TxSource source = TxSource::pattern();
	TxResult out = run_tx(source, kBlock, nullptr, kBlock * 4);

	REQUIRE_EQ(out.capture.size(), source.data().size());
	CHECK_EQ(first_mismatch(out.capture, source.data()), source.data().size());

	size_t bad_requests = 0;
	for(size_t r : source.requests()) {
		if(r != kBlock) {
			bad_requests++;
		}
	}
	CHECK_EQ(bad_requests, static_cast<size_t>(0));
	CHECK(out.max_write <= kBlock);
}

TEST(Tx_InterpolationCounts,
	"TxThread::set_interpolation -> PolyInterpolator",
	"the callback is asked for block/ratio samples per call, and the device receives "
	"floor((K-1)*2^28/q) samples in total (the first input only primes the filter); no single "
	"write exceeds the block size")
{
	const double ratios[] = {1.5, 2.0, 2.5, 4.0, 6.94};

	for(double ratio : ratios) {
		set_context(cat("interpolate by ", ratio, ", blocks of ", kBlock, " -> expect ~", kBlock / ratio,
			" samples requested per call, ~", kBlock, " written"));

		uint32_t q28 = 0;
		TxSource source = TxSource::pattern();
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) { q28 = tx.set_interpolation(ratio); }, 40000);

		const size_t expected_request = static_cast<size_t>(
			static_cast<uint64_t>(kBlock) * (q28 >> 16) / 0x1000);
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		const size_t expected_out = static_cast<size_t>(((static_cast<uint64_t>(k) - 1) << 28) / q28);
		CHECK_EQ(out.capture.size() / 2, expected_out);

		CHECK(out.max_write <= kBlock); // device buffer is block sized
	}
}

TEST(Tx_InterpolationScalesToneFrequency,
	"PolyInterpolator (ratio 2, 2.5, 4)",
	"a user tone at +-0.2 cycles/sample of the input rate comes out at +-0.2/ratio; both signs, so "
	"swapped or conjugated I/Q in the interpolator fails; amplitude stays near unity (sanity check "
	"only, not a filter spec)")
{
	const double ratios[] = {2.0, 2.5, 4.0};
	const double f_us[] = {+0.2, -0.2};
	const double amp = 10000.0;

	for(double ratio : ratios) {
		for(double f_u : f_us) {
			set_context(cat("interpolate by ", ratio, ", user tone ", f_u, " -> expect output tone ", f_u / ratio));

			TxSource source = TxSource::tone(f_u, amp);
			TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) { tx.set_interpolation(ratio); }, 40000);

			const size_t n = out.capture.size() / 2;
			REQUIRE(n > kSkipTransient * 4);
			CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / ratio, kFreqTol);
			CHECK_NEAR(gain_of(out.capture, amp), 1.0, kGainTol); // sanity only, not a filter spec
		}
	}
}

TEST(Tx_FrequencyShift,
	"TxThread::set_frequency_shift -> IqModulator (direction and size of the shift)",
	"a tone moves by +shift and -shift (normalized to the sample rate), wrapping past +-0.5; "
	"sample count equals the callback total (no interpolation) and amplitude stays unchanged")
{
	struct Case { double f_u; double shift; double expected; };
	const Case cases[] = {
		{0.05, +0.10, 0.15},
		{0.05, -0.10, -0.05},
		{0.4, +0.2, -0.4}, // wraps around
	};
	const double amp = 10000.0;

	for(const Case& c : cases) {
		set_context(cat("tone ", c.f_u, ", shift ", c.shift, " -> expect tone at ", c.expected,
			c.f_u + c.shift > 0.5 ? " (wrapped)" : ""));

		TxSource source = TxSource::tone(c.f_u, amp);
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) { tx.set_frequency_shift(c.shift); }, kBlock * 4);

		const size_t n = out.capture.size() / 2;
		CHECK_EQ(n, source.total_returned()); // no interpolation: one output per input
		CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), c.expected, kFreqTol);
		CHECK_NEAR(rms(out.capture.data(), n) / amp, 1.0, 0.01);
	}
}

TEST(Tx_ShiftIsAtOutputRate,
	"TxThread stage order: PolyInterpolator -> IqModulator",
	"the shift is applied at the output rate, after interpolation: output tone = f_u/ratio + shift "
	"(shifting before interpolating would give (f_u+shift)/ratio)")
{
	const double ratio = 2.0;
	const double f_u = 0.2;
	const double shift = 0.15;
	set_context(cat("user tone ", f_u, ", interpolate by ", ratio, ", shift ", shift, " at output rate -> expect ",
		f_u / ratio + shift, " (not ", (f_u + shift) / ratio, ")"));

	TxSource source = TxSource::tone(f_u, 10000.0);
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		tx.set_interpolation(ratio);
		tx.set_frequency_shift(shift);
	}, 40000);

	const size_t n = out.capture.size() / 2;
	REQUIRE(n > kSkipTransient * 4);
	CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / ratio + shift, kFreqTol);
}

// The shift is chosen so that one block advances the oscillator by a fractional number of cycles
// (1000 * 0.1234 = 123.4); with a whole number of cycles per block a phase reset at the block start
// would go unnoticed.
TEST(Tx_ShiftPhaseContinuousAcrossBlocks,
	"IqModulator state carried between TxThread blocks",
	"the shift oscillator phase continues from block to block: no sample-to-sample phase step "
	"deviates from the expected one, including at block boundaries")
{
	const size_t block = 1000;
	const double f_u = 0.02;
	const double shift = 0.1234;
	set_context(cat("blocks of ", block, ", tone ", f_u, " + shift ", shift, " -> expect every phase step ",
		f_u + shift));

	TxSource source = TxSource::tone(f_u, 10000.0);
	TxResult out = run_tx(source, block, [&](anysoap::TxThread& tx) { tx.set_frequency_shift(shift); }, block * 20);

	const size_t n = out.capture.size() / 2;
	REQUIRE(n > block * 2);
	CHECK_NEAR(max_phase_step_error(out.capture.data(), n, f_u + shift, 0), 0.0, kPhaseStepTol);
}
