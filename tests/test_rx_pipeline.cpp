#include <algorithm>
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

// rms of the output tone relative to the input tone amplitude, after the filter transient
double gain_of(const std::vector<int16_t>& out, double in_amp)
{
	const size_t n = out.size() / 2;
	return rms(out.data() + kSkipTransient * 2, n - kSkipTransient) / in_amp;
}

}

TEST(Rx_PassThroughBitExact,
	"Soapy::read_rx_blocking -> RxThread (no DSP stages configured)",
	"samples from the device reach the user callback unchanged, including a short last read; "
	"no callback is longer than the block size")
{
	const size_t total = kBlock * 5 / 2; // 2.5 blocks, so the last device read is short
	set_context(cat("pattern of ", total, " samples in blocks of ", kBlock, " -> expect identical output"));
	std::vector<int16_t> input(total * 2);
	fill_pattern(input.data(), total, 0);

	RxResult out = run_rx(input, kBlock, nullptr);

	REQUIRE_EQ(out.data.size(), input.size());
	CHECK_EQ(first_mismatch(out.data, input), input.size()); // equals size when no mismatch
	size_t max_len = 0;
	for(size_t len : out.callback_lens) {
		max_len = std::max(max_len, len);
	}
	CHECK_EQ(max_len, kBlock);
}

TEST(Rx_FrequencyShift,
	"RxThread::set_frequency_shift -> IqModulator (direction and size of the shift)",
	"a tone moves by +shift, -shift and 0 (normalized to the sample rate); sample count and "
	"amplitude stay unchanged")
{
	const double f0 = 0.05;
	const double amp = 10000.0;
	const size_t n = kBlock * 4;
	const std::vector<int16_t> input = tone_vector(n, f0, amp);

	const double shifts[] = {+0.10, -0.10, 0.0};
	for(double shift : shifts) {
		set_context(cat("tone ", f0, ", shift ", shift, " -> expect tone at ", wrap_freq(f0 + shift)));
		RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) { rx.set_frequency_shift(shift); });

		REQUIRE_EQ(out.data.size(), input.size());
		CHECK_NEAR(estimate_freq(out.data.data(), n, kSkipTransient), wrap_freq(f0 + shift), kFreqTol);
		CHECK_NEAR(rms(out.data.data(), n) / amp, 1.0, 0.01);
	}
}

TEST(Rx_FrequencyShiftWraps,
	"IqModulator phase accumulator (wraparound at +-0.5)",
	"a shift that pushes the tone past +0.5 wraps around to the negative side of the spectrum")
{
	const double f0 = 0.4;
	const double shift = 0.2;
	set_context(cat("tone ", f0, ", shift +", shift, " = 0.6 -> expect wrap to -0.4"));
	const size_t n = kBlock * 4;
	const std::vector<int16_t> input = tone_vector(n, f0, 10000.0);

	RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) { rx.set_frequency_shift(shift); });

	REQUIRE_EQ(out.data.size(), input.size());
	CHECK_NEAR(estimate_freq(out.data.data(), n, kSkipTransient), -0.4, kFreqTol);
}

// The shift is chosen so that one block advances the oscillator by a fractional number of cycles
// (1000 * 0.1234 = 123.4); with a whole number of cycles per block a phase reset at the block start
// would go unnoticed.
TEST(Rx_ShiftPhaseContinuousAcrossBlocks,
	"IqModulator state carried between RxThread blocks",
	"the shift oscillator phase continues from block to block: no sample-to-sample phase step "
	"deviates from the expected one, including at block boundaries")
{
	const size_t block = 1000;
	const size_t n = block * 8;
	const double f_in = 0.02;
	const double shift = 0.1234;
	set_context(cat("blocks of ", block, ", tone ", f_in, " + shift ", shift, " -> expect every phase step ",
		f_in + shift));
	const std::vector<int16_t> input = tone_vector(n, f_in, 10000.0);

	RxResult out = run_rx(input, block, [&](anysoap::RxThread& rx) { rx.set_frequency_shift(shift); });

	REQUIRE_EQ(out.data.size(), input.size());
	CHECK_NEAR(max_phase_step_error(out.data.data(), n, f_in + shift, 0), 0.0, kPhaseStepTol);
}

TEST(Rx_DecimationCounts,
	"RxThread::set_decimation -> PolyDecimator (ratios up to 8), plus HalfbandDecimator stages above that",
	"output sample count follows the decimation ratio for several ratios and read block sizes: "
	"exactly floor(K*2^28/q) with the polyphase decimator alone, within 2 samples when halfband "
	"stages are in front; no callback is longer than ceil(block/ratio)+1")
{
	const double ratios[] = {2.0, 2.5, 4.0, 5.0, 7.3, 10.0, 20.0};
	const size_t blocks[] = {4096, 1000};
	const size_t n = 64000;
	const std::vector<int16_t> input = tone_vector(n, 0.01, 8000.0);

	for(size_t block : blocks) {
		for(double ratio : ratios) {
			set_context(cat("decimate by ", ratio, " (", ratio <= 8.0 ? "polyphase only" : "halfband + polyphase",
				"), blocks of ", block, " -> expect ~", n / ratio, " samples"));

			uint32_t q28 = 0;
			RxResult out = run_rx(input, block, [&](anysoap::RxThread& rx) { q28 = rx.set_decimation(ratio); });
			const size_t out_n = out.data.size() / 2;

			if(ratio <= 8.0) {
				// Polyphase decimator only: output count is exactly floor(K / ratio) at Q28 precision
				const size_t expected = static_cast<size_t>((static_cast<uint64_t>(n) << 28) / q28);
				CHECK_EQ(out_n, expected);
			} else {
				// Halfband stages in front: allow for the stage split rounding
				CHECK_NEAR(static_cast<double>(out_n), n / ratio, 2.0);
			}

			const size_t max_expected = static_cast<size_t>(std::ceil(block / ratio)) + 1;
			for(size_t len : out.callback_lens) {
				if(len > max_expected) {
					CHECK_EQ(len, max_expected); // reports the offending length
					break;
				}
			}
		}
	}
}

TEST(Rx_DecimationScalesToneFrequency,
	"PolyDecimator (ratio 2, 4, 5) and HalfbandDecimator + PolyDecimator (ratio 10)",
	"a tone at +-0.1 cycles/sample of the output rate comes out at +-0.1, i.e. the input tone "
	"moves by the decimation ratio; both signs, so swapped or conjugated I/Q in any stage fails; "
	"amplitude stays near unity (sanity check only, not a filter spec)")
{
	const double ratios[] = {2.0, 4.0, 5.0, 10.0};
	const double f_outs[] = {+0.1, -0.1};
	const double amp = 10000.0;
	const size_t n = 40960;

	for(double ratio : ratios) {
		for(double f_out : f_outs) {
			set_context(cat("decimate by ", ratio, ", input tone ", f_out / ratio, " -> expect output tone ", f_out));

			const std::vector<int16_t> input = tone_vector(n, f_out / ratio, amp);
			RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) { rx.set_decimation(ratio); });

			const size_t out_n = out.data.size() / 2;
			REQUIRE(out_n > kSkipTransient * 4);
			CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
			CHECK_NEAR(gain_of(out.data, amp), 1.0, kGainTol); // sanity only, not a filter spec
		}
	}
}

TEST(Rx_ShiftThenDecimate,
	"RxThread stage order: IqModulator -> PolyDecimator",
	"the shift is applied at the input rate, before decimation: output tone = (f_in + shift) * ratio")
{
	const double ratio = 4.0;
	const double f_in = 0.02;
	const double shift = 0.03;
	const double amp = 10000.0;
	const size_t n = 32768;
	set_context(cat("tone ", f_in, ", shift ", shift, " at input rate, decimate by ", ratio,
		" -> expect output tone ", (f_in + shift) * ratio));
	const std::vector<int16_t> input = tone_vector(n, f_in, amp);

	RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) {
		rx.set_frequency_shift(shift);
		rx.set_decimation(ratio);
	});

	const size_t out_n = out.data.size() / 2;
	REQUIRE(out_n > kSkipTransient * 4);
	CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), (f_in + shift) * ratio, kFreqTol);
	CHECK_NEAR(gain_of(out.data, amp), 1.0, kGainTol);
}
