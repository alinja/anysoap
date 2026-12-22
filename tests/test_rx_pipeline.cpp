#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <stdexcept>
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

TEST(Rx_IntegerPolyStage,
	"RxThread::set_decimation_poly_i -> PolyDecimator (integer ratio, 2 phases)",
	"an integer-only polyphase stage decimates by its integer ratio: output count follows "
	"floor(K/ratio), tone frequency moves by the ratio and amplitude stays near unity")
{
	const int ratios[] = {2, 3, 5, 7, 11, 15};
	const size_t n = 40960;
	const double f_out = 0.1;
	for(int ratio : ratios) {
		set_context(cat("integer poly phase ratio ", ratio, " -> expect output tone ", f_out));
		const std::vector<int16_t> input = tone_vector(n, f_out / ratio, 10000.0);
		RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) { rx.set_decimation_poly_i(ratio); });
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient * 4);
		CHECK_EQ(out_n, static_cast<size_t>(n / ratio));
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
		CHECK_NEAR(gain_of(out.data, 10000.0), 1.0, 0.05);
	}
}

TEST(Rx_IntegerPolyStageIndependence,
	"RxThread::set_decimation_poly and set_decimation_poly_i stage independence",
	"set_decimation_poly changes only the fractional stage, set_decimation_poly_i changes only the "
	"integer stage, and both stages compose in order for the total output rate")
{
	const size_t n = 40960;
	const double f_out = 0.1;

	struct Case {
		const char* what;
		std::function<void(anysoap::RxThread&)> configure;
		double total;
	};
	const Case cases[] = {
		{"poly0 2.5, then poly_i 4 -> total 10", [](anysoap::RxThread& rx) {
			rx.set_decimation_poly(0x28000000); // 2.5
			rx.set_decimation_poly_i(4);
		}, 10.0},
		{"after poly_i 4, reconfigure poly0 to 2 -> poly_i is still active, total 8", [](anysoap::RxThread& rx) {
			rx.set_decimation_poly(0x28000000);
			rx.set_decimation_poly_i(4);
			rx.set_decimation_poly(0x20000000); // 2.0
		}, 8.0},
		{"after poly0 2, clear poly_i -> only poly0 2 remains", [](anysoap::RxThread& rx) {
			rx.set_decimation_poly(0x20000000);
			rx.set_decimation_poly_i(4);
			rx.set_decimation_poly_i(0);
		}, 2.0},
	};
	for(const Case& c : cases) {
		set_context(cat(c.what, " -> expect tone ", f_out));
		const std::vector<int16_t> input = tone_vector(n, f_out / c.total, 10000.0);
		RxResult out = run_rx(input, kBlock, c.configure);
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient * 4);
		CHECK_NEAR(static_cast<double>(out_n), n / c.total, 2.0);
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
	}
}

TEST(Rx_DecimationHighRatios,
	"RxThread::set_decimation -> halfband chain + integer poly1 + fractional poly0",
	"ratios above the single-poly function limit use two polyphase stages: output count follows the "
	"requested total ratio, tone frequency moves by it, and set_decimation returns 0 for the split configuration")
{
	struct Case { double ratio; anysoap::UsableBw bw; const char* name; };
	const Case cases[] = {
		{150.0, anysoap::UsableBw::InFsDiv16, "DIV16"},
		{250.0, anysoap::UsableBw::InFsDiv64, "DIV64"},
		{1000.0, anysoap::UsableBw::InFsDiv16, "DIV16"},
		{1000.0, anysoap::UsableBw::InFsDiv64, "DIV64"},
	};
	const size_t n_out = 2048;
	for(const Case& c : cases) {
		for(double sign : {-1.0, 1.0}) {
			set_context(cat("decimate by ", c.ratio, " ", c.name, " tone ", sign * 0.1,
				" -> expect ~", n_out, " output samples"));
			const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * c.ratio));
			const double f_out = sign * 0.1;
			const std::vector<int16_t> input = tone_vector(n_in, f_out / c.ratio, 10000.0);
			uint32_t q28 = 1;
			RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) {
				q28 = rx.set_decimation(c.ratio, c.bw);
			});
			CHECK_EQ(q28, static_cast<uint32_t>(0));
			const size_t out_n = out.data.size() / 2;
			REQUIRE(out_n > kSkipTransient + 512);
			CHECK_NEAR(static_cast<double>(out_n), n_in / c.ratio, 8.0);
			CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
			CHECK_NEAR(gain_of(out.data, 10000.0), 1.0, 0.05);
		}
	}
}

TEST(Rx_DecimationSplitSelection,
	"RxThread::set_decimation integer/fractional split selection and boundaries",
	"residual ratios 15.1, 22.5, 62.5, 125 and 225 after halfband 16 are split into an integer "
	"poly1 and fractional poly0, tune_decimation is rejected while poly1 is active, the total "
	"output rate and frequency match, and residual 15 keeps the single-stage path tunable")
{
	const double residuals[] = {15.1, 22.5, 62.5, 125.0, 225.0};
	const size_t n_out = 256;
	for(double residual : residuals) {
		const double total = 16.0 * residual;
		anysoap::RxThread rx(kBlock);
		uint32_t q28 = rx.set_decimation(total, anysoap::UsableBw::InFsDiv64);
		set_context(cat("residual ", residual, " total ", total, " -> two-stage sentinel and rejected tune"));
		CHECK_EQ(q28, static_cast<uint32_t>(0));
		CHECK_THROWS_AS(rx.tune_decimation(0x20000000), std::runtime_error);

		set_context(cat("residual ", residual, " total ", total, " -> output rate and tone"));
		const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * total));
		const double f_out = 0.08;
		const std::vector<int16_t> input = tone_vector(n_in, f_out / total, 10000.0);
		RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& configure) {
			configure.set_decimation(total, anysoap::UsableBw::InFsDiv64);
		});
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient + n_out / 2);
		CHECK_NEAR(static_cast<double>(out_n), n_in / total, 16.0);
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
		CHECK_NEAR(gain_of(out.data, 10000.0), 1.0, 0.1);
	}

	set_context("residual 15.0 total 240 -> single stage, returns ratio and remains tunable");
	anysoap::RxThread rx(kBlock);
	const uint32_t q28 = rx.set_decimation(240.0, anysoap::UsableBw::InFsDiv64);
	CHECK(q28 != static_cast<uint32_t>(0));
	CHECK_NO_THROW(rx.tune_decimation(0x70000000));
}

TEST(Rx_DecimationBandwidthFallback,
	"RxThread::set_decimation halfband fallback for a bandwidth with fewer stages",
	"the legacy halfband selection may exceed the largest chain a bandwidth supports; the largest "
	"supported halfband chain is used and the residual ratio is factored into the polyphase stages")
{
	set_context("total 100 on the default DIV16 bandwidth: hb 8 x single-stage 12.5");
	{
		anysoap::RxThread rx(kBlock);
		const uint32_t q28 = rx.set_decimation(100.0);
		CHECK(q28 != static_cast<uint32_t>(0));
		CHECK_NO_THROW(rx.tune_decimation(0x70000000));
	}

	set_context("total 200 on DIV16: hb 8 x integer 15 x fractional 1.6667, output streams");
	{
		anysoap::RxThread rx(kBlock);
		const uint32_t q28 = rx.set_decimation(200.0, anysoap::UsableBw::InFsDiv16);
		CHECK_EQ(q28, static_cast<uint32_t>(0));
		CHECK_THROWS_AS(rx.tune_decimation(0x70000000), std::runtime_error);

		const size_t n_out = 256;
		const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * 200.0));
		const double f_out = 0.08;
		const std::vector<int16_t> input = tone_vector(n_in, f_out / 200.0, 10000.0);
		RxResult out = run_rx(input, kBlock, [](anysoap::RxThread& configure) {
			configure.set_decimation(200.0, anysoap::UsableBw::InFsDiv16);
		});
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient + n_out / 2);
		CHECK_NEAR(static_cast<double>(out_n), n_in / 200.0, 16.0);
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
	}

	set_context("total 1800 on DIV16 is the hb8 x 225 maximum; 1801 is rejected");
	{
		anysoap::RxThread rx(kBlock);
		CHECK_NO_THROW(rx.set_decimation(1800.0, anysoap::UsableBw::InFsDiv16));
		CHECK_THROWS_AS(rx.set_decimation(1801.0, anysoap::UsableBw::InFsDiv16), std::runtime_error);
	}
}

TEST(Rx_DecimationCapacity,
	"RxThread::set_decimation two-phase capacity and bandwidth fallback",
	"integer poly1 and fractional poly0 each stay <= 15, so the maximum residual is 225; "
	"the largest supported halfband chain depends on the bandwidth; ratios above that fail cleanly")
{
	anysoap::RxThread rx(kBlock);
	set_context("total 3600 on DIV64: hb 16 x integer 15 x fractional 15 is accepted");
	CHECK_NO_THROW(rx.set_decimation(3600.0, anysoap::UsableBw::InFsDiv64));
	set_context("total 3601 on DIV64 exceeds hb16 x 225");
	CHECK_THROWS_AS(rx.set_decimation(3601.0, anysoap::UsableBw::InFsDiv64), std::runtime_error);
	set_context("total 1000 on DIV8 exceeds hb4 x 225 = 900");
	CHECK_THROWS_AS(rx.set_decimation(1000.0, anysoap::UsableBw::InFsDiv8), std::runtime_error);
	set_context("total 450 on DIV4 is the maximum hb2 x 225");
	CHECK_NO_THROW(rx.set_decimation(450.0, anysoap::UsableBw::InFsDiv4));
	set_context("total 451 on DIV4 exceeds capacity");
	CHECK_THROWS_AS(rx.set_decimation(451.0, anysoap::UsableBw::InFsDiv4), std::runtime_error);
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
