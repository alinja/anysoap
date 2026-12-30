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
	"requested total ratio, tone frequency moves by it, and set_decimation returns the fractional "
	"polyphase ratio q28 for the split configuration")
{
	const double ratios[] = {250.0, 1000.0};
	const size_t n_out = 2048;
	for(double ratio : ratios) {
		for(double sign : {-1.0, 1.0}) {
			set_context(cat("decimate by ", ratio, " tone ", sign * 0.1,
				" -> expect ~", n_out, " output samples"));
			const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * ratio));
			const double f_out = sign * 0.1;
			const std::vector<int16_t> input = tone_vector(n_in, f_out / ratio, 10000.0);
			uint32_t q28 = 1;
			RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& rx) {
				q28 = rx.set_decimation(ratio);
			});
			CHECK(q28 != static_cast<uint32_t>(0));
			const size_t out_n = out.data.size() / 2;
			REQUIRE(out_n > kSkipTransient + 512);
			CHECK_NEAR(static_cast<double>(out_n), n_in / ratio, 8.0);
			CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
			CHECK_NEAR(gain_of(out.data, 10000.0), 1.0, 0.05);
		}
	}
}

TEST(Rx_DecimationSplitSelection,
	"RxThread::set_decimation integer/fractional split selection and boundaries",
	"residual ratios 15.1, 22.5, 62.5, 125 and 225 after halfband 16 are split into an integer "
	"poly1 and fractional poly0, set_decimation returns the fractional ratio and tune_decimation "
	"works while poly1 is active, the total output rate and frequency match, and residual 15 keeps "
	"the single-stage path tunable")
{
	const double residuals[] = {15.1, 22.5, 62.5, 125.0, 225.0};
	const size_t n_out = 256;
	for(double residual : residuals) {
		const double total = 16.0 * residual;
		anysoap::RxThread rx(kBlock);
		uint32_t q28 = rx.set_decimation(total, anysoap::UsableOBw::OutNyq85);
		set_context(cat("residual ", residual, " total ", total, " -> two-stage returned ratio and tune accepted"));
		CHECK(q28 != static_cast<uint32_t>(0));
		CHECK_NO_THROW(rx.tune_decimation(q28));

		set_context(cat("residual ", residual, " total ", total, " -> output rate and tone"));
		const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * total));
		const double f_out = 0.08;
		const std::vector<int16_t> input = tone_vector(n_in, f_out / total, 10000.0);
		RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& configure) {
			configure.set_decimation(total, anysoap::UsableOBw::OutNyq85);
		});
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient + n_out / 2);
		CHECK_NEAR(static_cast<double>(out_n), n_in / total, 16.0);
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
		CHECK_NEAR(gain_of(out.data, 10000.0), 1.0, 0.1);
	}

	set_context("residual 15.0 total 240 -> single stage, returns ratio and remains tunable");
	anysoap::RxThread rx(kBlock);
	const uint32_t q28 = rx.set_decimation(240.0, anysoap::UsableOBw::OutNyq85);
	CHECK(q28 != static_cast<uint32_t>(0));
	CHECK_NO_THROW(rx.tune_decimation(0x70000000));
}

TEST(Rx_DecimationHalfbandChain,
	"RxThread::set_decimation halfband chain uses up to 16 stages from the output bandwidth",
	"ratios between 8 and 120 use the 16x halfband chain when available and leave a residual up to "
	"15 in the single fractional polyphase stage, so they return a tunable ratio and stream")
{
	const double ratios[] = {100.0, 150.0, 200.0};
	const size_t n_out = 256;
	for(double ratio : ratios) {
		set_context(cat("total ", ratio, " -> hb 16 x single-stage ", ratio / 16.0));
		anysoap::RxThread rx(kBlock);
		const uint32_t q28 = rx.set_decimation(ratio);
		CHECK(q28 != static_cast<uint32_t>(0));
		CHECK_NO_THROW(rx.tune_decimation(0x70000000));

		const size_t n_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 32) * ratio));
		const double f_out = 0.08;
		const std::vector<int16_t> input = tone_vector(n_in, f_out / ratio, 10000.0);
		RxResult out = run_rx(input, kBlock, [&](anysoap::RxThread& configure) {
			configure.set_decimation(ratio);
		});
		const size_t out_n = out.data.size() / 2;
		REQUIRE(out_n > kSkipTransient + n_out / 2);
		CHECK_NEAR(static_cast<double>(out_n), n_in / ratio, 16.0);
		CHECK_NEAR(estimate_freq(out.data.data(), out_n, kSkipTransient), f_out, kFreqTol);
	}
}

TEST(Rx_DecimationCapacity,
	"RxThread::set_decimation two-phase capacity",
	"integer poly1 and fractional poly0 each stay <= 15 and the halfband chain is always capped at "
	"16, so the maximum total ratio is 3600 and ratios above that fail cleanly")
{
	anysoap::RxThread rx(kBlock);
	set_context("total 3600: hb 16 x integer 15 x fractional 15 is accepted");
	CHECK_NO_THROW(rx.set_decimation(3600.0));
	set_context("total 3601 exceeds hb16 x 225");
	CHECK_THROWS_AS(rx.set_decimation(3601.0), std::invalid_argument);
	set_context("total 2000 is accepted within the 3600 limit");
	CHECK_NO_THROW(rx.set_decimation(2000.0));
}

TEST(Rx_DecimationArguments,
	"RxThread::set_decimation / set_decimation_hb / tune_decimation argument validation",
	"invalid decimation ratios, unsupported output bandwidth enums and halfband bandwidths throw "
	"std::invalid_argument; tune_decimation validates its q28 value first and throws "
	"std::runtime_error when no fractional polyphase stage is configured")
{
	anysoap::RxThread rx(kBlock);

	set_context("ratio below 1 -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation(0.5), std::invalid_argument);

	set_context("unsupported output bandwidth enum -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation(4.0, static_cast<anysoap::UsableOBw>(99),
		anysoap::OBwSpec::Pass02Attn65), std::invalid_argument);

	set_context("unsupported bandwidth spec enum -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation(4.0, anysoap::UsableOBw::OutNyq85,
		static_cast<anysoap::OBwSpec>(99)), std::invalid_argument);

	set_context("set_decimation_hb non-power-of-two ratio -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation_hb(3, anysoap::RxThread::UsableHbBw::InFsDiv16),
		std::invalid_argument);

	set_context("set_decimation_hb unsupported bandwidth enum -> expect std::invalid_argument");
	CHECK_THROWS_AS(rx.set_decimation_hb(2, static_cast<anysoap::RxThread::UsableHbBw>(99)),
		std::invalid_argument);

	set_context("tune_decimation validates q28 before checking for a stage");
	CHECK_THROWS_AS(rx.tune_decimation(0x0fffffff), std::invalid_argument);
	CHECK_THROWS_AS(rx.tune_decimation(0xf0000001), std::invalid_argument);
	CHECK_THROWS_AS(rx.tune_decimation(0x70000000), std::runtime_error);
}

TEST(Rx_PolyphaseDisableValues,
	"RxThread::set_decimation_poly / set_decimation_poly_i disable handling",
	"0 and 1x disable the fractional polyphase stage, and 0 and 1 disable the integer pre-stage, "
	"after the stage was configured; set_decimation(1.0) keeps its 1x polyphase stage tunable")
{
	const size_t n = 4096;
	std::vector<int16_t> input(n * 2);
	fill_pattern(input.data(), n, 0);

	struct Case {
		const char* what;
		std::function<void(anysoap::RxThread&)> configure;
	};
	const Case cases[] = {
		{"poly 2x then set_decimation_poly(0) -> passthrough",
			[](anysoap::RxThread& rx) { rx.set_decimation_poly(0x20000000); rx.set_decimation_poly(0); }},
		{"poly 2x then set_decimation_poly(1x) -> passthrough",
			[](anysoap::RxThread& rx) { rx.set_decimation_poly(0x20000000); rx.set_decimation_poly(0x10000000); }},
		{"integer poly 4 then set_decimation_poly_i(0) -> passthrough",
			[](anysoap::RxThread& rx) { rx.set_decimation_poly_i(4); rx.set_decimation_poly_i(0); }},
		{"integer poly 4 then set_decimation_poly_i(1) -> passthrough",
			[](anysoap::RxThread& rx) { rx.set_decimation_poly_i(4); rx.set_decimation_poly_i(1); }},
	};
	for(const Case& c : cases) {
		set_context(c.what);
		RxResult out = run_rx(input, kBlock, c.configure);
		CHECK_EQ(out.data.size(), input.size());
		CHECK_EQ(first_mismatch(out.data, input), input.size());
	}

	set_context("set_decimation(1.0) keeps its 1x polyphase stage and returns a tunable q28");
	anysoap::RxThread unit(kBlock);
	const uint32_t q28 = unit.set_decimation(1.0);
	CHECK_EQ(q28, static_cast<uint32_t>(0x10000000));
	CHECK_NO_THROW(unit.tune_decimation(q28));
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
