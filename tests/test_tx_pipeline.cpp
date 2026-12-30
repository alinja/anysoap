#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <anysoap/HalfbandInterpolator.hpp>

#include "support/Check.hpp"
#include "support/FilterSpecs.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

const size_t kBlock = 4096;
constexpr double kQ28Unit = 268435456.0;

constexpr int kHb3Divisor = 64;
// OutFsDiv64_Att70dB: passband edge +-Fs_out/(2*64), or +-1/64 cycles/input for 2x interpolation.
constexpr double kHb3OutRateEdge = 1.0 / (2.0 * kHb3Divisor);
constexpr double kHb3InRateEdge = 2.0 * kHb3OutRateEdge;
constexpr double kHb3Center = 16366.0 / 16384.0;
constexpr double kHb3Side = 8188.0 / 16384.0;

constexpr int kHb7Divisor = 16;
// OutFsDiv16_Att85dB: passband edge +-Fs_out/(2*16), or +-1/16 cycles/input for 2x interpolation.
constexpr double kHb7OutRateEdge = 1.0 / (2.0 * kHb7Divisor);
constexpr double kHb7InRateEdge = 2.0 * kHb7OutRateEdge;
constexpr double kHb7Center = 16375.0 / 16384.0;
constexpr double kHb7Inner = 9240.0 / 16384.0;
constexpr double kHb7Outer = -1053.0 / 16384.0;

// Callback size for a configuration with a polyphase stage: 1% of the block is headroom for
// tuning the polyphase ratio.
size_t expected_callback_size(size_t block, uint32_t total_q28)
{
	const size_t budget = block * 99 / 100;
	return static_cast<size_t>(static_cast<uint64_t>(budget) * (total_q28 >> 16) / 0x1000);
}

// rms of the captured tone relative to the source tone amplitude, after the filter transient
double gain_of(const std::vector<int16_t>& capture, double amp)
{
	const size_t n = capture.size() / 2;
	return rms(capture.data() + kSkipTransient * 2, n - kSkipTransient) / amp;
}

// Independent reference for the 3-tap halfband interpolator in OutFsDiv64_Att70dB:
// zero-stuff by 2, then pass through the causal symmetric filter [side, center, side].
std::vector<int16_t> hb3_reference_model(const std::vector<int16_t>& in)
{
	const size_t n = in.size() / 2;
	std::vector<int16_t> out(n * 4, 0);
	int16_t prev_i = 0;
	int16_t prev_q = 0;
	for(size_t k = 0; k < n; ++k) {
		int16_t sample_i = in[k * 2];
		int16_t sample_q = in[k * 2 + 1];
		out[k * 4 + 0] = static_cast<int16_t>(std::floor(kHb3Side * (sample_i + prev_i) + 0.5));
		out[k * 4 + 1] = static_cast<int16_t>(std::floor(kHb3Side * (sample_q + prev_q) + 0.5));
		out[k * 4 + 2] = static_cast<int16_t>(std::floor(kHb3Center * sample_i + 0.5));
		out[k * 4 + 3] = static_cast<int16_t>(std::floor(kHb3Center * sample_q + 0.5));
		prev_i = sample_i;
		prev_q = sample_q;
	}
	return out;
}

// Independent reference for the 7-tap halfband interpolator in OutFsDiv16_Att85dB:
// zero-stuff by 2, then pass through the causal symmetric filter
// [outer, 0, inner, center, inner, 0, outer].
std::vector<int16_t> hb7_reference_model(const std::vector<int16_t>& in)
{
	const size_t n = in.size() / 2;
	std::vector<int16_t> out(n * 4, 0);
	int16_t prev_i1 = 0, prev_i2 = 0, prev_i3 = 0;
	int16_t prev_q1 = 0, prev_q2 = 0, prev_q3 = 0;
	for(size_t k = 0; k < n; ++k) {
		int16_t sample_i = in[k * 2];
		int16_t sample_q = in[k * 2 + 1];
		out[k * 4 + 0] = static_cast<int16_t>(std::floor(
			kHb7Outer * (sample_i + prev_i3) + kHb7Inner * (prev_i1 + prev_i2) + 0.5));
		out[k * 4 + 1] = static_cast<int16_t>(std::floor(
			kHb7Outer * (sample_q + prev_q3) + kHb7Inner * (prev_q1 + prev_q2) + 0.5));
		out[k * 4 + 2] = static_cast<int16_t>(std::floor(kHb7Center * prev_i1 + 0.5));
		out[k * 4 + 3] = static_cast<int16_t>(std::floor(kHb7Center * prev_q1 + 0.5));
		prev_i3 = prev_i2;
		prev_i2 = prev_i1;
		prev_i1 = sample_i;
		prev_q3 = prev_q2;
		prev_q2 = prev_q1;
		prev_q1 = sample_q;
	}
	return out;
}

size_t model_mismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b)
{
	size_t worst = 0;
	const size_t n = std::min(a.size(), b.size());
	for(size_t i = 0; i < n; ++i) {
		int d = static_cast<int>(a[i]) - static_cast<int>(b[i]);
		if(d < 0) {
			d = -d;
		}
		if(static_cast<size_t>(d) > worst) {
			worst = static_cast<size_t>(d);
		}
	}
	return worst;
}

// TX source that can call tune_interpolation() from the callback thread after a few blocks.
class TuningTxSource : public anysoap::TxCallbackIf {
public:
	TuningTxSource(double f, double amp) : m_f(f), m_amp(amp) {}

	void tune_after(anysoap::TxThread* tx, size_t callback_index, uint32_t poly_q28)
	{
		m_tx = tx;
		m_tune_after_callback = callback_index;
		m_tuned_q28 = poly_q28;
	}

	size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) override
	{
		(void)flags;
		(void)timeNs;
		make_tone(iq, n, m_f, m_amp, m_phase);
		m_requests.push_back(n);
		m_total += n;
		const size_t call_index = m_calls++;
		if(m_tx && call_index == m_tune_after_callback) {
			m_tx->tune_interpolation(m_tuned_q28);
			m_tuned = true;
		}
		return n;
	}

	const std::vector<size_t>& requests() const { return m_requests; }
	size_t total_returned() const { return m_total; }
	bool tuned() const { return m_tuned; }

private:
	double m_f;
	double m_amp;
	double m_phase = 0.0;
	anysoap::TxThread* m_tx = nullptr;
	size_t m_tune_after_callback = 0;
	uint32_t m_tuned_q28 = 0;
	size_t m_calls = 0;
	bool m_tuned = false;
	std::vector<size_t> m_requests;
	size_t m_total = 0;
};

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

TEST(Tx_InterpolationBandwidthSpecEnums,
	"TxThread::set_interpolation input bandwidth and spec enums",
	"explicit UsableIBw::InNyq85 and IBwSpec::Pass02Attn65 select the same halfband chain and "
	"polyphase ratio as the defaults, and unsupported enum values are rejected")
{
	const double ratio = 111.7;
	anysoap::TxThread default_tx(kBlock);
	anysoap::TxThread explicit_tx(kBlock);
	const uint32_t default_poly = default_tx.set_interpolation(ratio);
	const uint32_t explicit_poly = explicit_tx.set_interpolation(
		ratio, anysoap::UsableIBw::InNyq85, anysoap::IBwSpec::Pass02Attn65);
	CHECK_EQ(explicit_poly, default_poly);

	CHECK_THROWS_AS(default_tx.set_interpolation(
		ratio, static_cast<anysoap::UsableIBw>(99), anysoap::IBwSpec::Pass02Attn65),
		std::invalid_argument);
	CHECK_THROWS_AS(default_tx.set_interpolation(
		ratio, anysoap::UsableIBw::InNyq85, static_cast<anysoap::IBwSpec>(99)),
		std::invalid_argument);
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

		const size_t expected_request = expected_callback_size(kBlock, q28);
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

TEST(Tx_HalfbandInterpolationCounts,
	"TxThread::set_interpolation -> PolyInterpolator + halfband interpolation chain",
	"for ratios where the halfband chain is active, the returned q28 describes the polyphase stage "
	"only: the total ratio is polyphase / halfband factor, the callback request size follows the "
	"total ratio with tuning headroom, the output count follows the total ratio rounded down to "
	"whole halfband stage multiples, and no write exceeds the block size")
{
	struct Case { double ratio; uint64_t hb; };
	const Case cases[] = {{111.7, 4}, {381.7, 8}, {1781.7, 64}};

	for(const Case& c : cases) {
		set_context(cat("interpolate by ", c.ratio, " (halfband chain active), blocks of ", kBlock,
			" -> expect total ratio and block-bounded writes"));

		uint32_t poly_q28 = 0;
		TxSource source = TxSource::pattern();
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) { poly_q28 = tx.set_interpolation(c.ratio); }, 20000);

		const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / c.ratio);
		CHECK_EQ(poly_q28, total_q28 * static_cast<uint32_t>(c.hb));

		const size_t expected_request = expected_callback_size(kBlock, total_q28);
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		const uint64_t total = ((static_cast<uint64_t>(k) - 1) << 28) / total_q28;
		const size_t expected_out = static_cast<size_t>((total / c.hb) * c.hb);
		CHECK_EQ(out.capture.size() / 2, expected_out);
		CHECK(out.max_write <= kBlock);
	}
}

TEST(Tx_HalfbandInterpolationFunctional,
	"TxThread::set_interpolation -> halfband interpolation chain (frequency, gain, block continuity)",
	"a tone in the usable band keeps its amplitude and maps to f_in/total_ratio; the phase is "
	"continuous across block boundaries with both polyphase and halfband state carried between blocks")
{
	struct Case { double ratio; uint32_t hb; };
	const Case cases[] = {{111.7, 4}, {381.7, 8}};
	const double f_us[] = {+0.2, -0.2};
	const double amp = 10000.0;

	for(const Case& c : cases) {
		for(double f_u : f_us) {
			set_context(cat("interpolate by ", c.ratio, ", tone ", f_u,
				" -> expect output tone ", f_u / c.ratio, " and near-unity gain"));

			uint32_t poly_q28 = 0;
			TxSource source = TxSource::tone(f_u, amp);
			const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / c.ratio);
			const double actual_ratio = kQ28Unit / total_q28;
			const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * actual_ratio));
			const size_t n_out = 4096;
			TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) { poly_q28 = tx.set_interpolation(c.ratio); },
				skip + n_out + 64);

			const size_t n = out.capture.size() / 2;
			REQUIRE(n >= skip + n_out);
			const int16_t* iq = out.capture.data() + skip * 2;
			const size_t m = n - skip;

			const double measured_f = estimate_freq(iq, m, 0);
			const double gain = rms(iq, m) / amp;
			const double step_err = max_phase_step_error(iq, m, f_u / actual_ratio, 0);
			note(cat("Interp ", c.ratio, " tone ", f_u, ": gain ", gain, ", measured freq ", measured_f,
				", max phase step error ", step_err));

			CHECK_NEAR(measured_f, f_u / actual_ratio, kFreqTol);
			CHECK_NEAR(gain, 1.0, kGainTol);
			CHECK_NEAR(step_err, 0.0, kPhaseStepTol);
			CHECK_EQ(poly_q28, total_q28 * c.hb);
		}
	}
}

TEST(Tx_HalfbandInterpolationReconfigureClearsStages,
	"TxThread::set_interpolation reconfiguration after a halfband-enabled configuration",
	"reconfiguring to a ratio without halfband stages clears the old chain: output count, tone "
	"frequency and gain match the new ratio (the old stages would multiply the ratio again)")
{
	const double f_u = 0.2;
	const double amp = 10000.0;
	const double ratio = 2.0;
	set_context(cat("configure 111.7 then ", ratio, " -> expect output tone ", f_u / ratio,
		" and ratio-", ratio, " sample count"));

	uint32_t q28 = 0;
	TxSource source = TxSource::tone(f_u, amp);
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		tx.set_interpolation(111.7);
		q28 = tx.set_interpolation(ratio);
	}, 20000);

	const size_t k = source.total_returned();
	REQUIRE(k >= 1);
	const size_t expected_out = static_cast<size_t>(((static_cast<uint64_t>(k) - 1) << 28) / q28);
	CHECK_EQ(out.capture.size() / 2, expected_out);

	const size_t n = out.capture.size() / 2;
	REQUIRE(n > kSkipTransient * 4);
	CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / ratio, kFreqTol);
	CHECK_NEAR(gain_of(out.capture, amp), 1.0, kGainTol);
}

TEST(Tx_HalfbandInterpolationFullScale,
	"TxThread::set_interpolation -> halfband interpolation chain (full-scale linearity sanity)",
	"a full-scale tone through an active halfband chain stays linear relative to a scaled low-level "
	"run and keeps continuous phase: no wrap or saturation at the extra stages")
{
	const double ratio = 111.7;
	const double f_u = 0.2;
	const double ref_amp = 16383.0;
	const double full_amp = 32767.0;
	const double actual_ratio = kQ28Unit / static_cast<uint32_t>(kQ28Unit / ratio);
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * actual_ratio));
	const size_t n_out = 2048;
	const size_t target = skip + n_out + 64;
	set_context(cat("interpolate by ", ratio, ", full-scale tone ", f_u,
		" -> output matches scaled low-level reference, no clip/wrap"));

	TxSource source_ref = TxSource::tone(f_u, ref_amp);
	TxResult out_ref = run_tx(source_ref, kBlock, [&](anysoap::TxThread& tx) { tx.set_interpolation(ratio); }, target);
	TxSource source_full = TxSource::tone(f_u, full_amp);
	TxResult out_full = run_tx(source_full, kBlock, [&](anysoap::TxThread& tx) { tx.set_interpolation(ratio); }, target);

	REQUIRE(out_ref.capture.size() / 2 >= skip + n_out);
	REQUIRE(out_full.capture.size() / 2 >= skip + n_out);
	const int16_t* ref = out_ref.capture.data() + skip * 2;
	const int16_t* full = out_full.capture.data() + skip * 2;
	const double scale = full_amp / ref_amp;
	double max_diff = 0.0;
	for(size_t i = 0; i < n_out * 2; ++i) {
		const double diff = std::fabs(static_cast<double>(full[i]) - scale * static_cast<double>(ref[i]));
		if(diff > max_diff) {
			max_diff = diff;
		}
	}
	const double step_err = max_phase_step_error(full, n_out, f_u / actual_ratio, 0);
	note(cat("Interp ", ratio, " full-scale: max linearity diff ", max_diff, " LSB, max phase step error ", step_err));
	CHECK_LE(max_diff, 32.0);
	CHECK_NEAR(step_err, 0.0, kPhaseStepTol);
}

TEST(Tx_HalfbandOnlyInterpolation,
	"TxThread::set_interpolation_hb alone -> halfband interpolation chain",
	"without a polyphase stage the halfband chain alone sets the total ratio: the callback request "
	"follows the halfband factor, the output count is exactly factor * callback samples, the tone "
	"lands at f_in/factor and no write exceeds the block size")
{
	const double amp = 10000.0;
	const double f_u = 0.005; // inside the halfband passband (edge +-1/64 cycles/input)
	for(int hb_ratio : {2, 4}) {
		set_context(cat("set_interpolation_hb(", hb_ratio, ") only -> expect callback ", kBlock / hb_ratio,
			" samples, output ", hb_ratio, "x callback, tone ", f_u / hb_ratio));

		TxSource source = TxSource::tone(f_u, amp);
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
			tx.set_interpolation_hb(hb_ratio);
		}, 20000);

		const size_t expected_request = kBlock / hb_ratio;
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		CHECK_EQ(out.capture.size() / 2, k * static_cast<size_t>(hb_ratio));
		CHECK(out.max_write <= kBlock);

		const size_t n = out.capture.size() / 2;
		REQUIRE(n > kSkipTransient * 4);
		CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / hb_ratio, kFreqTol);
		CHECK_NEAR(gain_of(out.capture, amp), 1.0, kGainTol);
	}
}

TEST(Tx_IndependentPolyAndHalfband,
	"TxThread::set_interpolation_poly + set_interpolation_hb independently",
	"a 4x polyphase stage and a 2x halfband stage set in either order give a total 8x ratio: the "
	"callback request and output count follow the product and no write exceeds the block size "
	"(this configuration used to overflow the block-size buffer)")
{
	const uint32_t poly_q28 = 0x04000000; // 4x polyphase
	const int hb_ratio = 2;
	const double amp = 10000.0;
	const double f_u = 0.05; // 0.0125 cycles/sample after the polyphase stage, inside the HB passband

	for(int order = 0; order < 2; ++order) {
		set_context(order == 0 ? "poly 4x then hb 2x" : "hb 2x then poly 4x");

		TxSource source = TxSource::tone(f_u, amp);
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
			if(order == 0) {
				tx.set_interpolation_poly(poly_q28);
				tx.set_interpolation_hb(hb_ratio);
			} else {
				tx.set_interpolation_hb(hb_ratio);
				tx.set_interpolation_poly(poly_q28);
			}
		}, 20000);

		const size_t expected_request = (kBlock * 99 / 100) / (4 * hb_ratio);
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		const uint64_t poly_out = ((static_cast<uint64_t>(k) - 1) << 28) / poly_q28;
		CHECK_EQ(out.capture.size() / 2, static_cast<size_t>(poly_out * hb_ratio));
		CHECK(out.max_write <= kBlock);

		const size_t n = out.capture.size() / 2;
		REQUIRE(n > kSkipTransient * 4);
		CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / (4.0 * hb_ratio), kFreqTol);
		CHECK_NEAR(gain_of(out.capture, amp), 1.0, kGainTol);
	}
}

TEST(Tx_IndependentInterpolationInvalid,
	"TxThread::set_interpolation_hb / set_interpolation_poly invalid configurations",
	"non-power-of-two or out-of-range ratios throw std::invalid_argument, and a failed combination "
	"with the other stage leaves the previous configuration intact")
{
	set_context("bad arguments are rejected");
	anysoap::TxThread tx(kBlock);
	CHECK_THROWS_AS(tx.set_interpolation_hb(3), std::invalid_argument);
	CHECK_THROWS_AS(tx.set_interpolation_hb(0), std::invalid_argument);
	CHECK_NO_THROW(tx.set_interpolation_poly(0));
	CHECK_NO_THROW(tx.set_interpolation_poly(0x10000000));
	CHECK_THROWS_AS(tx.set_interpolation_poly(0x20000000), std::invalid_argument);

	set_context("poly 64x then set_interpolation_hb(128) -> throws, poly 64x still active");
	const uint32_t poly_q28 = 0x00400000; // 64x polyphase
	TxSource source = TxSource::pattern();
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		tx.set_interpolation_poly(poly_q28);
		CHECK_THROWS_AS(tx.set_interpolation_hb(128), std::invalid_argument);
	}, 20000);

	const size_t request = expected_callback_size(kBlock, poly_q28);
	size_t bad_requests = 0;
	for(size_t r : source.requests()) {
		if(r != request) {
			bad_requests++;
		}
	}
	CHECK_EQ(bad_requests, static_cast<size_t>(0));

	const size_t k = source.total_returned();
	REQUIRE(k >= 1);
	const uint64_t expected_out = ((static_cast<uint64_t>(k) - 1) << 28) / poly_q28;
	CHECK_EQ(out.capture.size() / 2, static_cast<size_t>(expected_out));
}

TEST(Tx_PolyphaseDisableValues,
	"TxThread::set_interpolation_poly disable handling",
	"0 and 1x disable the polyphase stage while keeping the halfband chain, so the callback and "
	"output follow the remaining halfband factor; set_interpolation(1.0) keeps no polyphase stage")
{
	const double f_u = 0.005; // inside the halfband input passband
	const double amp = 10000.0;
	const int hb_ratio = 2;
	for(uint32_t disable_q28 : {0u, 0x10000000u}) {
		set_context(cat("poly 4x, hb 2x, then set_interpolation_poly(", disable_q28, ") -> hb 2x only"));
		TxSource source = TxSource::tone(f_u, amp);
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
			tx.set_interpolation_poly(0x04000000); // 4x polyphase
			tx.set_interpolation_hb(hb_ratio);
			tx.set_interpolation_poly(disable_q28);
		}, 20000);

		const size_t expected_request = kBlock / hb_ratio;
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		CHECK_EQ(out.capture.size() / 2, k * static_cast<size_t>(hb_ratio));
		CHECK(out.max_write <= kBlock);

		const size_t n = out.capture.size() / 2;
		REQUIRE(n > kSkipTransient * 4);
		CHECK_NEAR(estimate_freq(out.capture.data(), n, kSkipTransient), f_u / hb_ratio, kFreqTol);
		CHECK_NEAR(gain_of(out.capture, amp), 1.0, kGainTol);
	}

	set_context("set_interpolation(1.0) keeps no polyphase stage; tune throws std::runtime_error");
	anysoap::TxThread unit(kBlock);
	CHECK_EQ(unit.set_interpolation(1.0), static_cast<uint32_t>(0x10000000));
	CHECK_THROWS_AS(unit.tune_interpolation(0x08000000), std::runtime_error);
}

TEST(Tx_TuneInterpolationPolyOnly,
	"TxThread::set_interpolation return value and tune_interpolation",
	"the return value is the polyphase stage q28, and tuning it within the 1% buffer margin changes "
	"the polyphase rate only: with halfband stages active the output frequency follows "
	"halfband_factor / tuned_poly_q28, the callback size stays fixed, and writes stay within the block")
{
	const double ratio = 111.7;
	const double f_u = 0.2;
	const double amp = 10000.0;
	const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / ratio);
	const uint32_t hb_ratio = 4;
	const uint32_t poly0 = total_q28 * hb_ratio;
	const int deltas_per_mille[] = {-10, 10};

	for(int delta : deltas_per_mille) {
		const uint32_t poly1 = static_cast<uint32_t>(
			static_cast<uint64_t>(poly0) * (1000 + delta) / 1000);
		const double actual_ratio = hb_ratio * kQ28Unit / poly1;
		set_context(cat("set_interpolation(", ratio, ") then tune poly to ",
			delta < 0 ? "higher" : "lower", " interpolation (~", actual_ratio, "x total)"));

		uint32_t returned = 0;
		TxSource source = TxSource::tone(f_u, amp);
		const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * actual_ratio));
		const size_t n_out = 2048;
		TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
			returned = tx.set_interpolation(ratio);
			tx.tune_interpolation(poly1);
		}, skip + n_out + 64);

		CHECK_EQ(returned, poly0);
		const size_t expected_request = expected_callback_size(kBlock, total_q28);
		size_t bad_requests = 0;
		for(size_t r : source.requests()) {
			if(r != expected_request) {
				bad_requests++;
			}
		}
		CHECK_EQ(bad_requests, static_cast<size_t>(0));

		const size_t k = source.total_returned();
		REQUIRE(k >= 1);
		const size_t expected_out = hb_ratio * static_cast<size_t>(
			((static_cast<uint64_t>(k) - 1) << 28) / poly1);
		CHECK_EQ(out.capture.size() / 2, expected_out);
		CHECK(out.max_write <= kBlock);

		const size_t n = out.capture.size() / 2;
		REQUIRE(n >= skip + 512);
		const int16_t* iq = out.capture.data() + skip * 2;
		const size_t m = n - skip;
		const double measured_f = estimate_freq(iq, m, 0);
		const double gain = rms(iq, m) / amp;
		note(cat("measured freq ", measured_f, " (expect ", f_u / actual_ratio, "), gain ", gain));
		CHECK_NEAR(measured_f, f_u / actual_ratio, kFreqTol);
		CHECK_NEAR(gain, 1.0, kGainTol);
	}
}

TEST(Tx_TuneInterpolationValidation,
	"TxThread::tune_interpolation invalid and unsafe tunes",
	"tuning without a polyphase stage throws, and invalid or buffer-overflowing ratios throw "
	"without changing the configured ratio: subsequent streaming still has the original callback "
	"size, output count, and block-bounded writes")
{
	set_context("no polyphase stage (passthrough and halfband-only) rejects tuning");
	anysoap::TxThread bare(kBlock);
	CHECK_THROWS_AS(bare.tune_interpolation(0), std::invalid_argument);
	CHECK_THROWS_AS(bare.tune_interpolation(0x10000001), std::invalid_argument);
	CHECK_THROWS_AS(bare.tune_interpolation(0x08000000), std::runtime_error);
	bare.set_interpolation_hb(2);
	CHECK_THROWS_AS(bare.tune_interpolation(0x08000000), std::runtime_error);

	const double ratio = 111.7;
	const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / ratio);
	const uint32_t hb_ratio = 4;
	const uint32_t poly0 = total_q28 * hb_ratio;

	set_context("zero, out-of-range, and overflowing tune are rejected; 111.7 stays active");
	uint32_t returned = 0;
	TxSource source = TxSource::pattern();
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		returned = tx.set_interpolation(ratio);
		CHECK_THROWS_AS(tx.tune_interpolation(0), std::invalid_argument);
		CHECK_THROWS_AS(tx.tune_interpolation(0x10000001), std::invalid_argument);
		CHECK_THROWS_AS(tx.tune_interpolation(poly0 / 2), std::invalid_argument);
	}, 20000);

	CHECK_EQ(returned, poly0);
	const size_t expected_request = expected_callback_size(kBlock, total_q28);
	size_t bad_requests = 0;
	for(size_t r : source.requests()) {
		if(r != expected_request) {
			bad_requests++;
		}
	}
	CHECK_EQ(bad_requests, static_cast<size_t>(0));

	const size_t k = source.total_returned();
	REQUIRE(k >= 1);
	const uint64_t total = ((static_cast<uint64_t>(k) - 1) << 28) / total_q28;
	const size_t expected_out = static_cast<size_t>((total / hb_ratio) * hb_ratio);
	CHECK_EQ(out.capture.size() / 2, expected_out);
	CHECK(out.max_write <= kBlock);
}

TEST(Tx_TuneInterpolationMidStream,
	"TxThread::tune_interpolation while streaming",
	"a tune issued from the callback thread changes the polyphase ratio without changing the "
	"callback size or overflowing the block buffers; after the tune the output tone follows the "
	"new polyphase ratio")
{
	const double ratio = 111.7;
	const double f_u = 0.2;
	const double amp = 10000.0;
	const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / ratio);
	const uint32_t hb_ratio = 4;
	const uint32_t poly0 = total_q28 * hb_ratio;
	const uint32_t poly1 = static_cast<uint32_t>(static_cast<uint64_t>(poly0) * 997 / 1000);
	const double actual_ratio = hb_ratio * kQ28Unit / poly1;

	TuningTxSource source(f_u, amp);
	uint32_t returned = 0;
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		returned = tx.set_interpolation(ratio);
		source.tune_after(&tx, 1, poly1);
	}, 30000);

	CHECK_EQ(returned, poly0);
	CHECK(source.tuned());
	const size_t expected_request = expected_callback_size(kBlock, total_q28);
	size_t bad_requests = 0;
	for(size_t r : source.requests()) {
		if(r != expected_request) {
			bad_requests++;
		}
	}
	CHECK_EQ(bad_requests, static_cast<size_t>(0));
	CHECK(out.max_write <= kBlock);

	const size_t n = out.capture.size() / 2;
	const size_t skip = 10000;
	REQUIRE(n >= skip + 4096);
	const int16_t* iq = out.capture.data() + skip * 2;
	const double measured_f = estimate_freq(iq, n - skip, 0);
	note(cat("after in-stream tune: measured freq ", measured_f, " (expect ", f_u / actual_ratio, ")"));
	CHECK_NEAR(measured_f, f_u / actual_ratio, kFreqTol);
}

TEST(Tx_TuneInterpolationReconfigure,
	"TxThread::tune_interpolation state used by later reconfiguration",
	"after tuning the polyphase ratio, set_interpolation_hb() keeps that tuned polyphase ratio and "
	"recomputes the callback size from the new combined ratio with 1% headroom")
{
	const double ratio = 111.7;
	const uint32_t total_q28 = static_cast<uint32_t>(kQ28Unit / ratio);
	const uint32_t poly0 = total_q28 * 4;
	const uint32_t poly1 = static_cast<uint32_t>(static_cast<uint64_t>(poly0) * 995 / 1000);
	const int new_hb = 2;
	const uint32_t new_total_q28 = poly1 / new_hb;

	TxSource source = TxSource::pattern();
	TxResult out = run_tx(source, kBlock, [&](anysoap::TxThread& tx) {
		const uint32_t returned = tx.set_interpolation(ratio);
		CHECK_EQ(returned, poly0);
		tx.tune_interpolation(poly1);
		tx.set_interpolation_hb(new_hb);
	}, 20000);

	const size_t expected_request = expected_callback_size(kBlock, new_total_q28);
	size_t bad_requests = 0;
	for(size_t r : source.requests()) {
		if(r != expected_request) {
			bad_requests++;
		}
	}
	CHECK_EQ(bad_requests, static_cast<size_t>(0));

	const size_t k = source.total_returned();
	REQUIRE(k >= 1);
	const size_t expected_out = static_cast<size_t>(new_hb) *
		(((static_cast<uint64_t>(k) - 1) << 28) / poly1);
	CHECK_EQ(out.capture.size() / 2, expected_out);
	CHECK(out.max_write <= kBlock);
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

TEST(Tx_HalfbandInterpolator3TapModel,
	"anysoap::HalfbandInterpolator::process_block_3tapr (OutFsDiv64_Att70dB)",
	"output matches the independent zero-stuffed causal [side, center, side] model, including "
	"impulse response and delay state carried across blocks")
{
	const anysoap::HbModeI mode = anysoap::HbModeI::OutFsDiv64_Att70dB;

	// Impulse response must be [side, center, side, 0, ...] in causal output order.
	{
		set_context("single impulse at n=0, split over blocks -> expect [side, center, side, 0, ...]");
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);
		std::vector<int16_t> in = {10000, -20000, 0, 0, 0, 0};
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), 3, out.data());
		CHECK_EQ(got, static_cast<size_t>(6));

		const std::vector<int16_t> ref = hb3_reference_model(in);
		CHECK_LE(model_mismatch(out, ref), static_cast<size_t>(1));

		CHECK_NEAR(out[0], std::floor(kHb3Side * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[1], std::floor(kHb3Side * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[2], std::floor(kHb3Center * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[3], std::floor(kHb3Center * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[4], std::floor(kHb3Side * 10000.0 + 0.5), 1.0); // tail uses previous sample
		CHECK_NEAR(out[6], 0.0, 1.0);
	}

	// Arbitrary full-range samples, compared to the model and when split across blocks.
	{
		set_context("full-range pattern, one block vs split blocks -> model match and block continuity");
		const size_t n_in = 257;
		std::vector<int16_t> in(n_in * 2);
		for(size_t k = 0; k < n_in; ++k) {
			in[k * 2]     = static_cast<int16_t>(static_cast<int32_t>((static_cast<uint32_t>(k) * 7919u) % 65536u) - 32768);
			in[k * 2 + 1] = static_cast<int16_t>(static_cast<int32_t>((static_cast<uint32_t>(k) * 104729u) % 65536u) - 32768);
		}

		std::vector<int16_t> whole(in.size() * 2, 0);
		anysoap::HalfbandInterpolator hb_whole;
		hb_whole.set_mode(mode);
		const size_t got_whole = hb_whole.process_block(in.data(), n_in, whole.data());
		CHECK_EQ(got_whole, n_in * 2);

		const std::vector<int16_t> ref = hb3_reference_model(in);
		CHECK_EQ(whole.size(), ref.size());
		CHECK_LE(model_mismatch(whole, ref), static_cast<size_t>(1));

		const size_t blocks[] = {1, 7, 13, 64, 172};
		std::vector<int16_t> split_out(in.size() * 2, 0);
		anysoap::HalfbandInterpolator hb_split;
		hb_split.set_mode(mode);
		size_t pos = 0;
		size_t total_out = 0;
		for(size_t b : blocks) {
			const size_t got = hb_split.process_block(in.data() + pos * 2, b, split_out.data() + pos * 4);
			CHECK_EQ(got, b * 2);
			total_out += got;
			pos += b;
		}
		CHECK_EQ(pos, n_in);
		CHECK_EQ(total_out, n_in * 2);
		CHECK_EQ(first_mismatch(split_out, whole), split_out.size());
	}
}

TEST(Tx_HalfbandInterpolator3TapResponse,
	"anysoap::HalfbandInterpolator::process_block_3tapr (OutFsDiv64_Att70dB)",
	"passband gain is near unity up to the +-fs_out/(2*64) filter edge, image rejection meets the "
	"70 dB mode spec, and a full-scale input at the edge does not clip or wrap")
{
	const anysoap::HbModeI mode = anysoap::HbModeI::OutFsDiv64_Att70dB;
	const double fractions[] = {-1.0, -0.88, -0.45, -0.22, 0.123, 0.55, 0.74, 1.0};

	for(double fr : fractions) {
		const double f_in = fr * kHb3InRateEdge;
		const double f_out = fr * kHb3OutRateEdge;
		set_context(cat("tone ", f_in, " cycles/input (", f_out, " cycles/output) -> expect near-unity "
			"gain and >=70 dB image rejection"));
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);

		const size_t n_in = 8192;
		std::vector<int16_t> in = tone_vector(n_in, f_in, 20000.0);
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), n_in, out.data());
		CHECK_EQ(got, n_in * 2);

		const size_t skip = 8;
		const size_t n_out = n_in * 2;
		const double wanted_f = wrap_freq(f_in / 2.0);
		const double image_f = wrap_freq((1.0 + f_in) / 2.0);
		const double wanted = measure_tone(out.data() + skip * 2, n_out - skip, wanted_f).amp;
		const double image = measure_tone(out.data() + skip * 2, n_out - skip, image_f).amp;

		const double gain_db = to_db(wanted / rms(in.data(), n_in));
		const double rejection_db = to_db(wanted / image);
		note(cat("measured gain ", gain_db, " dB, image rejection ", rejection_db, " dB"));
		CHECK_NEAR(gain_db, 0.0, 0.02);
		// Integer-coefficient rounding puts the edge rejection at about 69.7 dB; use the standard allowance.
		CHECK_GE(rejection_db, 70.0 - kAliasAllowanceDb);
	}

	const double full_scale_tones[] = {-kHb3InRateEdge, 0.0, kHb3InRateEdge};
	for(double f_in : full_scale_tones) {
		set_context(cat("full-scale tone ", f_in, " cycles/input -> no clipping or wrap"));
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);
		const size_t n_in = 1024;
		std::vector<int16_t> in = tone_vector(n_in, f_in, 32767.0);
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), n_in, out.data());
		CHECK_EQ(got, n_in * 2);

		const std::vector<int16_t> ref = hb3_reference_model(in);
		CHECK_EQ(out.size(), ref.size());
		CHECK_LE(model_mismatch(out, ref), static_cast<size_t>(1));
	}
}

TEST(Tx_HalfbandInterpolator7TapModel,
	"anysoap::HalfbandInterpolator::process_block_7tapr (OutFsDiv16_Att85dB)",
	"output matches the independent zero-stuffed causal [outer, 0, inner, center, inner, 0, outer] "
	"model, including impulse response and delay state carried across blocks")
{
	const anysoap::HbModeI mode = anysoap::HbModeI::OutFsDiv16_Att85dB;

	// Impulse response must be [outer, 0, inner, center, inner, 0, outer, 0, ...] in causal output order.
	{
		set_context("single impulse at n=0, four input samples -> expect the causal 7-tap response");
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);
		std::vector<int16_t> in = {10000, -20000, 0, 0, 0, 0, 0, 0};
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), 4, out.data());
		CHECK_EQ(got, static_cast<size_t>(8));

		const std::vector<int16_t> ref = hb7_reference_model(in);
		CHECK_LE(model_mismatch(out, ref), static_cast<size_t>(1));

		CHECK_NEAR(out[0], std::floor(kHb7Outer * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[1], std::floor(kHb7Outer * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[2], 0.0, 1.0);
		CHECK_NEAR(out[4], std::floor(kHb7Inner * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[5], std::floor(kHb7Inner * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[6], std::floor(kHb7Center * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[7], std::floor(kHb7Center * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[8], std::floor(kHb7Inner * 10000.0 + 0.5), 1.0);
		CHECK_NEAR(out[9], std::floor(kHb7Inner * -20000.0 + 0.5), 1.0);
		CHECK_NEAR(out[10], 0.0, 1.0);
		CHECK_NEAR(out[12], std::floor(kHb7Outer * 10000.0 + 0.5), 1.0); // tail uses x[n-3]
		CHECK_NEAR(out[13], std::floor(kHb7Outer * -20000.0 + 0.5), 1.0);
	}

	// Moderate-amplitude arbitrary samples (the 7-tap even branch has L1 gain above unity),
	// compared to the model and when split across blocks.
	{
		set_context("arbitrary pattern, one block vs split blocks -> model match and block continuity");
		const size_t n_in = 257;
		std::vector<int16_t> in(n_in * 2);
		for(size_t k = 0; k < n_in; ++k) {
			in[k * 2]     = static_cast<int16_t>(static_cast<int32_t>((static_cast<uint32_t>(k) * 7919u) % 24001u) - 12000);
			in[k * 2 + 1] = static_cast<int16_t>(static_cast<int32_t>((static_cast<uint32_t>(k) * 104729u) % 24001u) - 12000);
		}

		std::vector<int16_t> whole(in.size() * 2, 0);
		anysoap::HalfbandInterpolator hb_whole;
		hb_whole.set_mode(mode);
		const size_t got_whole = hb_whole.process_block(in.data(), n_in, whole.data());
		CHECK_EQ(got_whole, n_in * 2);

		const std::vector<int16_t> ref = hb7_reference_model(in);
		CHECK_EQ(whole.size(), ref.size());
		CHECK_LE(model_mismatch(whole, ref), static_cast<size_t>(1));

		const size_t blocks[] = {1, 7, 13, 64, 172};
		std::vector<int16_t> split_out(in.size() * 2, 0);
		anysoap::HalfbandInterpolator hb_split;
		hb_split.set_mode(mode);
		size_t pos = 0;
		size_t total_out = 0;
		for(size_t b : blocks) {
			const size_t got = hb_split.process_block(in.data() + pos * 2, b, split_out.data() + pos * 4);
			CHECK_EQ(got, b * 2);
			total_out += got;
			pos += b;
		}
		CHECK_EQ(pos, n_in);
		CHECK_EQ(total_out, n_in * 2);
		CHECK_EQ(first_mismatch(split_out, whole), split_out.size());
	}
}

TEST(Tx_HalfbandInterpolator7TapResponse,
	"anysoap::HalfbandInterpolator::process_block_7tapr (OutFsDiv16_Att85dB)",
	"passband gain is near unity up to the +-fs_out/(2*16) filter edge, image rejection meets the "
	"85 dB mode spec, and a full-scale input at the edge does not clip or wrap")
{
	const anysoap::HbModeI mode = anysoap::HbModeI::OutFsDiv16_Att85dB;
	const double fractions[] = {-1.0, -0.88, -0.45, -0.22, 0.123, 0.55, 0.74, 1.0};

	for(double fr : fractions) {
		const double f_in = fr * kHb7InRateEdge;
		const double f_out = fr * kHb7OutRateEdge;
		set_context(cat("tone ", f_in, " cycles/input (", f_out, " cycles/output) -> expect near-unity "
			"gain and >=85 dB image rejection"));
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);

		const size_t n_in = 8192;
		std::vector<int16_t> in = tone_vector(n_in, f_in, 20000.0);
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), n_in, out.data());
		CHECK_EQ(got, n_in * 2);

		const size_t skip = 8;
		const size_t n_out = n_in * 2;
		const double wanted_f = wrap_freq(f_in / 2.0);
		const double image_f = wrap_freq((1.0 + f_in) / 2.0);
		const double wanted = measure_tone(out.data() + skip * 2, n_out - skip, wanted_f).amp;
		const double image = measure_tone(out.data() + skip * 2, n_out - skip, image_f).amp;

		const double gain_db = to_db(wanted / rms(in.data(), n_in));
		const double rejection_db = to_db(wanted / image);
		note(cat("measured gain ", gain_db, " dB, image rejection ", rejection_db, " dB"));
		CHECK_NEAR(gain_db, 0.0, 0.02);
		CHECK_GE(rejection_db, 85.0 - kAliasAllowanceDb);
	}

	const double full_scale_tones[] = {-kHb7InRateEdge, 0.0, kHb7InRateEdge};
	for(double f_in : full_scale_tones) {
		set_context(cat("full-scale tone ", f_in, " cycles/input -> no clipping or wrap"));
		anysoap::HalfbandInterpolator hb;
		hb.set_mode(mode);
		const size_t n_in = 1024;
		std::vector<int16_t> in = tone_vector(n_in, f_in, 32767.0);
		std::vector<int16_t> out(in.size() * 2, 0);
		const size_t got = hb.process_block(in.data(), n_in, out.data());
		CHECK_EQ(got, n_in * 2);

		const std::vector<int16_t> ref = hb7_reference_model(in);
		CHECK_EQ(out.size(), ref.size());
		CHECK_LE(model_mismatch(out, ref), static_cast<size_t>(1));
	}
}
