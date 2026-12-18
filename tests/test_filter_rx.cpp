#include <cmath>
#include <cstdint>
#include <vector>

#include "support/Check.hpp"
#include "support/FilterSpecs.hpp"
#include "support/FilterSweep.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;
using anysoap::UsableBw;

namespace {

// Single halfband configurations. Each hb ratio is the chain of stages for a UsableBw, see set_decimation_hb
std::vector<RxCase> halfband_cases()
{
	return {
		rx_halfband(2, UsableBw::InFsDiv4),
		rx_halfband(2, UsableBw::InFsDiv8),
		rx_halfband(2, UsableBw::InFsDiv16),
		rx_halfband(2, UsableBw::InFsDiv32),
		rx_halfband(2, UsableBw::InFsDiv64),
		rx_halfband(4, UsableBw::InFsDiv8),
		rx_halfband(4, UsableBw::InFsDiv64),
		rx_halfband(8, UsableBw::InFsDiv16),
		rx_halfband(8, UsableBw::InFsDiv64),
		rx_halfband(16, UsableBw::InFsDiv32),
		rx_halfband(16, UsableBw::InFsDiv64),
	};
}

std::vector<RxCase> polyphase_cases()
{
	return {rx_poly(1.17), rx_poly(1.5), rx_poly(2.0), rx_poly(3.78), rx_poly(5.0), rx_poly(5.72), rx_poly(7.73), rx_poly(14.97)};
}

// set_decimation(ratio, bw): up to 8 polyphase only, above that halfband stages (bw matters) in front
std::vector<RxCase> auto_cases()
{
	return {
		rx_auto(4.0, 1, UsableBw::InFsDiv16),
		rx_auto(10.0, 2, UsableBw::InFsDiv16),
		rx_auto(10.0, 2, UsableBw::InFsDiv4),
		rx_auto(25.0, 4, UsableBw::InFsDiv16),
		rx_auto(64.0, 8, UsableBw::InFsDiv16),
		rx_auto(100.0, 16, UsableBw::InFsDiv32),
	};
}

}

TEST(Filter_MeasureToneSelfTest,
	"tests/support/TestSignal measure_tone (the measuring tool itself, no anysoap code)",
	"amplitude and frequency of synthetic tones are recovered, including a tone 90 dB below a strong "
	"one after int16 rounding, and an empty frequency reads near zero")
{
	const size_t n = 8192;

	struct Tone { double f; double amp; };
	const Tone tones[] = {{0.1234, 28000.0}, {-0.4321, 1000.0}, {0.0771, 10.0}};
	for(const Tone& t : tones) {
		set_context(cat("single tone f=", t.f, " amp=", t.amp, " -> expect amp within 0.2% + 0.02, freq within 1e-6"));
		const std::vector<int16_t> iq = tone_vector(n, t.f, t.amp);
		// start the search off to the side, to see it refine
		const ToneMeasure m = measure_tone(iq.data(), n, t.f + 0.4 / n);
		CHECK_NEAR(m.amp, t.amp, t.amp * 0.002 + 0.02);
		CHECK_NEAR(m.freq, t.f, 1e-6);
	}

	// A strong tone plus a weak one, rounded to int16 the way a filter output would be
	const double f1 = 0.2013;
	const double f2 = -0.3171;
	const double levels_db[] = {-60.0, -90.0};
	for(double db : levels_db) {
		const double a2 = 28000.0 * std::pow(10.0, db / 20.0);
		set_context(cat("28000 at ", f1, " plus ", db, " dB (", a2, ") at ", f2, " -> expect weak tone within 15%"));
		std::vector<int16_t> iq(n * 2);
		for(size_t i = 0; i < n; i++) {
			const double p1 = 2 * M_PI * f1 * i;
			const double p2 = 2 * M_PI * f2 * i;
			iq[2 * i] = static_cast<int16_t>(std::lround(28000.0 * std::cos(p1) + a2 * std::cos(p2)));
			iq[2 * i + 1] = static_cast<int16_t>(std::lround(28000.0 * std::sin(p1) + a2 * std::sin(p2)));
		}
		CHECK_NEAR(measure_tone(iq.data(), n, f2).amp, a2, a2 * 0.15);
		CHECK_NEAR(measure_tone(iq.data(), n, f1).amp, 28000.0, 28000.0 * 0.002);
		CHECK_LE(measure_tone(iq.data(), n, 0.37).amp, 0.05); // nothing there: the noise floor
	}
}

TEST(Filter_Rx_Passband_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"gain is flat within +-0.10 dB over the usable band +-fs_in/(2N), for tones of both signs, "
	"for each ratio and bandwidth; a swapped I/Q or wrong coefficients in a stage fail")
{
	for(const RxCase& c : halfband_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"gain is flat within +-0.10 dB over +-85% of the output Nyquist, for tones of both signs, "
	"for integer and fractional ratios")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"gain is flat within +-0.10 dB over the usable band of the pipe set_decimation builds "
	"(the narrower of the halfband and polyphase bands)")
{
	for(const RxCase& c : auto_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_AliasRejection_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"tones that fold into the usable band at the decimator are attenuated by the nominal dB of the "
	"weakest stage (DIV4 70, DIV8 65, DIV16 85, DIV32 55, DIV64 70), within 1 dB measurement allowance")
{
	for(const RxCase& c : halfband_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"tones that fold into +-85% of the output Nyquist are attenuated by at least 55 dB, within 1 dB "
	"measurement allowance")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"aliases into the usable band of the combined pipe are attenuated by the weaker of the halfband "
	"chain and the polyphase spec, within 1 dB measurement allowance")
{
	for(const RxCase& c : auto_cases()) {
		rx_alias(c);
	}
}
