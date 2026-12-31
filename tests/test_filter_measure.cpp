#include <cmath>
#include <cstdint>
#include <vector>

#include "support/Check.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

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

static std::vector<int16_t> two_tone_vector(size_t n, double f1, double a1, double f2, double a2)
{
	std::vector<int16_t> iq(n * 2);
	for(size_t i = 0; i < n; i++) {
		const double p1 = 2 * M_PI * f1 * i;
		const double p2 = 2 * M_PI * f2 * i;
		iq[2 * i] = static_cast<int16_t>(std::lround(a1 * std::cos(p1) + a2 * std::cos(p2)));
		iq[2 * i + 1] = static_cast<int16_t>(std::lround(a1 * std::sin(p1) + a2 * std::sin(p2)));
	}
	return iq;
}

TEST(Filter_MeasureSinadSelfTest,
	"tests/support/TestSignal measure_sinad (the measuring tool itself, no anysoap code)",
	"in-band SNR recovers a known spur level, ignores a strong out-of-band tone, and reads the "
	"quantization floor for a clean full-scale tone")
{
	const size_t n = 8192;

	set_context("clean full-scale tone at 0.1234, band +-0.425 -> expect the int16 quantization floor");
	{
		const std::vector<int16_t> iq = tone_vector(n, 0.1234, 32767.0);
		const SinadMeasure m = measure_sinad(iq.data(), n, 0.1234, 0.425);
		CHECK_NEAR(m.amp, 32767.0, 32767.0 * 0.002);
		CHECK_GE(m.snr_db, 90.0);
	}

	set_context("20000 at 0.1234 plus -80 dBc at -0.31, band +-0.425 -> expect about 80 dB");
	{
		const std::vector<int16_t> iq = two_tone_vector(n, 0.1234, 20000.0, -0.31, 2.0);
		const SinadMeasure m = measure_sinad(iq.data(), n, 0.1234, 0.425);
		CHECK_NEAR(m.snr_db, 80.0, 2.0);
	}

	set_context("20000 at 0.1 plus -20 dBc at 0.45, band +-0.2 -> expect the quantization floor");
	{
		const std::vector<int16_t> iq = two_tone_vector(n, 0.1, 20000.0, 0.45, 2000.0);
		const SinadMeasure m = measure_sinad(iq.data(), n, 0.1, 0.2);
		CHECK_GE(m.snr_db, 90.0);
	}
}

TEST(Filter_MeasureSpurSelfTest,
	"tests/support/TestSignal measure_worst_spur (the measuring tool itself, no anysoap code)",
	"strongest-spur level and frequency recover a known second tone at -50, -70 and -90 dBc at "
	"three frequencies, within 0.5 dB and half an FFT bin")
{
	const size_t n = 8192;
	const double f1 = 0.1234;
	const double a1 = 28000.0;
	const double freqs[] = {-0.3171, 0.0771, 0.4321};
	const double levels_db[] = {-50.0, -70.0, -90.0};
	for(double f2 : freqs) {
		for(double db : levels_db) {
			const double a2 = a1 * std::pow(10.0, db / 20.0);
			set_context(cat("28000 at ", f1, " plus ", db, " dBc at ", f2, " -> expect spur at ", db, " dBc, f2"));
			const std::vector<int16_t> iq = two_tone_vector(n, f1, a1, f2, a2);
			const SpurMeasure m = measure_worst_spur(iq.data(), n, f1);
			CHECK_NEAR(m.dbc, db, 0.5);
			CHECK_NEAR(m.freq, wrap_freq(f2), 0.5 / n);
		}
	}
}
