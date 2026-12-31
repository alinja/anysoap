#ifndef ANYSOAP_TEST_TEST_SIGNAL_HPP
#define ANYSOAP_TEST_TEST_SIGNAL_HPP

#include <cstdint>
#include <cstddef>
#include <vector>

namespace anysoap_test {

// Deterministic non-periodic pattern: I[k] = k, Q[k] = -3*k (wrapped to int16), k = first_index + sample index.
// Swapped, duplicated or dropped samples/channels change the output.
void fill_pattern(int16_t* iq, size_t n, size_t first_index);

// Complex tone at f cycles/sample. phase is carried between calls.
void make_tone(int16_t* iq, size_t n, double f, double amp, double& phase);

// n complex samples of a tone at f cycles/sample, starting at phase 0
std::vector<int16_t> tone_vector(size_t n, double f, double amp);

// Wraps a normalized frequency into [-0.5, 0.5]
double wrap_freq(double f);

// RMS magnitude of n complex samples (a complex tone of amplitude A has rms A)
double rms(const int16_t* iq, size_t n);

// Largest deviation, in cycles, of any sample-to-sample phase advance from the expected f cycles/sample,
// ignoring the first skip samples. Catches phase resets/discontinuities at block boundaries.
double max_phase_step_error(const int16_t* iq, size_t n, double f, size_t skip);

// Frequency in cycles/sample from mean sample-to-sample phase advance, ignoring the first skip samples
double estimate_freq(const int16_t* iq, size_t n, size_t skip);

struct ToneMeasure {
	double amp;  // amplitude of the complex tone, in the units of the samples
	double freq; // frequency it was found at, cycles/sample
};

// Amplitude of the complex tone near f (cycles/sample) in n samples. Uses a Hann-windowed correlation
// at the frequency, refined within +-search_bins FFT bins around f (0 = measure exactly at f). Other
// tones further than a few bins away do not leak into the result.
ToneMeasure measure_tone(const int16_t* iq, size_t n, double f, double search_bins = 0.5);

struct SinadMeasure {
	double amp;       // amplitude of the fitted complex tone, in the units of the samples
	double freq;      // frequency of the fitted tone, cycles/sample
	double noise_rms; // RMS of everything else within +-band_edge, in the units of the samples
	double snr_db;    // 20*log10(amp / noise_rms)
};

// In-band SNR (signal to noise and distortion) of the complex tone near f (cycles/sample) in n samples.
// The tone is fitted and removed in the time domain, then the power of the rest within +-band_edge is
// measured with a Hann-windowed FFT. The result includes int16 quantization, spurs and harmonics, not
// just white noise. n must be a power of two and band_edge must be in (0, 0.5).
SinadMeasure measure_sinad(const int16_t* iq, size_t n, double f, double band_edge, double search_bins = 0.5);

struct SpurMeasure {
	double dbc;  // amplitude of the strongest spur relative to the fitted tone, in dBc (negative)
	double freq; // frequency of the spur, cycles/sample
};

// Strongest spur of the complex tone near f in n samples. The tone is fitted and removed in the time
// domain, the Hann-windowed residual is zero padded 4x, and the largest FFT bin over the whole +-0.5
// band is returned. n must be a power of two.
SpurMeasure measure_worst_spur(const int16_t* iq, size_t n, double f, double search_bins = 0.5);

// 20*log10 of an amplitude ratio
double to_db(double amplitude_ratio);

// Index of first differing element, or a.size() if equal (sizes must match, else returns min size)
size_t first_mismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b);

}

#endif // ANYSOAP_TEST_TEST_SIGNAL_HPP
