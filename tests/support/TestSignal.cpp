#include <algorithm>
#include <cmath>
#include <complex>
#include <stdexcept>

#include "TestSignal.hpp"

namespace anysoap_test {

void fill_pattern(int16_t* iq, size_t n, size_t first_index)
{
	for(size_t i = 0; i < n; i++) {
		const uint32_t k = static_cast<uint32_t>(first_index + i);
		iq[i * 2 + 0] = static_cast<int16_t>(k);
		iq[i * 2 + 1] = static_cast<int16_t>(0u - 3u * k);
	}
}

void make_tone(int16_t* iq, size_t n, double f, double amp, double& phase)
{
	for(size_t i = 0; i < n; i++) {
		iq[i * 2 + 0] = static_cast<int16_t>(std::lround(amp * std::cos(phase)));
		iq[i * 2 + 1] = static_cast<int16_t>(std::lround(amp * std::sin(phase)));
		phase += 2 * M_PI * f;
	}
}

std::vector<int16_t> tone_vector(size_t n, double f, double amp)
{
	std::vector<int16_t> v(n * 2);
	double phase = 0.0;
	make_tone(v.data(), n, f, amp, phase);
	return v;
}

double wrap_freq(double f)
{
	return f - std::round(f);
}

double max_phase_step_error(const int16_t* iq, size_t n, double f, size_t skip)
{
	double worst = 0.0;
	for(size_t k = skip + 1; k < n; k++) {
		const std::complex<double> z0(iq[2 * (k - 1)], iq[2 * (k - 1) + 1]);
		const std::complex<double> z1(iq[2 * k], iq[2 * k + 1]);
		const double step = std::arg(z1 * std::conj(z0)) / (2 * M_PI);
		const double err = std::fabs(wrap_freq(step - f));
		worst = std::max(worst, err);
	}
	return worst;
}

double rms(const int16_t* iq, size_t n)
{
	if(n == 0) {
		return 0.0;
	}
	double sum = 0.0;
	for(size_t i = 0; i < n; i++) {
		const double re = iq[i * 2];
		const double im = iq[i * 2 + 1];
		sum += re * re + im * im;
	}
	return std::sqrt(sum / n);
}

double estimate_freq(const int16_t* iq, size_t n, size_t skip)
{
	std::complex<double> acc = 0;
	for(size_t k = skip + 1; k < n; k++) {
		const std::complex<double> z0(iq[2 * (k - 1)], iq[2 * (k - 1) + 1]);
		const std::complex<double> z1(iq[2 * k], iq[2 * k + 1]);
		acc += z1 * std::conj(z0);
	}
	return std::arg(acc) / (2 * M_PI);
}

// |sum w[i] * x[i] * exp(-j*2*pi*f*i)| / sum w[i]. The oscillator is a recurrence, renormalized now and then.
static double correlate(const int16_t* iq, const std::vector<double>& w, double wsum, double f)
{
	const double c = std::cos(2 * M_PI * f);
	const double s = -std::sin(2 * M_PI * f);
	double rr = 1.0;
	double ri = 0.0;
	double acc_r = 0.0;
	double acc_i = 0.0;
	for(size_t i = 0; i < w.size(); i++) {
		const double xr = iq[2 * i];
		const double xi = iq[2 * i + 1];
		acc_r += w[i] * (xr * rr - xi * ri);
		acc_i += w[i] * (xr * ri + xi * rr);
		const double nr = rr * c - ri * s;
		ri = rr * s + ri * c;
		rr = nr;
		if((i & 1023) == 1023) {
			const double norm = 1.0 / std::sqrt(rr * rr + ri * ri);
			rr *= norm;
			ri *= norm;
		}
	}
	return std::sqrt(acc_r * acc_r + acc_i * acc_i) / wsum;
}

ToneMeasure measure_tone(const int16_t* iq, size_t n, double f, double search_bins)
{
	std::vector<double> w(n);
	double wsum = 0.0;
	for(size_t i = 0; i < n; i++) {
		w[i] = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / n);
		wsum += w[i];
	}
	if(search_bins <= 0.0) {
		return ToneMeasure{correlate(iq, w, wsum, f), f};
	}

	// Golden section search for the maximum, the main lobe is unimodal within one bin
	const double phi = 0.5 * (std::sqrt(5.0) - 1.0);
	double lo = f - search_bins / n;
	double hi = f + search_bins / n;
	double x1 = hi - phi * (hi - lo);
	double x2 = lo + phi * (hi - lo);
	double y1 = correlate(iq, w, wsum, x1);
	double y2 = correlate(iq, w, wsum, x2);
	for(int it = 0; it < 30; it++) {
		if(y1 < y2) {
			lo = x1;
			x1 = x2;
			y1 = y2;
			x2 = lo + phi * (hi - lo);
			y2 = correlate(iq, w, wsum, x2);
		} else {
			hi = x2;
			x2 = x1;
			y2 = y1;
			x1 = hi - phi * (hi - lo);
			y1 = correlate(iq, w, wsum, x1);
		}
	}
	return y1 > y2 ? ToneMeasure{y1, x1} : ToneMeasure{y2, x2};
}

// (1/n) * sum x[i] * exp(-j*2*pi*f*i), with the oscillator as a recurrence like correlate()
static std::complex<double> correlate_complex(const int16_t* iq, size_t n, double f)
{
	const double c = std::cos(2 * M_PI * f);
	const double s = -std::sin(2 * M_PI * f);
	double rr = 1.0;
	double ri = 0.0;
	double acc_r = 0.0;
	double acc_i = 0.0;
	for(size_t i = 0; i < n; i++) {
		const double xr = iq[2 * i];
		const double xi = iq[2 * i + 1];
		acc_r += xr * rr - xi * ri;
		acc_i += xr * ri + xi * rr;
		const double nr = rr * c - ri * s;
		ri = rr * s + ri * c;
		rr = nr;
		if((i & 1023) == 1023) {
			const double norm = 1.0 / std::sqrt(rr * rr + ri * ri);
			rr *= norm;
			ri *= norm;
		}
	}
	return std::complex<double>(acc_r / n, acc_i / n);
}

// Minimizes the least-squares residual power of a single complex tone around f0
static double refine_tone_freq(const int16_t* iq, size_t n, double f0, double search_bins, double total_power)
{
	if(search_bins <= 0.0) {
		return f0;
	}
	const double phi = 0.5 * (std::sqrt(5.0) - 1.0);
	double lo = f0 - search_bins / n;
	double hi = f0 + search_bins / n;
	auto residual_power = [&](double f) {
		const std::complex<double> a = correlate_complex(iq, n, f);
		return std::max(0.0, total_power - std::norm(a));
	};
	double x1 = hi - phi * (hi - lo);
	double x2 = lo + phi * (hi - lo);
	double y1 = residual_power(x1);
	double y2 = residual_power(x2);
	for(int it = 0; it < 30; it++) {
		if(y1 < y2) {
			hi = x2;
			x2 = x1;
			y2 = y1;
			x1 = hi - phi * (hi - lo);
			y1 = residual_power(x1);
		} else {
			lo = x1;
			x1 = x2;
			y1 = y2;
			x2 = lo + phi * (hi - lo);
			y2 = residual_power(x2);
		}
	}
	return y1 < y2 ? x1 : x2;
}

// In-place forward radix-2 FFT
static void fft(std::vector<std::complex<double>>& a)
{
	const size_t n = a.size();
	for(size_t i = 1, j = 0; i < n; i++) {
		size_t bit = n >> 1;
		for(; j & bit; bit >>= 1) {
			j ^= bit;
		}
		j ^= bit;
		if(i < j) {
			std::swap(a[i], a[j]);
		}
	}
	for(size_t len = 2; len <= n; len <<= 1) {
		const double ang = -2.0 * M_PI / static_cast<double>(len);
		const std::complex<double> wlen(std::cos(ang), std::sin(ang));
		for(size_t i = 0; i < n; i += len) {
			std::complex<double> w(1.0, 0.0);
			for(size_t j = 0; j < len / 2; j++) {
				const std::complex<double> u = a[i + j];
				const std::complex<double> v = a[i + j + len / 2] * w;
				a[i + j] = u + v;
				a[i + j + len / 2] = u - v;
				w *= wlen;
			}
		}
	}
}

SinadMeasure measure_sinad(const int16_t* iq, size_t n, double f, double band_edge, double search_bins)
{
	if(n == 0 || (n & (n - 1)) != 0) {
		throw std::invalid_argument("measure_sinad: n must be a power of two");
	}
	if(!(band_edge > 0.0) || band_edge >= 0.5) {
		throw std::invalid_argument("measure_sinad: band_edge must be in (0, 0.5)");
	}
	const ToneMeasure coarse = measure_tone(iq, n, f, search_bins);
	const double total_rms = rms(iq, n);
	const double f_refined = refine_tone_freq(iq, n, coarse.freq, search_bins, total_rms * total_rms);
	const std::complex<double> amp = correlate_complex(iq, n, f_refined);

	std::vector<std::complex<double>> residual(n);
	const double c = std::cos(2 * M_PI * f_refined);
	const double s = std::sin(2 * M_PI * f_refined);
	double rr = 1.0;
	double ri = 0.0;
	double wsum2 = 0.0;
	for(size_t i = 0; i < n; i++) {
		const std::complex<double> z(iq[2 * i], iq[2 * i + 1]);
		const std::complex<double> predicted(amp.real() * rr - amp.imag() * ri,
			amp.real() * ri + amp.imag() * rr);
		const double w = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / n);
		residual[i] = (z - predicted) * w;
		wsum2 += w * w;
		const double nr = rr * c - ri * s;
		ri = rr * s + ri * c;
		rr = nr;
		if((i & 1023) == 1023) {
			const double norm = 1.0 / std::sqrt(rr * rr + ri * ri);
			rr *= norm;
			ri *= norm;
		}
	}
	fft(residual);

	double noise_power = 0.0;
	for(size_t k = 0; k < n; k++) {
		const double fbin = (k <= n / 2) ? static_cast<double>(k) / n : (static_cast<double>(k) - n) / n;
		if(std::fabs(fbin) <= band_edge) {
			noise_power += std::norm(residual[k]);
		}
	}
	noise_power /= static_cast<double>(n) * wsum2;

	const double amp_abs = std::abs(amp);
	const double noise_rms = std::sqrt(std::max(noise_power, 0.0));
	const double snr_db = 20.0 * std::log10(amp_abs / std::max(noise_rms, 1e-12));
	return SinadMeasure{amp_abs, f_refined, noise_rms, snr_db};
}

SpurMeasure measure_worst_spur(const int16_t* iq, size_t n, double f, double search_bins)
{
	if(n == 0 || (n & (n - 1)) != 0) {
		throw std::invalid_argument("measure_worst_spur: n must be a power of two");
	}
	const ToneMeasure coarse = measure_tone(iq, n, f, search_bins);
	const double total_rms = rms(iq, n);
	const double f_refined = refine_tone_freq(iq, n, coarse.freq, search_bins, total_rms * total_rms);
	const std::complex<double> amp = correlate_complex(iq, n, f_refined);

	// Zero pad the Hann-windowed residual 4x so a spur between FFT bins reads within about 0.1 dB.
	const size_t pad = n * 4;
	std::vector<std::complex<double>> residual(pad, std::complex<double>(0.0, 0.0));
	const double c = std::cos(2 * M_PI * f_refined);
	const double s = std::sin(2 * M_PI * f_refined);
	double rr = 1.0;
	double ri = 0.0;
	double wsum = 0.0;
	for(size_t i = 0; i < n; i++) {
		const std::complex<double> z(iq[2 * i], iq[2 * i + 1]);
		const std::complex<double> predicted(amp.real() * rr - amp.imag() * ri,
			amp.real() * ri + amp.imag() * rr);
		const double w = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / n);
		residual[i] = (z - predicted) * w;
		wsum += w;
		const double nr = rr * c - ri * s;
		ri = rr * s + ri * c;
		rr = nr;
		if((i & 1023) == 1023) {
			const double norm = 1.0 / std::sqrt(rr * rr + ri * ri);
			rr *= norm;
			ri *= norm;
		}
	}
	fft(residual);

	size_t peak = 0;
	double peak_mag = 0.0;
	for(size_t k = 0; k < pad; k++) {
		const double mag = std::abs(residual[k]);
		if(mag > peak_mag) {
			peak_mag = mag;
			peak = k;
		}
	}
	const double spur_amp = peak_mag / std::max(wsum, 1e-12);
	const double amp_abs = std::abs(amp);
	const double dbc = 20.0 * std::log10(std::max(spur_amp, 1e-12) / std::max(amp_abs, 1e-12));
	const long long signed_bin = peak <= pad / 2 ? static_cast<long long>(peak)
		: static_cast<long long>(peak) - static_cast<long long>(pad);
	const double freq = static_cast<double>(signed_bin) / static_cast<double>(pad);
	return SpurMeasure{dbc, freq};
}

double to_db(double amplitude_ratio)
{
	return 20.0 * std::log10(std::max(amplitude_ratio, 1e-12));
}

size_t first_mismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b)
{
	const size_t n = std::min(a.size(), b.size());
	for(size_t i = 0; i < n; i++) {
		if(a[i] != b[i]) {
			return i;
		}
	}
	return n;
}

}
