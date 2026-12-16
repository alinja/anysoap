#include <algorithm>
#include <cmath>
#include <complex>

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
