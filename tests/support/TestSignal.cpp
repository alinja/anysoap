#include <algorithm>
#include <cmath>
#include <complex>

#include "TestSignal.hpp"

namespace anysoap_test {

void fillPattern(int16_t* d, size_t n, size_t first_index)
{
	for (size_t i = 0; i < n; i++) {
		const uint32_t k = static_cast<uint32_t>(first_index + i);
		d[i * 2 + 0] = static_cast<int16_t>(k);
		d[i * 2 + 1] = static_cast<int16_t>(0u - 3u * k);
	}
}

void makeTone(int16_t* d, size_t n, double f, double amp, double& phase)
{
	for (size_t i = 0; i < n; i++) {
		d[i * 2 + 0] = static_cast<int16_t>(std::lround(amp * std::cos(phase)));
		d[i * 2 + 1] = static_cast<int16_t>(std::lround(amp * std::sin(phase)));
		phase += 2 * M_PI * f;
	}
}

std::vector<int16_t> toneVector(size_t n, double f, double amp)
{
	std::vector<int16_t> v(n * 2);
	double phase = 0.0;
	makeTone(v.data(), n, f, amp, phase);
	return v;
}

double wrapFreq(double f)
{
	return f - std::round(f);
}

double maxPhaseStepError(const int16_t* d, size_t n, double f, size_t skip)
{
	double worst = 0.0;
	for (size_t k = skip + 1; k < n; k++) {
		const std::complex<double> z0(d[2 * (k - 1)], d[2 * (k - 1) + 1]);
		const std::complex<double> z1(d[2 * k], d[2 * k + 1]);
		const double step = std::arg(z1 * std::conj(z0)) / (2 * M_PI);
		const double err = std::fabs(wrapFreq(step - f));
		worst = std::max(worst, err);
	}
	return worst;
}

double rms(const int16_t* d, size_t n)
{
	if (n == 0) {
		return 0.0;
	}
	double sum = 0.0;
	for (size_t i = 0; i < n; i++) {
		const double re = d[i * 2];
		const double im = d[i * 2 + 1];
		sum += re * re + im * im;
	}
	return std::sqrt(sum / n);
}

double estimateFreq(const int16_t* d, size_t n, size_t skip)
{
	std::complex<double> acc = 0;
	for (size_t k = skip + 1; k < n; k++) {
		const std::complex<double> z0(d[2 * (k - 1)], d[2 * (k - 1) + 1]);
		const std::complex<double> z1(d[2 * k], d[2 * k + 1]);
		acc += z1 * std::conj(z0);
	}
	return std::arg(acc) / (2 * M_PI);
}

size_t firstMismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b)
{
	const size_t n = std::min(a.size(), b.size());
	for (size_t i = 0; i < n; i++) {
		if (a[i] != b[i]) {
			return i;
		}
	}
	return n;
}

}
