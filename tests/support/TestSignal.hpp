#ifndef ANYSOAP_TEST_TEST_SIGNAL_HPP
#define ANYSOAP_TEST_TEST_SIGNAL_HPP

#include <cstdint>
#include <cstddef>
#include <vector>

namespace anysoap_test {

// Deterministic non-periodic pattern: I[k] = k, Q[k] = -3*k (wrapped to int16), k = first_index + sample index.
// Swapped, duplicated or dropped samples/channels change the output.
void fillPattern(int16_t* d, size_t n, size_t first_index);

// Complex tone at f cycles/sample. phase is carried between calls.
void makeTone(int16_t* d, size_t n, double f, double amp, double& phase);

// n complex samples of a tone at f cycles/sample, starting at phase 0
std::vector<int16_t> toneVector(size_t n, double f, double amp);

// Wraps a normalized frequency into [-0.5, 0.5]
double wrapFreq(double f);

// RMS magnitude of n complex samples (a complex tone of amplitude A has rms A)
double rms(const int16_t* d, size_t n);

// Largest deviation, in cycles, of any sample-to-sample phase advance from the expected f cycles/sample,
// ignoring the first skip samples. Catches phase resets/discontinuities at block boundaries.
double maxPhaseStepError(const int16_t* d, size_t n, double f, size_t skip);

// Frequency in cycles/sample from mean sample-to-sample phase advance, ignoring the first skip samples
double estimateFreq(const int16_t* d, size_t n, size_t skip);

// Index of first differing element, or a.size() if equal (sizes must match, else returns min size)
size_t firstMismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b);

}

#endif // ANYSOAP_TEST_TEST_SIGNAL_HPP
