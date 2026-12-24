#ifndef ANYSOAP_UTILS_HPP
#define ANYSOAP_UTILS_HPP
#include <cmath>
#include <cstddef>
#include <iostream>
#include <fstream>

static inline double bessel_i0(double x)
{
	double sum = 1.0;
	double term = 1.0;
	double y = 0.25 * x * x;

	for(int k = 1; k < 100; ++k) {
		term *= y / (static_cast<double>(k) * k);
		sum += term;
		if(term < sum * 1e-16) {
			break;
		}
	}

	return sum;
}

static inline double kaiser_window(size_t index, size_t numTaps, double beta)
{
	if(numTaps <= 1) {
		return 1.0;
	}

	double x = 2.0 * static_cast<double>(index) / static_cast<double>(numTaps - 1) - 1.0;
	double radicand = 1.0 - x * x;
	if(radicand < 0.0) {
		radicand = 0.0;
	}

	return bessel_i0(beta * std::sqrt(radicand)) / bessel_i0(beta);
}

static inline int ceil_log2(int val) {
	int shifts = 0;
	int p = 1;
	while(p < val) {
		p <<= 1;
		shifts++;
	}
	return shifts;
}

static inline size_t ceil_exp2(size_t val) {
	size_t p = 1;
	while(p < val) {
		p <<= 1;
	}
	return p;
}

static inline int16_t saturate_to_int16(int32_t value) {
	if(value > 32767) return 32767;
	if(value < -32768) return -32768;
	return static_cast<int16_t>(value);
}

static inline int16_t saturate_to_int16(int64_t value) {
	if(value > 32767) return 32767;
	if(value < -32768) return -32768;
	return static_cast<int16_t>(value);
}

static void inline deinterleave_vector(int16_t* in, int16_t* io, int16_t* qo, size_t n)
{
	for(size_t i=0; i<n; i++) {
		int16_t i_val = in[i*2+0];
		int16_t q_val = in[i*2+1];
		io[i] = i_val;
		qo[i] = q_val;
	}
}	

static void inline interleave_vector(int16_t* ii, int16_t* qi, int16_t* out, size_t n)
{
	for(size_t i=0; i<n; i++) {
		int16_t i_val = ii[i];
		int16_t q_val = qi[i];
		out[i*2+0] = i_val;
		out[i*2+1] = q_val;
	}
}

static inline bool save_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1)
{
    std::ofstream out(filename);
    if(!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for(size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[i];
        out << i_part;

        if(columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if(i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if(columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

static inline bool save_iq_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1)
{
    std::ofstream out(filename);
    if(!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for(size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[2 * i];
        int16_t q_part = raw_data[2 * i + 1];
        out << i_part;
        if(q_part >= 0) {
            out << "+";
        }
        out << q_part << "i";

        if(columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if(i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if(columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

#endif // ANYSOAP_UTILS_HPP