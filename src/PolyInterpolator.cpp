#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <cmath>

#include <anysoap/PolyInterpolator.hpp>
#include "utils.hpp"

namespace anysoap {

/*static bool save_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1) {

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

static int ceil_log2(int val) {
	int shifts = 0;
	int p = 1;
	while(p < val) {
		p <<= 1;
		shifts++;
	}
	return shifts;
}

static size_t ceil_exp2(size_t val) {
	size_t p = 1;
	while(p < val) {
		p <<= 1;
	}
	return p;
}*/

/*static int16_t saturate_to_int16(int64_t value) {
	if(value > 32767) return 32767;
	if(value < -32768) return -32768;
	return static_cast<int16_t>(value);
}*/

// interpolation ratio is defined by decimationRatio_q28 as "decimation ratio from output to input"
PolyInterpolator::PolyInterpolator(uint32_t decimationRatio_q28, size_t phaseBits)
	: m_decim_ratio_q28(decimationRatio_q28)
	, m_phase_bits(phaseBits)
	, m_num_phases(1ULL << phaseBits)
	, m_ring_wridx(0)
	, m_inputphase_acc_q28(0x00000000)
{
	m_phase_mask = m_num_phases - 1;

	tune_decimation_ratio(decimationRatio_q28);

	std::vector<int16_t> linearCoeffs;
	m_interp_ratio_q28 = 0x40000000;
	const double headroom = 0.9985;
	double scale = 16384.0*2*headroom;
	const WindowType windowType = WindowType::Kaiser;
	//const double kaiserBeta = 8.6; //90dB
	//const double kaiserBeta = 7.86; //80dB
	const double kaiserBeta = 6.2; //65dB
	int mode = 1; // TODO(dsp): interface for fine-tuning the filter
	if(mode) {
		double cutoff = 0.982;
		size_t tapsPerPhase = 24;  // 85% input BW, ~65dB image attn
		linearCoeffs = generate_polyphase_coeffs(m_num_phases, tapsPerPhase, cutoff/2, scale, windowType, kaiserBeta);
		m_output_bit_shift = 15;
	} else {
		double cutoff = 0.8;
		size_t tapsPerPhase = 12; // 70% input BW, ~65dB image attn
		linearCoeffs = generate_polyphase_coeffs(m_num_phases, tapsPerPhase, cutoff/2, scale, windowType, kaiserBeta);
		m_output_bit_shift = 15;
	}
	m_rounding_compensation = (1 << (m_output_bit_shift - 1));

	if(linearCoeffs.size() % m_num_phases != 0) {
		throw std::invalid_argument("PolyInterpolator: generated coefficients are not a multiple of the phase count");
	}

	m_taps_per_phase = linearCoeffs.size() / m_num_phases;

	//Organize phases to vector of vector
	std::vector<std::vector<int16_t>> sub_filters;
	sub_filters.resize(m_num_phases, std::vector<int16_t>(m_taps_per_phase));
	for(size_t i = 0; i < linearCoeffs.size(); ++i) {
		size_t phase = ~i & m_phase_mask;
		//size_t phase =i & m_phase_mask;
		size_t tap = i >> m_phase_bits;
		sub_filters[phase][tap] = linearCoeffs[i];
	}
	
	//Organize phases to linear vector with power of 2 offset
	m_phase_slot_addr_shift = ceil_log2(m_taps_per_phase);
	int tapsPerPhaseP2 = 1 << m_phase_slot_addr_shift;
	m_filter.resize(m_num_phases*tapsPerPhaseP2);
	for(size_t i = 0; i < m_num_phases; ++i) {
		for(size_t j = 0; j < m_taps_per_phase; ++j) {
			m_filter[(i<<m_phase_slot_addr_shift)+j] = sub_filters[i][j];
		}
	}
	//std::cout << "m_filter=" << m_filter.size() << std::endl;

	
	// TODO(dsp): some strange stopband peaks?
	//f=dlmread('coeffi.txt'); freqz(f/2^15); stem(f)
	//f=dlmread('coeffi.txt'); f=f(1:256:end);freqz(f/2^15); stem(f)
	//save_int16_to_octave("coeffi.txt", linearCoeffs.data(), linearCoeffs.size());

	size_t requiredElements = ceil_exp2(m_taps_per_phase * 2);
	m_ring_buffer_i.resize(requiredElements*2, 0);
	m_ring_buffer_q.resize(requiredElements*2, 0);

	m_ring_mask = requiredElements - 1;
}

// For fast fine-tuning without filter update
void PolyInterpolator::tune_decimation_ratio(uint32_t decimationRatio_q28)
{
	if(decimationRatio_q28 == 0)
		throw std::invalid_argument("PolyInterpolator::tune_decimation_ratio: decimationRatio_q28 invalid");
	m_decim_ratio_q28 = decimationRatio_q28;
}

size_t PolyInterpolator::max_output_samples(size_t n, uint32_t decimationRatio_q28) const
{
	if(decimationRatio_q28 == 0)
		throw std::invalid_argument("PolyInterpolator::max_output_samples: decimationRatio_q28 invalid");
	if(n == 0)
		return 0;

	const uint64_t unit = 0x10000000ull;
	const uint64_t ratio = decimationRatio_q28;
	// The first block after tuning can still carry an accumulator from the previous ratio.
	const uint64_t first = (static_cast<uint64_t>(m_inputphase_acc_q28) + static_cast<uint64_t>(n - 1) * unit) / ratio;
	// Later blocks start with an accumulator below ratio + unit.
	const uint64_t steady = (static_cast<uint64_t>(n) * unit + ratio - 1) / ratio;
	return static_cast<size_t>(std::max(first, steady));
}

std::vector<int16_t> PolyInterpolator::generate_polyphase_coeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio, double scale,
	WindowType windowType, double kaiserBeta) {
	if(windowType == WindowType::Kaiser && (!std::isfinite(kaiserBeta) || kaiserBeta < 0.0)) {
		throw std::invalid_argument("PolyInterpolator::generate_polyphase_coeffs: kaiserBeta invalid");
	}

	size_t numTaps = numPhases * tapsPerPhase;
	std::vector<double> protoCoeffs(numTaps, 0.0);
	
	double fc = cutoffRatio / static_cast<double>(numPhases);
	double m = static_cast<double>(numTaps - 1);
	double sum = 0.0;

	for(size_t i = 0; i < numTaps; ++i) {
		double n = static_cast<double>(i) - m / 2.0;
		double sincVal = 0.0;
		
		if(std::abs(n) < 1e-12) {
			sincVal = 2.0 * fc;
		} else {
			sincVal = std::sin(2.0 * M_PI * fc * n) / (M_PI * n);
		}
		
		// Windowing
		double window = 0.0;
		switch(windowType) {
		case WindowType::Blackman:
			window = 0.42 - 0.50 * std::cos(2.0 * M_PI * static_cast<double>(i) / m) + 0.08 * std::cos(4.0 * M_PI * static_cast<double>(i) / m);
			break;
		case WindowType::Kaiser:
			window = kaiser_window(i, numTaps, kaiserBeta);
			break;
		}
		protoCoeffs[i] = sincVal * window;
		sum += protoCoeffs[i];
	}

	double normFactor = static_cast<double>(numPhases) / sum * scale;
	//double maxVal = 0.0;
	std::vector<int16_t> linearCoeffs(numTaps, 0);
	for(size_t i = 0; i < numTaps; ++i) {
		linearCoeffs[i] = round(protoCoeffs[i] * normFactor);
		//protoCoeffs[i] *= normFactor;
		//if(std::abs(protoCoeffs[i]) > maxVal) {
		//	maxVal = std::abs(protoCoeffs[i]);
		//}
	}

	return linearCoeffs;
}

// No sanity checks (for performance)
// Output write size is n/decim_ratio and not checked!
size_t PolyInterpolator::process_block(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	size_t mask = m_ring_mask >> 1;
	const size_t phase_bits = m_phase_bits;
	const size_t phase_mask = m_phase_mask;
	const size_t phase_slot_addr_shift = m_phase_slot_addr_shift;
	const size_t output_bit_shift = m_output_bit_shift;
	const int16_t rounding_compensation = m_rounding_compensation;

	for(size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];
		m_ring_wridx = (m_ring_wridx - 1) & mask;
		m_ring_buffer_i[m_ring_wridx] = sample_i;
		m_ring_buffer_q[m_ring_wridx] = sample_q;
		m_ring_buffer_i[(mask+1) + m_ring_wridx] = sample_i;
		m_ring_buffer_q[(mask+1) + m_ring_wridx] = sample_q;

		//while(m_inputphase_acc_q28 < 0x10000000) {
		//	m_inputphase_acc_q28 += m_decim_ratio_q28;
		while(m_inputphase_acc_q28 >= m_decim_ratio_q28) {
			m_inputphase_acc_q28 -= m_decim_ratio_q28;

			size_t phase_select = static_cast<size_t>(m_inputphase_acc_q28 >> (28 - phase_bits)) & phase_mask;
			const int16_t* const __restrict filter_taps = &m_filter[phase_select << phase_slot_addr_shift];

			int32_t acc_i = 0;
			int32_t acc_q = 0;
			for(size_t t = 0; t < m_taps_per_phase; ++t) {
				int16_t coeff = filter_taps[t];
				size_t idx = (m_ring_wridx + t);
				acc_i += static_cast<int32_t>(m_ring_buffer_i[idx]) * coeff;
				acc_q += static_cast<int32_t>(m_ring_buffer_q[idx]) * coeff;
			}
			acc_i = (acc_i + rounding_compensation) >> output_bit_shift;
			acc_q = (acc_q + rounding_compensation) >> output_bit_shift;

			iq_out[oidx*2]   = acc_i;
			iq_out[oidx*2+1] = acc_q;
			oidx++;
		}
		//m_inputphase_acc_q28 -= 0x10000000;
		m_inputphase_acc_q28 += 0x10000000;
	}

	return oidx;
}

}