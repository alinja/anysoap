#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <cstring>

#include <anysoap/PolyDecimator.hpp>
#include "utils.hpp"

namespace anysoap {

namespace {
constexpr size_t kChunkSamples = 1024;
}

PolyDecimator::PolyDecimator(uint32_t decimationRatio_q28, size_t phaseBits)
	: m_decim_ratio_q28(decimationRatio_q28)
	, m_phase_bits(phaseBits)
	, m_num_phases(1ULL << phaseBits)
	, m_inputphase_acc_q28(0x00000000)
{
	m_phase_mask = m_num_phases - 1;

	if(decimationRatio_q28 > 0xf0000000 || decimationRatio_q28 < 0x10000000) {
		throw std::invalid_argument("PolyDecimator::PolyDecimator: decimationRatio_q28 invalid");
	}

	std::vector<int16_t> linearCoeffs;
	double decimRatio = m_decim_ratio_q28 / (double)0x10000000;
	// Trim gain to not wrap output
	const double headroom = 0.9985;
	double scale = 16384.0*2*headroom;
	const WindowType windowType = WindowType::Kaiser;
	//const double kaiserBeta = 8.6; //90dB
	//const double kaiserBeta = 7.86; //80dB
	const double kaiserBeta = 6.2; //65dB
	int mode = 1;
	if(mode) {
		double cutoff = 0.982/decimRatio;
		size_t tapsPerPhase = 24*decimRatio;  // 85% output BW, ~65dB stopband attn
		linearCoeffs = generate_polyphase_coeffs(m_num_phases, tapsPerPhase, cutoff/2, scale, windowType, kaiserBeta);
		m_output_bit_shift = 15;
	} else {
		double cutoff = 0.8/decimRatio;
		size_t tapsPerPhase = 12*decimRatio; // 70% outputBW, ~80dB stopband attn
		linearCoeffs = generate_polyphase_coeffs(m_num_phases, tapsPerPhase, cutoff/2, scale, windowType, kaiserBeta);
		m_output_bit_shift = 15;
	}
	m_rounding_compensation = (1 << (m_output_bit_shift - 1));

	if(linearCoeffs.size() % m_num_phases != 0) {
		throw std::invalid_argument("PolyDecimator: generated coefficients are not a multiple of the phase count");
	}

	m_taps_per_phase = linearCoeffs.size() / m_num_phases;

	//Organize phases to vector of vector
	std::vector<std::vector<int16_t>> sub_filters;
	sub_filters.resize(m_num_phases, std::vector<int16_t>(m_taps_per_phase));
	for(size_t i = 0; i < linearCoeffs.size(); ++i) {
		size_t phase = ~i & m_phase_mask;
		size_t tap = i >> m_phase_bits;
		sub_filters[phase][tap] = linearCoeffs[i];
	}
	
	//Organize phases to linear vector with power of 2 offset
	m_phase_slot_addr_shift = ceil_log2(m_taps_per_phase);
	int tapsPerPhaseP2 = 1 << m_phase_slot_addr_shift;
	m_filter.resize(m_num_phases*tapsPerPhaseP2);
	for(size_t i = 0; i < m_num_phases; ++i) {
		for(size_t j = 0; j < m_taps_per_phase; ++j) {
			// Store each phase oldest-to-newest for forward linear-buffer reads.
			m_filter[(i<<m_phase_slot_addr_shift)+j] = sub_filters[i][m_taps_per_phase - 1 - j];
		}
	}
	//std::cout << "m_filter=" << m_filter.size() << std::endl;

	
	// TODO(dsp): some strange stopband peaks?
	//f=dlmread('coeff.txt'); freqz(f/2^15); stem(f)
	//f=dlmread('coeff.txt'); f=f(1:256:end);freqz(f/2^15); stem(f)
	//save_int16_to_octave("coeff.txt", linearCoeffs.data(), linearCoeffs.size());

	const size_t history_len = m_taps_per_phase > 0 ? m_taps_per_phase - 1 : 0;
	const size_t chunk_buffer_size = history_len + kChunkSamples;
	m_chunk_buffer_i.assign(chunk_buffer_size, 0);
	m_chunk_buffer_q.assign(chunk_buffer_size, 0);
}

// For fast fine-tuning without filter update
void PolyDecimator::tune_decimation_ratio(uint32_t decimationRatio_q28)
{
	if(decimationRatio_q28 > 0xf0000000 || decimationRatio_q28 < 0x10000000) {
		throw std::invalid_argument("PolyDecimator::tune_decimation_ratio: decimationRatio_q28 invalid");
	}
	m_decim_ratio_q28 = decimationRatio_q28;
}

std::vector<int16_t> PolyDecimator::generate_polyphase_coeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio, double scale,
	WindowType windowType, double kaiserBeta) {
	if(windowType == WindowType::Kaiser && (!std::isfinite(kaiserBeta) || kaiserBeta < 0.0)) {
		throw std::invalid_argument("PolyDecimator::generate_polyphase_coeffs: kaiserBeta invalid");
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
	std::vector<int16_t> linearCoeffs(numTaps, 0);
	for(size_t i = 0; i < numTaps; ++i) {
		linearCoeffs[i] = round(protoCoeffs[i] * normFactor);
	}

	return linearCoeffs;
}

size_t PolyDecimator::process_block(int16_t* __restrict iq_in, size_t n, int16_t* __restrict iq_out)
{
	if(n == 0) {
		return 0;
	}

	size_t oidx = 0;
	const size_t phase_bits = m_phase_bits;
	const size_t phase_mask = m_phase_mask;
	const size_t phase_slot_addr_shift = m_phase_slot_addr_shift;
	const size_t output_bit_shift = m_output_bit_shift;
	const int16_t rounding_compensation = m_rounding_compensation;
	const size_t taps_per_phase = m_taps_per_phase;
	const size_t history_len = taps_per_phase > 0 ? taps_per_phase - 1 : 0;
	const uint32_t decim_ratio_q28 = m_decim_ratio_q28;
	uint32_t inputphase_acc_q28 = m_inputphase_acc_q28;

	int16_t* __restrict chunk_i = m_chunk_buffer_i.data();
	int16_t* __restrict chunk_q = m_chunk_buffer_q.data();
	const int16_t* __restrict filter = m_filter.data();

	size_t input_offset = 0;
	while(input_offset < n) {
		
		// Deinterleave i and q in chunks to history buffer
		const size_t chunk_len = std::min(kChunkSamples, n - input_offset);
		const int16_t* const __restrict in = iq_in + (input_offset << 1);
		int16_t* const __restrict dst_i = chunk_i + history_len;
		int16_t* const __restrict dst_q = chunk_q + history_len;

		for(size_t j = 0; j < chunk_len; ++j) {
			const size_t in_idx = j << 1;
			dst_i[j] = in[in_idx];
			dst_q[j] = in[in_idx + 1];
		}

		for(size_t j = 0; j < chunk_len; ++j) {
			inputphase_acc_q28 += 0x10000000; //Add 1 sample to phase

			if(inputphase_acc_q28 >= decim_ratio_q28) {
				inputphase_acc_q28 -= decim_ratio_q28;

				const size_t phase_select =
					static_cast<size_t>(inputphase_acc_q28 >> (28 - phase_bits)) & phase_mask;
				const int16_t* const __restrict filter_taps =
					&filter[phase_select << phase_slot_addr_shift];
				const int16_t* const __restrict sample_i = chunk_i + j;
				const int16_t* const __restrict sample_q = chunk_q + j;

				int32_t acc_i = 0;
				int32_t acc_q = 0;
				for(size_t t = 0; t < taps_per_phase; ++t) {
					const int16_t coeff = filter_taps[t];
					acc_i += static_cast<int32_t>(sample_i[t]) * coeff;
					acc_q += static_cast<int32_t>(sample_q[t]) * coeff;
				}
				acc_i = (acc_i + rounding_compensation) >> output_bit_shift;
				acc_q = (acc_q + rounding_compensation) >> output_bit_shift;

				//Accumulator cannot overflow, and the output cannot wrap for tones thanks to the headroom in the scale
				iq_out[oidx*2]   = static_cast<int16_t>(acc_i);
				iq_out[oidx*2+1] = static_cast<int16_t>(acc_q);
				oidx++;
			}
		}

		if(history_len > 0) {
			// Move the last history_len samples at the front for the next chunk.
			std::memmove(chunk_i, chunk_i + chunk_len, history_len * sizeof(int16_t));
			std::memmove(chunk_q, chunk_q + chunk_len, history_len * sizeof(int16_t));
		}
		input_offset += chunk_len;
	}

	m_inputphase_acc_q28 = inputphase_acc_q28;
	return oidx;
}

}