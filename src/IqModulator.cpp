#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include <anysoap/IqModulator.hpp>

namespace anysoap {

IqModulator::IqModulator(double freq_normalized, int phase_bits)
{
	m_sincos_lut_bits = phase_bits;
	m_sincos_lut_mask = (1 << m_sincos_lut_bits) - 1;
	m_sincos_lut_shift = 32-m_sincos_lut_bits;
	m_sincos_lut = 0;
	init_sincos();
	
	// Positive freq_normalized advances the phase accumulator, shifting the spectrum up.
	// Cast via int64_t so negative shifts are well-defined (wrap modulo 2^32).
	m_frword = static_cast<uint32_t>(static_cast<int64_t>(freq_normalized * 0x100000000LL));
	m_phase_acc = 0;
}

IqModulator::~IqModulator()
{
	if(m_sincos_lut)
		delete[] m_sincos_lut;
}

size_t IqModulator::process_block(int16_t* iq_in, size_t n, int16_t* iq_out)
{
	size_t oidx = 0;
	const size_t shift = m_sincos_lut_shift;
	const size_t mask = m_sincos_lut_mask;
	const int32_t round_compensation = 0;//x8000;

	for(size_t i = 0; i < n; ++i) {
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];

		int16_t cos_value = m_sincos_lut[((m_phase_acc >> shift) & mask)*2];
		int16_t sin_value = m_sincos_lut[((m_phase_acc >> shift) & mask)*2 + 1];
		
		//float cos_value_f = m_sincos_lut_f[((m_phase_acc >> shift) & mask)*2];
		//float sin_value_f = m_sincos_lut_f[((m_phase_acc >> shift) & mask)*2 + 1];
		m_phase_acc += m_frword;

		//complex multiplication
		int32_t real_out = cos_value*sample_i - sin_value*sample_q + round_compensation;
		int32_t imag_out = cos_value*sample_q + sin_value*sample_i + round_compensation;
		
		iq_out[oidx*2]   = real_out >> 15;
		iq_out[oidx*2+1] = imag_out >> 15;

		/*//complex multiplication
		float real_out = cos_value_f*sample_i - sin_value_f*sample_q + round_compensation;
		float imag_out = cos_value_f*sample_q + sin_value_f*sample_i + round_compensation;
		
		iq_out[oidx*2]   = real_out;
		iq_out[oidx*2+1] = imag_out;*/
		oidx += 1;
	}

	return oidx;
}

void IqModulator::init_sincos()
{
	if(m_sincos_lut)
		return;

	size_t size = m_sincos_lut_mask+1;
	
	m_sincos_lut = new int16_t[size*2];
	//m_sincos_lut_f = new float[size*2];
	
	for(size_t i=0; i<size; i++) {
		double phase = i*2*M_PI/size;
		double ampl = 32766.0;
		m_sincos_lut[i*2]   = std::round(std::cos(phase) * ampl);
		m_sincos_lut[i*2+1] = std::round(std::sin(phase) * ampl);
		//m_sincos_lut_f[i*2]   = std::cos(phase);
		//m_sincos_lut_f[i*2+1] = std::sin(phase);
		//std::cout << "Cos " << m_sincos_lut[i*2] << " sin " << m_sincos_lut[i*2+1] << std::endl;
	}
}

}
