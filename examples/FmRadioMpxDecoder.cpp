#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include "FmRadioMpxDecoder.hpp"


FmRadioMpxDecoder::FmRadioMpxDecoder()
{
	m_prev_i = 0;
	m_prev_q = 0;
}

size_t FmRadioMpxDecoder::process_block(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;

	for(size_t i = 0; i < n; ++i) {
		int16_t sample_i = iq_in[i << 1];
		
		// TODO(fm): stereo pilot decode etc.
		
		//50us/3.2kHz de-emphasis at 48KHz audio sample rate
		//int16_t new_sample_i = sample_i;
		//int16_t new_sample_i = sample_i*0.172414 + m_prev_i*0.172414 + m_prev_out_i*0.655172;
		int16_t new_sample_i = (sample_i*5650 + m_prev_i*5650 + m_prev_out_i*21469) >> 15;
		
		m_prev_out_i = new_sample_i;
		m_prev_i = sample_i;

		iq_out[oidx*2]   = new_sample_i;
		iq_out[oidx*2+1] = new_sample_i;
		oidx += 1;
	}

	return oidx;
}

