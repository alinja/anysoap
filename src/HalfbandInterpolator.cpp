#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include <anysoap/HalfbandInterpolator.hpp>


namespace anysoap {

static size_t ceil_exp2(size_t val) {
	size_t p = 1;
	while(p < val) {
		p <<= 1;
	}
	return p;
}


HalfbandInterpolator::HalfbandInterpolator()
{
	m_output_bit_shift = 15;
	m_ring_wridx = 0;
	m_prev_i1 = 0;
	m_prev_i2 = 0;
	m_prev_i3 = 0;
	m_prev_q1 = 0;
	m_prev_q2 = 0;
	m_prev_q3 = 0;
	set_mode(HbModeI::OutFsDiv64_Att70dB);
}

void HalfbandInterpolator::set_mode(HbModeI mode)
{
	m_output_bit_shift = 15;
	switch(mode) {
	case HbModeI::OutFsDiv64_Att70dB:
	default:
		// Same retuned non-clipping coefficients as HalfbandDecimator::InFsDiv64_Att70dB.
		// For interpolation the output shift is one bit less, giving near-unity gain.
		m_filter = {16366, 8188};
		m_mode = 3;
		m_taps = 3;
		m_output_bit_shift = 14;
		break;
	case HbModeI::OutFsDiv16_Att85dB:
		// Same retuned non-clipping coefficients as HalfbandDecimator::InFsDiv16_Att85dB.
		// For interpolation the output shift is one bit less, giving near-unity gain.
		m_filter = {16375, 9240, 0, -1053};
		m_mode = 7;
		m_taps = 7;
		m_output_bit_shift = 14;
		break;
	/*case HbModeI::OutFsDiv32_Att55dB:
		m_filter = {16384, 8208};
		m_mode = 3;
		m_taps = 3;
		break;
	case HbModeI::OutFsDiv8_Att65dB:
		m_filter = {16384, 9333, 0,  -1151};
		m_mode = 7;
		m_taps = 7;
		break;
	case HbModeI::OutFsDiv4_Att70dB:
		m_filter = {16384, 10006, 0,  -2370, 0, 674, 0, -122};
		m_mode = 15;
		m_taps = 15;
		break;*/
	}
	
	size_t requiredElements = ceil_exp2(m_taps*2);
	m_ring_buffer_i.resize(requiredElements*2, 0);
	m_ring_buffer_q.resize(requiredElements*2, 0);

	m_ring_mask = requiredElements - 1;
}


size_t HalfbandInterpolator::process_block(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	switch(m_mode) {
	case 3:
		return process_block_3tapr(iq_in, n, iq_out);
	case 7:
		return process_block_7tapr(iq_in, n, iq_out);
	case 15:
		return process_block_15tap(iq_in, n, iq_out);
	default:
		return process_block_fir(iq_in, n, iq_out);
	}
}


size_t HalfbandInterpolator::process_block_fir(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	const size_t mask = m_ring_mask >> 1;
	const int16_t* const filt = m_filter.data();

	for(size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];
		m_ring_wridx = (m_ring_wridx - 1) & mask;
		m_ring_buffer_i[m_ring_wridx] = sample_i;
		m_ring_buffer_q[m_ring_wridx] = sample_q;
		m_ring_buffer_i[(mask+1) + m_ring_wridx] = sample_i;
		m_ring_buffer_q[(mask+1) + m_ring_wridx] = sample_q;

		if((m_ring_wridx & 0x01) == 0) {
			int32_t acc_i = 0;
			int32_t acc_q = 0;
			for(size_t t = 0; t < m_taps; ++t) {
				int16_t coeff = filt[t];
				size_t idx = (m_ring_wridx + t);
				acc_i += static_cast<int32_t>(m_ring_buffer_i[idx]) * coeff;
				acc_q += static_cast<int32_t>(m_ring_buffer_q[idx]) * coeff;
			}

			acc_i = (acc_i + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;
			acc_q = (acc_q + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;

			iq_out[oidx]     = acc_i;
			iq_out[oidx + 1] = acc_q;
			oidx += 2;
		}
	}

	return (oidx)/2;
}

size_t HalfbandInterpolator::process_block_3tapr(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	const int16_t* const filt = m_filter.data();
	const int shift = m_output_bit_shift;

	// Keep the delay line in local registers; save it for the next block at the end.
	int16_t prev_i = m_prev_i1;
	int16_t prev_q = m_prev_q1;

	for(size_t i = 0; i < n; ++i) {
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];

		// 3-tap halfband: side taps at even outputs, center tap at odd outputs.
		{
			int32_t sI = static_cast<int32_t>(sample_i) + prev_i;
			int32_t sQ = static_cast<int32_t>(sample_q) + prev_q;
			int32_t acc_i = sI * filt[1];
			int32_t acc_q = sQ * filt[1];

			acc_i = (acc_i + (1 << (shift - 1))) >> shift;
			acc_q = (acc_q + (1 << (shift - 1))) >> shift;

			iq_out[oidx*2]     = acc_i;
			iq_out[oidx*2 + 1] = acc_q;
			oidx += 1;
		}
		{
			int32_t acc_i = static_cast<int32_t>(sample_i) * filt[0];
			int32_t acc_q = static_cast<int32_t>(sample_q) * filt[0];

			acc_i = (acc_i + (1 << (shift - 1))) >> shift;
			acc_q = (acc_q + (1 << (shift - 1))) >> shift;

			iq_out[oidx*2]     = acc_i;
			iq_out[oidx*2 + 1] = acc_q;
			oidx += 1;
		}

		prev_i = sample_i;
		prev_q = sample_q;
	}

	m_prev_i1 = prev_i;
	m_prev_q1 = prev_q;

	return oidx;
}

size_t HalfbandInterpolator::process_block_7tapr(int16_t* iq_in, size_t n, int16_t* iq_out)
{
	const int16_t* const filt = m_filter.data();
	const int shift = m_output_bit_shift;
	const int32_t round = 1 << (shift - 1);
	const int32_t center = filt[0];
	const int32_t inner = filt[1];
	const int32_t outer = filt[3];

	// Keep the delay line in local registers; save it for the next block at the end.
	int16_t prev_i1 = m_prev_i1;
	int16_t prev_i2 = m_prev_i2;
	int16_t prev_i3 = m_prev_i3;
	int16_t prev_q1 = m_prev_q1;
	int16_t prev_q2 = m_prev_q2;
	int16_t prev_q3 = m_prev_q3;

	for(size_t i = 0; i < n; ++i) {
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];

		// 7-tap halfband [outer, 0, inner, center, inner, 0, outer]:
		// symmetric taps at even outputs, center tap at odd outputs.
		int32_t acc_i = (static_cast<int32_t>(sample_i) + prev_i3) * outer
			+ (static_cast<int32_t>(prev_i1) + prev_i2) * inner;
		int32_t acc_q = (static_cast<int32_t>(sample_q) + prev_q3) * outer
			+ (static_cast<int32_t>(prev_q1) + prev_q2) * inner;
		iq_out[i << 2]       = (acc_i + round) >> shift;
		iq_out[(i << 2) + 1] = (acc_q + round) >> shift;

		acc_i = static_cast<int32_t>(prev_i1) * center;
		acc_q = static_cast<int32_t>(prev_q1) * center;
		iq_out[(i << 2) + 2] = (acc_i + round) >> shift;
		iq_out[(i << 2) + 3] = (acc_q + round) >> shift;

		prev_i3 = prev_i2;
		prev_i2 = prev_i1;
		prev_i1 = sample_i;
		prev_q3 = prev_q2;
		prev_q2 = prev_q1;
		prev_q1 = sample_q;
	}

	m_prev_i1 = prev_i1;
	m_prev_i2 = prev_i2;
	m_prev_i3 = prev_i3;
	m_prev_q1 = prev_q1;
	m_prev_q2 = prev_q2;
	m_prev_q3 = prev_q3;

	return n * 2;
}

size_t HalfbandInterpolator::process_block_7tap(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	const size_t mask = m_ring_mask >> 1;
	const int16_t* const filt = m_filter.data();

	for(size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];
		m_ring_wridx = (m_ring_wridx - 1) & mask;
		m_ring_buffer_i [m_ring_wridx] = sample_i;
		m_ring_buffer_q[m_ring_wridx] = sample_q;
		m_ring_buffer_i [(mask+1) + m_ring_wridx] = sample_i;
		m_ring_buffer_q[(mask+1) + m_ring_wridx] = sample_q;

		if((m_ring_wridx & 0x01) == 0) {
			int32_t acc_i = 0;
			int32_t acc_q = 0;
			
			//7tap=3mul
			int32_t sI = 0;
			int32_t sQ = 0;

			sI =  m_ring_buffer_i [(m_ring_wridx + 3)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 3)];
			acc_i += static_cast<int32_t>(sI) * filt[0];
			acc_q += static_cast<int32_t>(sQ) * filt[0];
			sI =  m_ring_buffer_i [(m_ring_wridx + 2)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 2)];
			sI += m_ring_buffer_i [(m_ring_wridx + 4)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 4)];
			acc_i += static_cast<int32_t>(sI) * filt[1];
			acc_q += static_cast<int32_t>(sQ) * filt[1];
			sI =  m_ring_buffer_i [(m_ring_wridx + 6)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 6)];
			sI += m_ring_buffer_i [(m_ring_wridx + 0)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 0)];
			acc_i += static_cast<int32_t>(sI) * filt[3];
			acc_q += static_cast<int32_t>(sQ) * filt[3];

			acc_i = (acc_i + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;
			acc_q = (acc_q + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;

			iq_out[oidx*2]     = acc_i;
			iq_out[oidx*2 + 1] = acc_q;
			oidx += 1;
		}
	}

	return oidx;
}

size_t HalfbandInterpolator::process_block_15tap(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	const size_t mask = m_ring_mask >> 1;
	const int16_t* const filt = m_filter.data();

	for(size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];
		m_ring_wridx = (m_ring_wridx - 1) & mask;
		m_ring_buffer_i [m_ring_wridx] = sample_i;
		m_ring_buffer_q[m_ring_wridx] = sample_q;
		m_ring_buffer_i [(mask+1) + m_ring_wridx] = sample_i;
		m_ring_buffer_q[(mask+1) + m_ring_wridx] = sample_q;

		if((m_ring_wridx & 0x01) == 0) {
			int32_t acc_i = 0;
			int32_t acc_q = 0;

			//15tap=5mul
			int32_t sI = 0;
			int32_t sQ = 0;
			sI =  m_ring_buffer_i [(m_ring_wridx + 7)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 7)];
			acc_i += static_cast<int32_t>(sI) * filt[0];
			acc_q += static_cast<int32_t>(sQ) * filt[0];
			sI =  m_ring_buffer_i [(m_ring_wridx + 8)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 8)];
			sI += m_ring_buffer_i [(m_ring_wridx + 6)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 6)];
			acc_i += static_cast<int32_t>(sI) * filt[1];
			acc_q += static_cast<int32_t>(sQ) * filt[1];
			sI =  m_ring_buffer_i [(m_ring_wridx + 10)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 10)];
			sI += m_ring_buffer_i [(m_ring_wridx + 4)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 4)];
			acc_i += static_cast<int32_t>(sI) * filt[3];
			acc_q += static_cast<int32_t>(sQ) * filt[3];
			sI =  m_ring_buffer_i [(m_ring_wridx + 12)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 12)];
			sI += m_ring_buffer_i [(m_ring_wridx + 2)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 2)];
			acc_i += static_cast<int32_t>(sI) * filt[5];
			acc_q += static_cast<int32_t>(sQ) * filt[5];
			sI =  m_ring_buffer_i [(m_ring_wridx + 14)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 14)];
			sI += m_ring_buffer_i [(m_ring_wridx + 0)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 0)];
			acc_i += static_cast<int32_t>(sI) * filt[7];
			acc_q += static_cast<int32_t>(sQ) * filt[7];

			acc_i = (acc_i + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;
			acc_q = (acc_q + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;

			iq_out[oidx*2]     = acc_i;
			iq_out[oidx*2 + 1] = acc_q;
			oidx += 1;
		}
	}

	return oidx;
}

}