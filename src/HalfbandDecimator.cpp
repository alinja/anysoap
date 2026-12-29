#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>
#include <cstring>

#include <anysoap/HalfbandDecimator.hpp>


// BW 25%, attn 85dB
//f=remez(22, [0 0.25 0.75 1], [1 1 0 0]); c=f(12); f(2:2:end)=0; f(12)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 25%, attn 70dB
//f=remez(14, [0 0.25 0.75 1], [1 1 0 0]); c=f(8); f(2:2:end)=0; f(8)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 25%, attn 40dB
//f=remez(6, [0 0.25 1-0.25 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

// BW 12.5% 1/8, attn 85dB
//f=remez(14, [0 0.1 1-0.10 1], [1 1 0 0]); c=f(8); f(2:2:end)=0; f(8)=c; f=int16(f*2^15); f(8)=16384;freqz(double(f)/2^15); f
// BW 12.5% 1/8, attn 70dB
//f=remez(14, [0 0.125 1-0.125 1], [1 1 0 0]); c=f(8); f(2:2:end)=0; f(8)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 12.5% 1/8, attn 65dB
//f=remez(6, [0 0.125 1-0.125 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

// BW 8.3% 1/12, attn 80dB
//f=remez(6, [0 1/12 1-1/12 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); f(4)=16385;freqz(double(f)/2^15); f

// INPUT_BW_DIV_16_ATT80: BW 6.25%, attn 80dB
//f=[1/4 1 1/2+1 1 1/4 ]/2*16330; freqz(double(f)/2^15); f
// INPUT_BW_DIV_16: BW 6.25% , attn 85dB
//f=remez(6, [0 1/16 1-1/16 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); f(4)=16385;freqz(double(f)/2^15); f
// INPUT_BW_DIV_16: BW 6.25% , attn 45dB
//f= [0.505 1 0.505]/2; f=int16(f*2^15);freqz(double(f)/2^15); f

// INPUT_BW_DIV_32: attn 55dB
// f=[0.501 1 0.501]/2; f=int16(f*2^15);freqz(double(f)/2^15); f

// INPUT_BW_DIV_32: attn 99dB (7-tap design used by RxThread, measured >107 dB)

// INPUT_BW_DIV_64, attn 70dB
//f= [0.5003 1 0.5003]/2; f=int16(f*2^15);freqz(double(f)/2^15); f

namespace anysoap {

namespace {
constexpr size_t kChunkSamples = 1024;
}

static size_t ceil_exp2(size_t val) {
	size_t p = 1;
	while(p < val) {
		p <<= 1;
	}
	return p;
}


HalfbandDecimator::HalfbandDecimator(HbMode mode)
{
	m_output_bit_shift = 15;
	m_ring_wridx = 0;
	m_prev_i1 = 0;
	m_prev_i2 = 0;
	m_prev_q1 = 0;
	m_prev_q2 = 0;
	set_mode(mode);
}

// The coefficients below are the designs above scaled down by 0.1-0.2% and re-tuned by hand, so that the peak gain
// of every stage is below 0.9995 (-0.004 dB) at any frequency. Nothing saturates, so a full-scale tone would
// otherwise wrap on the ripple peaks. Keep the peak gain (and the alias rejection of the 3-tap ones, which
// depends on center - 2*side) when retuning, see Filter_Rx_Clipping_* tests.
void HalfbandDecimator::set_mode(HbMode mode)
{
	switch(mode) {
	case HbMode::InFsDiv64_Att70dB:
		m_filter = {16367, 8188};
		m_mode = 3;
		m_taps = 3;
		break;
	case HbMode::InFsDiv32_Att55dB: // faster 3-tap alternative for direct use
		m_filter = {16356, 8198};
		m_mode = 3;
		m_taps = 3;
		break;
	case HbMode::InFsDiv32_Att99dB: // really >107 dB
		m_filter = {16382, 9222, 0,  -1031};
		m_mode = 7;
		m_taps = 7;
		break;
	case HbMode::InFsDiv16_Att85dB:
		m_filter = {16375, 9240, 0,  -1053};
		m_mode = 7;
		m_taps = 7;
		break;
	case HbMode::InFsDiv8_Att65dB:
		m_filter = {16363, 9321, 0,  -1149};
		m_mode = 7;
		m_taps = 7;
		break;
	case HbMode::InFsDiv4_Att70dB:
		m_filter = {16371, 9998, 0,  -2367, 0, 673, 0, -122};
		m_mode = 15;
		m_taps = 15;
		break;
	default:
		m_filter = {16363, 9321, 0,  -1149};
		m_mode = 7;
		m_taps = 7;
	}
	
	size_t requiredElements = ceil_exp2(m_taps*2);
	m_ring_buffer_i.resize(requiredElements*2, 0);
	m_ring_buffer_q.resize(requiredElements*2, 0);

	m_ring_mask = requiredElements - 1;

	const size_t history_len = m_taps - 1;
	const size_t chunk_buffer_size = history_len + kChunkSamples;
	m_chunk_buffer_i.resize(chunk_buffer_size, 0);
	m_chunk_buffer_q.resize(chunk_buffer_size, 0);
}


size_t HalfbandDecimator::process_block(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	switch(m_mode) {
	case 3:
		return process_block_3tapur(iq_in, n, iq_out);
	case 7:
		return process_block_7tap(iq_in, n, iq_out);
	case 15:
		return process_block_15tap(iq_in, n, iq_out);
	default:
		return process_block_fir(iq_in, n, iq_out);
	}
}


size_t HalfbandDecimator::process_block_fir(int16_t* iq_in, size_t n, int16_t* iq_out) 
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

size_t HalfbandDecimator::process_block_3tap(int16_t* iq_in, size_t n, int16_t* iq_out) 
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
			
			int32_t sI = 0;
			int32_t sQ = 0;

			sI =  m_ring_buffer_i [(m_ring_wridx + 1)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 1)];
			acc_i += static_cast<int32_t>(sI) * filt[0];
			acc_q += static_cast<int32_t>(sQ) * filt[0];
			sI =  m_ring_buffer_i [(m_ring_wridx + 0)];
			sQ =  m_ring_buffer_q[(m_ring_wridx + 0)];
			sI += m_ring_buffer_i [(m_ring_wridx + 2)];
			sQ += m_ring_buffer_q[(m_ring_wridx + 2)];
			acc_i += static_cast<int32_t>(sI) * filt[1];
			acc_q += static_cast<int32_t>(sQ) * filt[1];

			acc_i = (acc_i + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;
			acc_q = (acc_q + (1 << (m_output_bit_shift - 1))) >> m_output_bit_shift;

			iq_out[oidx*2]     = acc_i;
			iq_out[oidx*2 + 1] = acc_q;
			oidx += 1;
		}
	}

	return oidx;
}

//unrolled loop
size_t HalfbandDecimator::process_block_3tapur(int16_t* iq_in, size_t n, int16_t* iq_out)
{
	const int16_t* const filt = m_filter.data();
	const int32_t center = filt[0];
	const int32_t side = filt[1];
	const int shift = m_output_bit_shift;
	const int32_t round = 1 << (shift - 1);

	int16_t prev_i1 = m_prev_i1;
	int16_t prev_i2 = m_prev_i2;
	int16_t prev_q1 = m_prev_q1;
	int16_t prev_q2 = m_prev_q2;

	size_t oidx = 0;
	size_t i = 0;

	// If starting in the output-on-first-sample phase, process that sample so the
	// remaining pairs always produce one output on the second sample.
	if((m_ring_wridx & 0x01) != 0 && n > 0) {
		const int16_t sample_i = iq_in[0];
		const int16_t sample_q = iq_in[1];

		int32_t acc_i = static_cast<int32_t>(prev_i1) * center;
		int32_t acc_q = static_cast<int32_t>(prev_q1) * center;
		acc_i += (static_cast<int32_t>(sample_i) + prev_i2) * side;
		acc_q += (static_cast<int32_t>(sample_q) + prev_q2) * side;

		acc_i = (acc_i + round) >> shift;
		acc_q = (acc_q + round) >> shift;

		iq_out[oidx*2]     = acc_i;
		iq_out[oidx*2 + 1] = acc_q;
		oidx += 1;

		prev_i2 = prev_i1;
		prev_i1 = sample_i;
		prev_q2 = prev_q1;
		prev_q1 = sample_q;
		i = 1;
	}

	// One output per pair: the first sample only updates the delay line.
	for(; i + 1 < n; i += 2) {
		const int16_t sample0_i = iq_in[i << 1];
		const int16_t sample0_q = iq_in[(i << 1) + 1];
		const int16_t sample1_i = iq_in[(i + 1) << 1];
		const int16_t sample1_q = iq_in[((i + 1) << 1) + 1];

		int32_t acc_i = static_cast<int32_t>(sample0_i) * center;
		int32_t acc_q = static_cast<int32_t>(sample0_q) * center;
		acc_i += (static_cast<int32_t>(sample1_i) + prev_i1) * side;
		acc_q += (static_cast<int32_t>(sample1_q) + prev_q1) * side;

		acc_i = (acc_i + round) >> shift;
		acc_q = (acc_q + round) >> shift;

		iq_out[oidx*2]     = acc_i;
		iq_out[oidx*2 + 1] = acc_q;
		oidx += 1;

		prev_i2 = sample0_i;
		prev_i1 = sample1_i;
		prev_q2 = sample0_q;
		prev_q1 = sample1_q;
	}

	// A single trailing sample only updates the delay line.
	if(i < n) {
		prev_i2 = prev_i1;
		prev_i1 = iq_in[i << 1];
		prev_q2 = prev_q1;
		prev_q1 = iq_in[(i << 1) + 1];
	}

	m_prev_i1 = prev_i1;
	m_prev_i2 = prev_i2;
	m_prev_q1 = prev_q1;
	m_prev_q2 = prev_q2;
	m_ring_wridx += n;

	return oidx;
}

size_t HalfbandDecimator::process_block_7tap(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	if(n == 0) {
		return 0;
	}

	const size_t history_len = m_taps - 1;
	const int16_t* const filt = m_filter.data();
	const int32_t f0 = filt[0];
	const int32_t f1 = filt[1];
	const int32_t f3 = filt[3];
	const int shift = m_output_bit_shift;
	const int32_t round = 1 << (shift - 1);

	int16_t* const chunk_i = m_chunk_buffer_i.data();
	int16_t* const chunk_q = m_chunk_buffer_q.data();

	size_t oidx = 0;
	size_t input_offset = 0;
	bool emit = (m_ring_wridx & 0x01) != 0;

	while(input_offset < n) {
		const size_t chunk_len = std::min(kChunkSamples, n - input_offset);
		const int16_t* const in = iq_in + (input_offset << 1);
		int16_t* const dst_i = chunk_i + history_len;
		int16_t* const dst_q = chunk_q + history_len;

		for(size_t j = 0; j < chunk_len; ++j) {
			const size_t in_idx = j << 1;
			dst_i[j] = in[in_idx];
			dst_q[j] = in[in_idx + 1];
		}

		for(size_t j = 0; j < chunk_len; ++j) {
			if(emit) {
				const int16_t* const v = chunk_i + j;
				const int16_t* const u = chunk_q + j;

				int32_t acc_i = static_cast<int32_t>(v[3]) * f0;
				int32_t acc_q = static_cast<int32_t>(u[3]) * f0;
				acc_i += (static_cast<int32_t>(v[2]) + v[4]) * f1;
				acc_q += (static_cast<int32_t>(u[2]) + u[4]) * f1;
				acc_i += (static_cast<int32_t>(v[0]) + v[6]) * f3;
				acc_q += (static_cast<int32_t>(u[0]) + u[6]) * f3;

				acc_i = (acc_i + round) >> shift;
				acc_q = (acc_q + round) >> shift;

				iq_out[oidx*2]     = acc_i;
				iq_out[oidx*2 + 1] = acc_q;
				oidx += 1;
			}
			emit = !emit;
		}

		std::memmove(chunk_i, chunk_i + chunk_len, history_len * sizeof(int16_t));
		std::memmove(chunk_q, chunk_q + chunk_len, history_len * sizeof(int16_t));
		input_offset += chunk_len;
	}

	const size_t mask = m_ring_mask >> 1;
	m_ring_wridx = (m_ring_wridx - n) & mask;

	return oidx;
}

size_t HalfbandDecimator::process_block_15tap(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	if(n == 0) {
		return 0;
	}

	const size_t history_len = m_taps - 1;
	const int16_t* const filt = m_filter.data();
	const int32_t f0 = filt[0];
	const int32_t f1 = filt[1];
	const int32_t f3 = filt[3];
	const int32_t f5 = filt[5];
	const int32_t f7 = filt[7];
	const int shift = m_output_bit_shift;
	const int32_t round = 1 << (shift - 1);

	int16_t* const chunk_i = m_chunk_buffer_i.data();
	int16_t* const chunk_q = m_chunk_buffer_q.data();

	size_t oidx = 0;
	size_t input_offset = 0;
	bool emit = (m_ring_wridx & 0x01) != 0;

	while(input_offset < n) {
		const size_t chunk_len = std::min(kChunkSamples, n - input_offset);
		const int16_t* const in = iq_in + (input_offset << 1);
		int16_t* const dst_i = chunk_i + history_len;
		int16_t* const dst_q = chunk_q + history_len;

		for(size_t j = 0; j < chunk_len; ++j) {
			const size_t in_idx = j << 1;
			dst_i[j] = in[in_idx];
			dst_q[j] = in[in_idx + 1];
		}

		for(size_t j = 0; j < chunk_len; ++j) {
			if(emit) {
				const int16_t* const v = chunk_i + j;
				const int16_t* const u = chunk_q + j;

				int32_t acc_i = static_cast<int32_t>(v[7]) * f0;
				int32_t acc_q = static_cast<int32_t>(u[7]) * f0;
				acc_i += (static_cast<int32_t>(v[6]) + v[8]) * f1;
				acc_q += (static_cast<int32_t>(u[6]) + u[8]) * f1;
				acc_i += (static_cast<int32_t>(v[4]) + v[10]) * f3;
				acc_q += (static_cast<int32_t>(u[4]) + u[10]) * f3;
				acc_i += (static_cast<int32_t>(v[2]) + v[12]) * f5;
				acc_q += (static_cast<int32_t>(u[2]) + u[12]) * f5;
				acc_i += (static_cast<int32_t>(v[0]) + v[14]) * f7;
				acc_q += (static_cast<int32_t>(u[0]) + u[14]) * f7;

				acc_i = (acc_i + round) >> shift;
				acc_q = (acc_q + round) >> shift;

				iq_out[oidx*2]     = acc_i;
				iq_out[oidx*2 + 1] = acc_q;
				oidx += 1;
			}
			emit = !emit;
		}

		std::memmove(chunk_i, chunk_i + chunk_len, history_len * sizeof(int16_t));
		std::memmove(chunk_q, chunk_q + chunk_len, history_len * sizeof(int16_t));
		input_offset += chunk_len;
	}

	const size_t mask = m_ring_mask >> 1;
	m_ring_wridx = (m_ring_wridx - n) & mask;

	return oidx;
}

}