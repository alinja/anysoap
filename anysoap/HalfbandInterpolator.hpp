#ifndef ANYSOAP_HALFBAND_INTERPOLATOR_HPP
#define ANYSOAP_HALFBAND_INTERPOLATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

typedef enum {
	HB_INPUT_BW_DIV_64_ATTN70,
	HB_INPUT_BW_DIV_32_ATTN60,
	HB_INPUT_BW_DIV_16_ATTN90,
	HB_INPUT_BW_DIV_8_ATTN65,
	HB_INPUT_BW_DIV_4_ATTN70
} hbMode;

class HalfbandInterpolator {
public:
	HalfbandInterpolator();
	//void SetMode(int mode);
	void SetMode(hbMode mode);

	size_t processBlock(int16_t* d_in, size_t n, int16_t* d_out);

	size_t processBlockFir(int16_t* d_in, size_t n, int16_t* d_out);
	size_t processBlock3Tap(int16_t* d_in, size_t n, int16_t* d_out);
	size_t processBlock3Tapb(int16_t* d_in, size_t n, int16_t* d_out);
	size_t processBlock7Tap(int16_t* d_in, size_t n, int16_t* d_out);
	size_t processBlock15Tap(int16_t* d_in, size_t n, int16_t* d_out);

private:
	size_t m_taps;
	int m_mode;
	int m_output_bit_shift;

	std::vector<int16_t> m_filter;

	std::vector<int16_t> m_ring_buffer_i;
	std::vector<int16_t> m_ring_buffer_q;
	size_t m_ring_mask;
	size_t m_ring_wridx;
	int16_t m_prev_i1;
	int16_t m_prev_i2;
	int16_t m_prev_q1;
	int16_t m_prev_q2;
};
}
#endif // ANYSOAP_HALFBAND_INTERPOLATOR_HPP
