#ifndef ANYSOAP_HALFBAND_INTERPOLATOR_HPP
#define ANYSOAP_HALFBAND_INTERPOLATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

// The interpolator runs at its output rate Fs_out. OutFsDivN is a two-sided usable
// bandwidth of Fs_out/N, so the passband edge is +-Fs_out/(2N).
enum class HbModeI {
	OutFsDiv64_Att70dB,
/*	OutFsDiv32_Att55dB,*/
	OutFsDiv16_Att85dB,
/*	OutFsDiv8_Att65dB,
	OutFsDiv4_Att70dB*/
};

class HalfbandInterpolator {
public:
	HalfbandInterpolator();
	void set_mode(HbModeI mode);

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

	size_t process_block_fir(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_3tapr(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_7tapr(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_7tap(int16_t* iq_in, size_t n, int16_t* iq_out); //TODO, currently nonsense
	size_t process_block_15tap(int16_t* iq_in, size_t n, int16_t* iq_out); //TODO, currently nonsense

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
	int16_t m_prev_i3;
	int16_t m_prev_q1;
	int16_t m_prev_q2;
	int16_t m_prev_q3;
};
}
#endif // ANYSOAP_HALFBAND_INTERPOLATOR_HPP
