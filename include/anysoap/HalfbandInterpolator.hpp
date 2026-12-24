#ifndef ANYSOAP_HALFBAND_INTERPOLATOR_HPP
#define ANYSOAP_HALFBAND_INTERPOLATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

enum class HbModeI {
	InFsDiv64_Att70dB,
	InFsDiv32_Att55dB,
	InFsDiv16_Att85dB,
	InFsDiv8_Att65dB,
	InFsDiv4_Att70dB
};

class HalfbandInterpolator {
public:
	HalfbandInterpolator();
	//void set_mode(int mode);
	void set_mode(HbModeI mode);

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

	size_t process_block_fir(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_3tap(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_3tapb(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_7tap(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_15tap(int16_t* iq_in, size_t n, int16_t* iq_out);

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
