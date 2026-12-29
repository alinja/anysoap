#ifndef ANYSOAP_HALFBAND_DECIMATOR_HPP
#define ANYSOAP_HALFBAND_DECIMATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

enum class HbMode {
	InFsDiv64_Att70dB,
	InFsDiv32_Att55dB,
	InFsDiv32_Att99dB,
	InFsDiv16_Att85dB,
	InFsDiv8_Att65dB,
	InFsDiv4_Att70dB
};

class HalfbandDecimator {
public:
	HalfbandDecimator(HbMode mode);
	//void set_mode(int mode);
	void set_mode(HbMode mode);

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

	size_t process_block_fir(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_3tap(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_3tapur(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_7tap(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_15tap(int16_t* iq_in, size_t n, int16_t* iq_out);

private:
	size_t m_taps;
	int m_mode;
	int m_output_bit_shift;

	std::vector<int16_t> m_filter;

	std::vector<int16_t> m_ring_buffer_i;
	std::vector<int16_t> m_ring_buffer_q;
	std::vector<int16_t> m_chunk_buffer_i;
	std::vector<int16_t> m_chunk_buffer_q;
	size_t m_ring_mask;
	size_t m_ring_wridx;
	int16_t m_prev_i1;
	int16_t m_prev_i2;
	int16_t m_prev_q1;
	int16_t m_prev_q2;
};
}
#endif // ANYSOAP_HALFBAND_DECIMATOR_HPP
