#ifndef ANYSOAP_FM_RADIO_MPX_DECODER_HPP
#define ANYSOAP_FM_RADIO_MPX_DECODER_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// FM radio stereo and pre-emphasis decoder
//

class FmRadioMpxDecoder {
public:
	FmRadioMpxDecoder();

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

private:
	int16_t m_prev_i;
	int16_t m_prev_out_i;
	int16_t m_prev_q;
};

#endif // ANYSOAP_FM_RADIO_MPX_DECODER_HPP
