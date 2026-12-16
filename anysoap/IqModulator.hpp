#ifndef ANYSOAP_IQ_MODULATOR_HPP
#define ANYSOAP_IQ_MODULATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// IqModulator
//
// Rotates input spectrum by a fixed amount, specified as frequency value divided by sampling rate.
// Positive values shift the spectrum up in frequency (multiply by e^{+j2*pi*f*n}).
//

namespace anysoap {

class IqModulator {
public:
	IqModulator(double freq_normalized, int phase_bits = 12);
	~IqModulator();

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

private:
	void init_sincos();
	size_t m_sincos_lut_bits;
	size_t m_sincos_lut_mask;
	size_t m_sincos_lut_shift;
	int16_t *m_sincos_lut;
	//float *m_sincos_lut_f;

	uint32_t m_frword;
	uint32_t m_phase_acc;
};

}
#endif // ANYSOAP_IQ_MODULATOR_HPP
