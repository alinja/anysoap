#ifndef ANYSOAP_FM_DEMODULATOR_HPP
#define ANYSOAP_FM_DEMODULATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// Raw and generic FM demodulation
// 
// Converts frequency to real amplitude. Based on sample-to-sample phase difference.
//

class FmDemodulator {
public:
	// Max deviation divided by sample rate
	// Max deviation results in output value of 2^14
	FmDemodulator(double max_deviation_normalized);

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);
	size_t process_block_2(int16_t* iq_in, size_t n, int16_t* iq_out);

private:
	double m_deltaphi_maxdeviation;
	int16_t m_prev_i;
	int16_t m_prev_q;
};

#endif // ANYSOAP_FM_DEMODULATOR_HPP
