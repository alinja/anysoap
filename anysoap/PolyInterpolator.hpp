#ifndef ANYSOAP_POLY_INTERPOLATOR_HPP
#define ANYSOAP_POLY_INTERPOLATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// Polyphase filter -based arbitrary rate decmator.
//
// Polyphase filter can be thought of as first interpolating by big number of phases, then decimating
// output samples by finging nearest interpolated sample - but only needed samples are calculated.
//
// Filter is automatically calculated for 85% destination rate bandwidth with
// about 80 dB alias attenuation. Decimation rate is set as q28 number (i.e. 2.5 is set as 0x28000000)
//

namespace anysoap {

class PolyInterpolator {
public:
	PolyInterpolator(uint32_t decimationRatio_q28, size_t phaseBits=8);

	void TuneDecimationRatio(uint32_t decimationRatio_q28);

	std::vector<int16_t> generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio);

	size_t processBlock(int16_t* d_in, size_t n, int16_t* d_out);

	//void reset();

private:
	uint32_t m_decim_ratio_q28;
	uint32_t m_interp_ratio_q28;
	size_t m_phase_bits;
	size_t m_num_phases;
	size_t m_phase_mask;
	size_t m_taps_per_phase;
	int m_output_bit_shift;
	int16_t m_rounding_compensation;

	//std::vector<std::vector<int16_t>> mSubFilters;
	size_t m_phase_slot_addr_shift;
	std::vector<int16_t> m_filter;

	std::vector<int16_t> m_ring_buffer_i;
	std::vector<int16_t> m_ring_buffer_q;
	size_t m_ring_mask;
	size_t m_ring_wridx;

	uint32_t m_inputphase_acc_q28;

	//size_t nextPowerOfTwo(size_t val);
	//int16_t clampTo16Bit(int64_t value);
};

}
#endif // ANYSOAP_POLY_INTERPOLATOR_HPP
