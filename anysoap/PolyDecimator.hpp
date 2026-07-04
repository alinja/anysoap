#ifndef POLYPHASE_IQ_DECIMATOR_HPP
#define POLYPHASE_IQ_DECIMATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

class PolyDecimator {
public:
	PolyDecimator(uint32_t decimationRatio_q28, size_t phaseBits);

	void TuneDecimationRatio(uint32_t decimationRatio_q28);

	std::vector<int16_t> generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio);

	size_t processBlock(int16_t* d_in, size_t n, int16_t* d_out);

	//void reset();

private:
	uint32_t m_decim_ratio_q28;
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
#endif // POLYPHASE_IQ_DECIMATOR_HPP
