#ifndef ANYSOAP_POLY_INTERPOLATOR_HPP
#define ANYSOAP_POLY_INTERPOLATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// Polyphase filter-based arbitrary rate interpolator.
//
// Polyphase filtering can be thought of as first interpolating by a large number of phases, then
// picking the needed samples - but only the needed output samples are calculated.
//
// The rate is given as a q28 output/input ratio, i.e. 0.5 is set as 0x08000000 and doubles the
// sample rate. The filter is calculated automatically for 85% of the input bandwidth with about
// 65 dB image attenuation.
//

namespace anysoap {

class PolyInterpolator {
public:
	enum class WindowType {	Blackman, Kaiser };

	PolyInterpolator(uint32_t decimationRatio_q28, size_t phaseBits=8);

	void tune_interpolation_ratio(uint32_t decimationRatio_q28);
	// Upper bound on the output produced by a block of n inputs at the given ratio, including
	// the carried phase accumulator. Does not modify the filter or the ratio.
	size_t max_output_samples(size_t n, uint32_t decimationRatio_q28) const;

	std::vector<int16_t> generate_polyphase_coeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio, double scale,
		WindowType windowType = WindowType::Blackman, double kaiserBeta = 8.6);

	size_t process_block(int16_t* iq_in, size_t n, int16_t* iq_out);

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

	//size_t next_power_of_two(size_t val);
	//int16_t clamp_to_16bit(int64_t value);
};

}
#endif // ANYSOAP_POLY_INTERPOLATOR_HPP
