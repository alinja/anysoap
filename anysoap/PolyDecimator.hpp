#ifndef POLYPHASE_IQ_DECIMATOR_HPP
#define POLYPHASE_IQ_DECIMATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

class PolyDecimator {
public:
	PolyDecimator(uint32_t decimationRatio_q28, size_t numPhasesLog2, 
						 const std::vector<int16_t>& linearCoeffs, int outputShift);

	std::vector<int16_t> generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio, double gain);

	size_t processBlock(const std::vector<int16_t>& inputSamples, 
						std::vector<int16_t>& outputSamples);

	void reset();

private:
	uint32_t mDecimationRatio_q28;
	size_t mNumPhasesLog2;
	size_t mNumPhases;
	size_t mPhaseMask;
	size_t mTapsPerPhase;
	int mOutputShift;

	std::vector<std::vector<int16_t>> mSubFilters;

	std::vector<int16_t> mRingBuffer;
	size_t mBufferMask;
	size_t mHead;

	uint32_t mInputPhaseAcc_q28;

	size_t nextPowerOfTwo(size_t val);
	int16_t clampTo16Bit(int64_t value);
};

}
#endif // POLYPHASE_IQ_DECIMATOR_HPP
