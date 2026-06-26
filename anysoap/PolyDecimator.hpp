#ifndef POLYPHASE_IQ_DECIMATOR_HPP
#define POLYPHASE_IQ_DECIMATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

class PolyDecimator {
public:
	PolyDecimator(uint32_t decimationRatio_q28, size_t phaseBits, int outputShift);
	//PolyDecimator(uint32_t decimationRatio_q28, size_t phaseBits, 
	//					 const std::vector<int16_t>& linearCoeffs, int outputShift);

	void TuneDecimationRatio(uint32_t decimationRatio_q28);

	std::vector<int16_t> generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio);


	size_t processBlock(const std::vector<int16_t>& inputSamples, 
						std::vector<int16_t>& outputSamples);
	size_t processBlock3(const std::vector<int16_t>& inputSamples, 
						std::vector<int16_t>& outputSamples);
	size_t processBlock2(const std::vector<int16_t>& inputSamplesi,const std::vector<int16_t>& inputSamplesq, 
						std::vector<int16_t>& outputSamplesi,std::vector<int16_t>& outputSamplesq);

	void reset();

private:
	uint32_t mDecimationRatio_q28;
	size_t mPhaseBits;
	size_t mNumPhases;
	size_t mPhaseMask;
	size_t mTapsPerPhase;
	int mOutputShift;
	int16_t mRoundErrorCompensation;

	std::vector<std::vector<int16_t>> mSubFilters;
	size_t mPhaseCoeffShift;
	std::vector<int16_t> mFilter;

	std::vector<int16_t> mRingBuffer;
	std::vector<int16_t> mRingBufferq;
	size_t mBufferMask;
	size_t mHead;
	size_t mHeadq;

	uint32_t mInputPhaseAcc_q28;

	size_t nextPowerOfTwo(size_t val);
	int16_t clampTo16Bit(int64_t value);
};

}
#endif // POLYPHASE_IQ_DECIMATOR_HPP
