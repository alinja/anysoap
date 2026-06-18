#ifndef HALFBAND_DECIMATOR_HPP
#define HALFBAND_DECIMATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

namespace anysoap {

class HalfbandDecimator {
public:
	HalfbandDecimator();
	void SetMode(int mode);

	size_t processBlock(const std::vector<int16_t>& inputSamples, std::vector<int16_t>& outputSamples, size_t& outWriteIndex);

	size_t processBlockFir(const std::vector<int16_t>& inputSamples, std::vector<int16_t>& outputSamples, size_t& outWriteIndex);
	size_t processBlock7Tap(const std::vector<int16_t>& inputSamples, std::vector<int16_t>& outputSamples, size_t& outWriteIndex);
	size_t processBlock15Tap(const std::vector<int16_t>& inputSamples, std::vector<int16_t>& outputSamples, size_t& outWriteIndex);

	void reset();

private:
	size_t mTaps;
	int mMode;
	int mOutputShift;

	std::vector<int16_t> mFilter;

	std::vector<int16_t> mRingBuffer;
	size_t mBufferMask;
	size_t mHead;

	size_t nextPowerOfTwo(size_t val);
	int16_t clampTo16Bit(int64_t value);
};
}
#endif // HALFBAND_DECIMATOR_HPP
