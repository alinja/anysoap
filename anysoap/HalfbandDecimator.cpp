#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include "HalfbandDecimator.hpp"

//last
// BW 37.5%, attn 75dB
//f=remez(34, [0 0.375 0.625 1], [1 1 0 0]); c=f(18); f(2:2:end)=0; f(18)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 35%, attn 80dB
//f=remez(30, [0 0.35 0.65 1], [1 1 0 0]); c=f(16); f(2:2:end)=0; f(16)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 37.5%, attn 70dB
//f=remez(30, [0 0.375 0.625 1], [1 1 0 0]); c=f(16); f(2:2:end)=0; f(16)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 39%, attn 60dB
//f=remez(30, [0 0.39 0.61 1], [1 1 0 0]); c=f(16); f(2:2:end)=0; f(16)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 37%, attn 55dB
//f=remez(22, [0 0.375 0.625 1], [1 1 0 0]); c=f(12); f(2:2:end)=0; f(12)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

// BW 25%, attn 85dB
//f=remez(22, [0 0.25 0.75 1], [1 1 0 0]); c=f(12); f(2:2:end)=0; f(12)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 25%, attn 70dB
//f=remez(14, [0 0.25 0.75 1], [1 1 0 0]); c=f(8); f(2:2:end)=0; f(8)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 25%, attn 40dB
//f=remez(6, [0 0.25 1-0.25 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

// BW 12.5%, attn 70dB
//f=remez(14, [0 0.125 1-0.125 1], [1 1 0 0]); c=f(8); f(2:2:end)=0; f(8)=c; f=int16(f*2^15); freqz(double(f)/2^15); f
// BW 12.5%, attn 60dB
//f=remez(6, [0 0.125 1-0.125 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

// BW 6.25%, attn 80dB
//f=[1/4 1 1/2+1 1 1/4 ]/2*16330; freqz(double(f)/2^15); f
// BW 6.25%, attn 75dB
//f=remez(6, [0 0.0625 1-0.0625 1], [1 1 0 0]); c=f(4); f(2:2:end)=0; f(4)=c; f=int16(f*2^15); freqz(double(f)/2^15); f

namespace anysoap {


HalfbandDecimator::HalfbandDecimator()
{
	mOutputShift = 15;
	SetMode(1);
}

void HalfbandDecimator::SetMode(int mode)
{
	mTaps = 15;
	switch(mode) {
	case 1:
		// BW 25%, attn 70dB
		mFilter = {16384, 10006, 0,  -2370, 0, 674, 0, -122};
		mMode = 15;
		//mFilter = {16384};
		//mMode = 0;
		//mFilter = {-122, 0, 674, 0,  -2370, 0, 10006, 16384, 10006, 0,  -2370, 0, 674, 0, -122};
		//mMode = 0;
		break;
	case 2:
		// BW 12.5%, attn 70dB is this any better???
		mFilter = {16379, 9853, 0,  -2057, 0, 449, 0, -52};
		mMode = 15;
		break;
	case 3:
		// BW 12.5%, attn 60dB
		mFilter = {16384, 9333, 0,  -1151};
		mMode = 7;
		mTaps = 7;
		break;
	default:
		// BW 6.25%, attn 75dB
		mFilter = {16380, 9245, 0,  -1053};
		mMode = 7;
		mTaps = 7;
	}
	
	size_t requiredElements = nextPowerOfTwo(mTaps * 2);
	mRingBuffer.resize(requiredElements*2, 0);

	mBufferMask = requiredElements - 1;
}


size_t HalfbandDecimator::processBlock(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples, 
										  size_t& outWriteIndex) 
{
	switch(mMode) {
	case 7:
		return processBlock7Tap(inputSamples, outputSamples, outWriteIndex);
	case 15:
		return processBlock15Tap(inputSamples, outputSamples, outWriteIndex);
	default:
		return processBlockFir(inputSamples, outputSamples, outWriteIndex);
	}
}

size_t HalfbandDecimator::processBlockFir(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples, 
										  size_t& outWriteIndex) 
{
	size_t numInputPairs = inputSamples.size() >> 1; 
	size_t initialWriteIndex = outWriteIndex;

	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		int16_t sampleI = inputSamples[i << 1];
		int16_t sampleQ = inputSamples[(i << 1) + 1];
		mHead = (mHead - 2) & mBufferMask;
		mRingBuffer[mHead] = sampleI;
		mRingBuffer[(mHead + 1)] = sampleQ;
		mRingBuffer[(mBufferMask+1) + mHead] = sampleI;
		mRingBuffer[(mBufferMask+1) + (mHead + 1)] = sampleQ;

		if ((mHead & 0x03) == 0) {

			int32_t accI = 0;
			int32_t accQ = 0;
			for (size_t t = 0; t < mTaps; ++t) {
				size_t idxI = (mHead + (t << 1));
				size_t idxQ = (idxI + 1);
				int16_t coeff = mFilter[t];
				accI += static_cast<int32_t>(mRingBuffer[idxI]) * coeff;
				accQ += static_cast<int32_t>(mRingBuffer[idxQ]) * coeff;
			}

			accI = (accI + (1 << (mOutputShift - 1))) >> mOutputShift;
			accQ = (accQ + (1 << (mOutputShift - 1))) >> mOutputShift;

			outputSamples[outWriteIndex]     = (accI);
			outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 2;
		}
	}

	return (outWriteIndex - initialWriteIndex)/2;
}

size_t HalfbandDecimator::processBlock7Tap(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples, 
										  size_t& outWriteIndex) 
{
	size_t numInputPairs = inputSamples.size() >> 1; 
	size_t initialWriteIndex = outWriteIndex;
	const int16_t* const filt = mFilter.data();

	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		int16_t sampleI = inputSamples[i << 1];
		int16_t sampleQ = inputSamples[(i << 1) + 1];
		mHead = (mHead - 2) & mBufferMask;
		mRingBuffer[mHead] = sampleI;
		mRingBuffer[(mHead + 1)] = sampleQ;
		mRingBuffer[(mBufferMask+1) + mHead] = sampleI;
		mRingBuffer[(mBufferMask+1) + (mHead + 1)] = sampleQ;

		if ((mHead & 0x03) == 0) {
			int32_t accI = 0;
			int32_t accQ = 0;
			
			//7tap=3mul
			int32_t sI = 0;
			int32_t sQ = 0;

			sI = mRingBuffer[(mHead + (0  << 1)  )];
			sQ = mRingBuffer[(mHead + (0  << 1)+1)];
			sI +=  mRingBuffer[(mHead + (6 << 1)  )];
			sQ +=  mRingBuffer[(mHead + (6 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[3];
			accQ += static_cast<int32_t>(sQ) * filt[3];
			sI = mRingBuffer[(mHead + (2 << 1)  )];
			sQ = mRingBuffer[(mHead + (2 << 1)+1)];
			sI +=  mRingBuffer[(mHead + (4 << 1)  )];
			sQ +=  mRingBuffer[(mHead + (4 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[1];
			accQ += static_cast<int32_t>(sQ) * filt[1];
			sI =  mRingBuffer[(mHead + (3 << 1)  )];
			sQ =  mRingBuffer[(mHead + (3 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[0];
			accQ += static_cast<int32_t>(sQ) * filt[0];

			/*sI = mRingBuffer[(mHead + (0  << 1)  )];
			sQ = mRingBuffer[(mHead + (0  << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[3];
			accQ += static_cast<int32_t>(sQ) * filt[3];
			sI = mRingBuffer[(mHead + (2 << 1)  )];
			sQ = mRingBuffer[(mHead + (2 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[1];
			accQ += static_cast<int32_t>(sQ) * filt[1];
			sI =  mRingBuffer[(mHead + (3 << 1)  )];
			sQ =  mRingBuffer[(mHead + (3 << 1)+1)];
			//accI += static_cast<int32_t>(sI) * filt[0];
			//accQ += static_cast<int32_t>(sQ) * filt[0];
			accI += static_cast<int32_t>(sI) << 14;
			accQ += static_cast<int32_t>(sQ) << 14;
			sI =  mRingBuffer[(mHead + (4 << 1)  )];
			sQ =  mRingBuffer[(mHead + (4 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[1];
			accQ += static_cast<int32_t>(sQ) * filt[1];
			sI =  mRingBuffer[(mHead + (6 << 1)  )];
			sQ =  mRingBuffer[(mHead + (6 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[3];
			accQ += static_cast<int32_t>(sQ) * filt[3];*/

			accI = (accI + (1 << (mOutputShift - 1))) >> mOutputShift;
			accQ = (accQ + (1 << (mOutputShift - 1))) >> mOutputShift;

			outputSamples[outWriteIndex]     = (accI);
			outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 2;
		}
	}

	return (outWriteIndex - initialWriteIndex)/2;
}

size_t HalfbandDecimator::processBlock15Tap(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples, 
										  size_t& outWriteIndex) 
{
	size_t numInputPairs = inputSamples.size() >> 1; 
	size_t initialWriteIndex = outWriteIndex;

	const int16_t* const filt = mFilter.data();

	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		int16_t sampleI = inputSamples[i << 1];
		int16_t sampleQ = inputSamples[(i << 1) + 1];
		mHead = (mHead - 2) & mBufferMask;
		mRingBuffer[mHead] = sampleI;
		mRingBuffer[(mHead + 1)] = sampleQ;
		mRingBuffer[(mBufferMask+1) + mHead] = sampleI;
		mRingBuffer[(mBufferMask+1) + (mHead + 1)] = sampleQ;

		if ((mHead & 0x03) == 0) {
			int32_t accI = 0;
			int32_t accQ = 0;

			//15tap=5mul
			int32_t sI = 0;
			int32_t sQ = 0;
			sI =  mRingBuffer[(mHead + (7 << 1)  )];
			sQ =  mRingBuffer[(mHead + (7 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[0];
			accQ += static_cast<int32_t>(sQ) * filt[0];
			sI =  mRingBuffer[(mHead + (8 << 1)  )];
			sQ =  mRingBuffer[(mHead + (8 << 1)+1)];
			sI += mRingBuffer[(mHead + (6 << 1)  )];
			sQ += mRingBuffer[(mHead + (6 << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[1];
			accQ += static_cast<int32_t>(sQ) * filt[1];
			sI =  mRingBuffer[(mHead + (10 << 1)  )];
			sQ =  mRingBuffer[(mHead + (10 << 1)+1)];
			sI += mRingBuffer[(mHead + (4  << 1)  )];
			sQ += mRingBuffer[(mHead + (4  << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[3];
			accQ += static_cast<int32_t>(sQ) * filt[3];
			sI =  mRingBuffer[(mHead + (12 << 1)  )];
			sQ =  mRingBuffer[(mHead + (12 << 1)+1)];
			sI += mRingBuffer[(mHead + (2  << 1)  )];
			sQ += mRingBuffer[(mHead + (2  << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[5];
			accQ += static_cast<int32_t>(sQ) * filt[5];
			sI =  mRingBuffer[(mHead + (14 << 1)  )];
			sQ =  mRingBuffer[(mHead + (14 << 1)+1)];
			sI += mRingBuffer[(mHead + (0  << 1)  )];
			sQ += mRingBuffer[(mHead + (0  << 1)+1)];
			accI += static_cast<int32_t>(sI) * filt[7];
			accQ += static_cast<int32_t>(sQ) * filt[7];

			accI = (accI + (1 << (mOutputShift - 1))) >> mOutputShift;
			accQ = (accQ + (1 << (mOutputShift - 1))) >> mOutputShift;

			outputSamples[outWriteIndex]     = (accI);
			outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 2;
		}
	}

	return (outWriteIndex - initialWriteIndex)/2;
}

void HalfbandDecimator::reset() {
	std::fill(mRingBuffer.begin(), mRingBuffer.end(), 0);
	mHead = 0;
}

size_t HalfbandDecimator::nextPowerOfTwo(size_t val) {
	size_t p = 1;
	while (p < val) {
		p <<= 1;
	}
	return p;
}

int16_t HalfbandDecimator::clampTo16Bit(int64_t value) {
	if (value > 32767) return 32767;
	if (value < -32768) return -32768;
	return static_cast<int16_t>(value);
}

}