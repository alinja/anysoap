#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <cmath>

#include "PolyDecimator.hpp"

namespace anysoap {

static bool save_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1) {

    std::ofstream out(filename);
    if (!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for (size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[i];
        out << i_part;

        if (columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if (i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if (columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

static int ceil_log2(int val) {
	int shifts = 0;
	int p = 1;
	while (p < val) {
		p <<= 1;
		shifts++;
	}
	return shifts;
}

PolyDecimator::PolyDecimator(uint32_t decimationRatio_q28, size_t phaseBits, int outputShift)
	: mDecimationRatio_q28(decimationRatio_q28)
	, mPhaseBits(phaseBits)
	, mNumPhases(1ULL << phaseBits)
	, mOutputShift(outputShift)
	, mHead(0)
	, mHeadq(0)
	, mInputPhaseAcc_q28(0x00000000)
{
	mPhaseMask = mNumPhases - 1;
	mRoundErrorCompensation = (1 << (mOutputShift - 1));

	std::vector<int16_t> linearCoeffs;
	double decimRatio = mDecimationRatio_q28 / (double)0x10000000;
	int mode = 1;
	if(mode) {
		double cutoff = 1.0/decimRatio;
		size_t tapsPerPhase = 32*decimRatio;  // 85% oupt BW, ~80dB stopband attn
		linearCoeffs = generatePolyphaseCoeffs(mNumPhases, tapsPerPhase, cutoff/2);
	} else {
		double cutoff = 0.8/decimRatio;
		size_t tapsPerPhase = 12*decimRatio; // 70% outputBW, ~80dB stopband attn
		linearCoeffs = generatePolyphaseCoeffs(mNumPhases, tapsPerPhase, cutoff/2);
	}

	if (linearCoeffs.size() % mNumPhases != 0) {
		throw std::invalid_argument("linearCoeffs.size()");
	}

	mTapsPerPhase = linearCoeffs.size() / mNumPhases;

	//Organize phases to vector of vector
	mSubFilters.resize(mNumPhases, std::vector<int16_t>(mTapsPerPhase));
	for (size_t i = 0; i < linearCoeffs.size(); ++i) {
		size_t phase = ~i & mPhaseMask;
		size_t tap = i >> mPhaseBits;
		mSubFilters[phase][tap] = linearCoeffs[i];
	}
	
	//Organize phases to linear vector with power of 2 offset
	mPhaseCoeffShift = ceil_log2(mTapsPerPhase);
	int tapsPerPhaseP2 = 1 << mPhaseCoeffShift;
	mFilter.resize(mNumPhases*tapsPerPhaseP2);
	for (size_t i = 0; i < mNumPhases; ++i) {
		for (size_t j = 0; j < mTapsPerPhase; ++j) {
			mFilter[(i<<mPhaseCoeffShift)+j] = mSubFilters[i][j];
		}
	}
	
	//TODO: some strange stopband peaks..?
	//f=dlmread('coeff.txt'); freqz(f/2^15); stem(f)
	//f=dlmread('coeff.txt'); f=f(1:256:end);freqz(f/2^15); stem(f)
	save_int16_to_octave("coeff.txt", linearCoeffs.data(), linearCoeffs.size());

	size_t requiredElements = nextPowerOfTwo(mTapsPerPhase * 2);
	mRingBuffer.resize(requiredElements*2, 0);
	mRingBufferq.resize(requiredElements*2, 0);

	mBufferMask = requiredElements - 1;
}

void PolyDecimator::TuneDecimationRatio(uint32_t decimationRatio_q28)
{
	mDecimationRatio_q28 = decimationRatio_q28;
}

std::vector<int16_t> PolyDecimator::generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio) {
	size_t numTaps = numPhases * tapsPerPhase;
	std::vector<double> protoCoeffs(numTaps, 0.0);
	
	double fc = cutoffRatio / static_cast<double>(numPhases);
	double m = static_cast<double>(numTaps - 1);
	double sum = 0.0;

	for (size_t i = 0; i < numTaps; ++i) {
		double n = static_cast<double>(i) - m / 2.0;
		double sincVal = 0.0;
		
		if (std::abs(n) < 1e-12) {
			sincVal = 2.0 * fc;
		} else {
			sincVal = std::sin(2.0 * M_PI * fc * n) / (M_PI * n);
		}
		
		// Windowing
		//double window = 0.54 - 0.46 * std::cos(2.0 * M_PI * static_cast<double>(i) / m);
		//Blackman
		double window = 0.42 - 0.50 * std::cos(2.0 * M_PI * static_cast<double>(i) / m) + 0.08 * std::cos(4.0 * M_PI * static_cast<double>(i) / m);
		//window = 1;
		protoCoeffs[i] = sincVal * window;
		sum += protoCoeffs[i];
	}

	double normFactor = static_cast<double>(numPhases) / sum * 16384.0;
	double maxVal = 0.0;
	std::vector<int16_t> linearCoeffs(numTaps, 0);
	for (size_t i = 0; i < numTaps; ++i) {
		linearCoeffs[i] = protoCoeffs[i] * normFactor;
		protoCoeffs[i] *= normFactor;
		if (std::abs(protoCoeffs[i]) > maxVal) {
			maxVal = std::abs(protoCoeffs[i]);
		}
	}

	return linearCoeffs;
}

size_t PolyDecimator::processBlock(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples) 
{
	size_t numInputPairs = inputSamples.size() >> 1; 
	size_t outWriteIndex = 0;
	size_t mask = mBufferMask >> 1;

	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		int16_t sampleI = inputSamples[i << 1];
		int16_t sampleQ = inputSamples[(i << 1) + 1];
		mHead = (mHead - 1) & mask;
		mRingBuffer[mHead] = sampleI;
		mRingBufferq[mHead] = sampleQ;
		mRingBuffer[(mask+1) + mHead] = sampleI;
		mRingBufferq[(mask+1) + mHead] = sampleQ;

		mInputPhaseAcc_q28 += 0x10000000; //Add 1 sample to phase

		if (mInputPhaseAcc_q28 >= mDecimationRatio_q28) {
			mInputPhaseAcc_q28 -= mDecimationRatio_q28;
			size_t phaseIndex2 = static_cast<size_t>(mInputPhaseAcc_q28 >> (28 - mPhaseBits)) & mPhaseMask;

			const int16_t* const __restrict filterTaps = &mFilter[phaseIndex2<<mPhaseCoeffShift];

			int32_t accI = 0;
			int32_t accQ = 0;
			for (size_t t = 0; t < mTapsPerPhase; ++t) {
				int16_t coeff = filterTaps[t];
				size_t idx = (mHead + t);
				accI += static_cast<int32_t>(mRingBuffer[idx]) * coeff;
				accQ += static_cast<int32_t>(mRingBufferq[idx]) * coeff;
			}
			accI = (accI + mRoundErrorCompensation) >> mOutputShift;
			accQ = (accQ + mRoundErrorCompensation) >> mOutputShift;

			outputSamples[outWriteIndex*2]     = accI;
			outputSamples[outWriteIndex*2 + 1] = accQ;
			outWriteIndex += 1;
		}
	}

	return (outWriteIndex);
}

size_t PolyDecimator::processBlock3(const std::vector<int16_t>& inputSamples, 
										  std::vector<int16_t>& outputSamples) 
{
	size_t numInputPairs = inputSamples.size() >> 1; 
	size_t outWriteIndex = 0;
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

		mInputPhaseAcc_q28 += 0x10000000; //Add 1 sample to phase
		//std::cout << "mInputPhaseAcc_q28 a: " << std::hex << mInputPhaseAcc_q28 << std::endl;

		if (mInputPhaseAcc_q28 >= mDecimationRatio_q28) {
			//std::cout << "*mInputPhaseAcc_q28 s: " << std::hex << mInputPhaseAcc_q28 << std::endl;
			mInputPhaseAcc_q28 -= mDecimationRatio_q28;
			size_t phaseIndex2 = static_cast<size_t>(mInputPhaseAcc_q28 >> (28 - mPhaseBits)) & mPhaseMask;
			//std::cout << "phaseIndex2 s: " << std::hex << phaseIndex2 << std::endl;

			//const auto&   filterTaps = mSubFilters[phaseIndex2 & mPhaseMask];
			const int16_t* const __restrict filterTaps = &mFilter[(phaseIndex2<<mPhaseCoeffShift)];
			
			int32_t accI = 0;
			int32_t accQ = 0;
			for (size_t t = 0; t < mTapsPerPhase; ++t) {
				int16_t coeff = filterTaps[t];
				size_t idxI = (mHead + (t << 1));
				//size_t idxI = (mHead + (t << 1)) & mBufferMask;
				size_t idxQ = (idxI + 1);
				accI += static_cast<int32_t>(mRingBuffer[idxI]) * coeff;
				accQ += static_cast<int32_t>(mRingBuffer[idxQ]) * coeff;
			}
			//accI = (accI + (1 << (mOutputShift - 1))) >> mOutputShift;
			//accQ = (accQ + (1 << (mOutputShift - 1))) >> mOutputShift;
			accI = (accI + mRoundErrorCompensation) >> mOutputShift;
			accQ = (accQ + mRoundErrorCompensation) >> mOutputShift;
			//accI = (accI) >> mOutputShift;
			//accQ = (accQ) >> mOutputShift;

			outputSamples[outWriteIndex]     = (accI);
			outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 2;
		}
	}

	return (outWriteIndex - initialWriteIndex)/2;
}

size_t PolyDecimator::processBlock2(const std::vector<int16_t>& inputSamplesi,const std::vector<int16_t>& inputSamplesq, 
						std::vector<int16_t>& outputSamplesi,std::vector<int16_t>& outputSamplesq)
{
	size_t numInputPairs = inputSamplesi.size(); 
	size_t outWriteIndex = 0;
	uint32_t mInputPhaseAcc_q28_orig = mInputPhaseAcc_q28;

	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		int16_t sampleI = inputSamplesi[i];
		//int16_t sampleQ = inputSamples[(i << 1) + 1];
		mHead = (mHead - 1) & mBufferMask;
		mRingBuffer[mHead] = sampleI;
		//mRingBuffer[(mHead + 1)] = sampleQ;
		mRingBuffer[(mBufferMask+1) + mHead] = sampleI;
		//mRingBuffer[(mBufferMask+1) + (mHead + 1)] = sampleQ;

		mInputPhaseAcc_q28 += 0x10000000; //Add 1 sample to phase

		if (mInputPhaseAcc_q28 >= mDecimationRatio_q28) {
			mInputPhaseAcc_q28 -= mDecimationRatio_q28;
			size_t phaseIndex2 = static_cast<size_t>(mInputPhaseAcc_q28 >> (28 - mPhaseBits)) & mPhaseMask;

			const int16_t* const __restrict filterTaps = &mFilter[(phaseIndex2<<mPhaseCoeffShift)];
			
			int32_t accI = 0;
			//int32_t accQ = 0;
			for (size_t t = 0; t < mTapsPerPhase; ++t) {
				int16_t coeff = filterTaps[t];
				size_t idxI = (mHead + t);
				//size_t idxQ = (idxI + 1);
				accI += static_cast<int32_t>(mRingBuffer[idxI]) * coeff;
				//accQ += static_cast<int32_t>(mRingBuffer[idxQ]) * coeff;
			}
			accI = (accI + mRoundErrorCompensation) >> mOutputShift;
			//accQ = (accQ + mRoundErrorCompensation) >> mOutputShift;

			outputSamplesi[outWriteIndex]     = (accI);
			//outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 1;
		}
	}
	
	outWriteIndex = 0;
	mInputPhaseAcc_q28 = mInputPhaseAcc_q28_orig;
	for (size_t i = 0; i < numInputPairs; ++i) {
		//Double ring buffer for maskless data access
		//int16_t sampleI = inputSamplesi[i];
		int16_t sampleQ = inputSamplesq[i];
		mHeadq = (mHeadq - 1) & mBufferMask;
		//mRingBuffer[mHead] = sampleI;
		mRingBufferq[mHeadq] = sampleQ;
		//mRingBuffer[(mBufferMask+1) + mHead] = sampleI;
		mRingBufferq[(mBufferMask+1) + mHeadq] = sampleQ;

		mInputPhaseAcc_q28 += 0x10000000; //Add 1 sample to phase

		if (mInputPhaseAcc_q28 >= mDecimationRatio_q28) {
			mInputPhaseAcc_q28 -= mDecimationRatio_q28;
			size_t phaseIndex2 = static_cast<size_t>(mInputPhaseAcc_q28 >> (28 - mPhaseBits)) & mPhaseMask;

			const int16_t* const __restrict filterTaps = &mFilter[(phaseIndex2<<mPhaseCoeffShift)];
			
			//int32_t accI = 0;
			int32_t accQ = 0;
			for (size_t t = 0; t < mTapsPerPhase; ++t) {
				int16_t coeff = filterTaps[t];
				//size_t idxI = (mHeadq + t);
				size_t idxQ = (mHeadq + t);
				//accI += static_cast<int32_t>(mRingBuffer[idxI]) * coeff;
				accQ += static_cast<int32_t>(mRingBufferq[idxQ]) * coeff;
			}
			//accI = (accI + mRoundErrorCompensation) >> mOutputShift;
			accQ = (accQ + mRoundErrorCompensation) >> mOutputShift;

			//outputSamplesi[outWriteIndex]     = (accI);
			outputSamplesq[outWriteIndex] = (accQ);
			outWriteIndex += 1;
		}
	}

	return outWriteIndex;
}

void PolyDecimator::reset() {
	std::fill(mRingBuffer.begin(), mRingBuffer.end(), 0);
	mHead = 0;
	mInputPhaseAcc_q28 = 0;
}

size_t PolyDecimator::nextPowerOfTwo(size_t val) {
	size_t p = 1;
	while (p < val) {
		p <<= 1;
	}
	return p;
}

int16_t PolyDecimator::clampTo16Bit(int64_t value) {
	if (value > 32767) return 32767;
	if (value < -32768) return -32768;
	return static_cast<int16_t>(value);
}

}