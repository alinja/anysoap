#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include "PolyDecimator.hpp"

namespace anysoap {

PolyDecimator::PolyDecimator(uint32_t decimationRatio_q28, size_t numPhasesLog2, 
										   const std::vector<int16_t>& linearCoeffsx, int outputShift)
	: mDecimationRatio_q28(decimationRatio_q28)
	, mNumPhasesLog2(numPhasesLog2)
	, mNumPhases(1ULL << numPhasesLog2)
	, mOutputShift(outputShift)
	, mHead(0)
	, mInputPhaseAcc_q28(0x00000000)
{
	mPhaseMask = mNumPhases - 1;

	std::vector<int16_t> linearCoeffs;
	if (linearCoeffsx.empty()) {
		double decimRatio = mDecimationRatio_q28 / (double)0x10000000;
		int mode = 0;
		if(mode) {
			double cutoff = 0.75;
			size_t tapsPerPhase = 12*2*decimRatio/2;
			linearCoeffs = generatePolyphaseCoeffs(mNumPhases, tapsPerPhase, cutoff/2/decimRatio, 1.0);
		} else {
			double cutoff = 0.9;
			size_t tapsPerPhase = 12*2*decimRatio/2;
			linearCoeffs = generatePolyphaseCoeffs(mNumPhases, tapsPerPhase, cutoff/2/decimRatio, 1.0);
		}
	}

	if (linearCoeffs.size() % mNumPhases != 0) {
		throw std::invalid_argument("linearCoeffs.size()");
	}

	mTapsPerPhase = linearCoeffs.size() / mNumPhases;

	mSubFilters.resize(mNumPhases, std::vector<int16_t>(mTapsPerPhase));
	for (size_t i = 0; i < linearCoeffs.size(); ++i) {
		size_t phase = ~i & mPhaseMask;
		size_t tap = i >> mNumPhasesLog2;
		mSubFilters[phase][tap] = linearCoeffs[i];
	}

	size_t requiredElements = nextPowerOfTwo(mTapsPerPhase * 2);
	mRingBuffer.resize(requiredElements*2, 0);

	mBufferMask = requiredElements - 1;
}

std::vector<int16_t> PolyDecimator::generatePolyphaseCoeffs(size_t numPhases, size_t tapsPerPhase, double cutoffRatio, double gain) {
	size_t numTaps = numPhases * tapsPerPhase;
	std::vector<double> protoCoeffs(numTaps, 0.0);
	
	double fc = cutoffRatio / static_cast<double>(numPhases);
	double m = static_cast<double>(numTaps - 1);
	double sum = 0.0;

	for (size_t i = 0; i < numTaps; ++i) {
		double n = static_cast<double>(i) - m / 2.0;
		double sincVal = 0.0;
		
		if (std::abs(n) < 1e-9) {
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
			size_t phaseIndex2 = static_cast<size_t>(mInputPhaseAcc_q28 >> (28 - mNumPhasesLog2)) & mPhaseMask;
			//std::cout << "phaseIndex2 s: " << std::hex << phaseIndex2 << std::endl;

			const auto& filterTaps = mSubFilters[phaseIndex2 & mPhaseMask];

			int32_t accI = 0;
			int32_t accQ = 0;
			for (size_t t = 0; t < mTapsPerPhase; ++t) {
				size_t idxI = (mHead + (t << 1));
				size_t idxQ = (idxI + 1);
				int16_t coeff = filterTaps[t];
				accI += static_cast<int32_t>(mRingBuffer[idxI]) * coeff;
				accQ += static_cast<int32_t>(mRingBuffer[idxQ]) * coeff;
			}

			accI = (accI + (1 << (mOutputShift - 1))) >> mOutputShift;
			accQ = (accQ + (1 << (mOutputShift - 1))) >> mOutputShift;

			/*if (outWriteIndex + 1 < outputSamples.size()) {
				outputSamples[outWriteIndex]     = clampTo16Bit(accI);
				outputSamples[outWriteIndex + 1] = clampTo16Bit(accQ);
				outWriteIndex += 2;
			}*/
			outputSamples[outWriteIndex]     = (accI);
			outputSamples[outWriteIndex + 1] = (accQ);
			outWriteIndex += 2;
		}
	}

	return (outWriteIndex - initialWriteIndex)/2;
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