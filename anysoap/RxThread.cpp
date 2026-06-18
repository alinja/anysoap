#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread() : 
	_stop_flag(false)
{
	_decH1 = 0;
	_decH0 = 0;
	_dec = 0;
	_hbDecimateStages = 0;
}

RxThread::~RxThread() 
{
	Stop();
}

//TODO set iq translate
//TODO set decim ratios
//TODO set decim ratio finetune
void RxThread::SetDecimation(uint32_t decimationRatio_q28, halfbandMode hbMode)
{
	if(_decH1) {
		delete _decH1;
		_decH1 = 0;
	}
	if(_decH0) {
		delete _decH0;
		_decH0 = 0;
	}
	if(_dec) {
		delete _dec;
		_dec = 0;
	}

	switch(hbMode) {
	case BY2_BW1_4:
		//_decH0 = new HalfbandDecimatorD<float>();
		_decH0 = new HalfbandDecimator();
		_decH0->SetMode(1); // BW 25% of input nyquist 
		_hbDecimateStages = 1;
		break;
	case BY2_BW1_8:
		//_decH0 = new HalfbandDecimatorD<float>();
		_decH0 = new HalfbandDecimator();
		_decH0->SetMode(2); // BW 12.5% of input nyquist 
		_hbDecimateStages = 1;
		break;
	case BY2_BW1_8_60DB:
		//_decH0 = new HalfbandDecimatorD<float>();
		_decH0 = new HalfbandDecimator();
		_decH0->SetMode(3); // BW 12.5% of input nyquist 
		_hbDecimateStages = 1;
		break;
	case BY4_BW1_8:
		_decH1 = new HalfbandDecimator();
		_decH1->SetMode(2); // BW 12.5% of input nyquist 
		//_decH0 = new HalfbandDecimatorD<float>();
		_decH0 = new HalfbandDecimator();
		_decH0->SetMode(1); // BW 25% of input nyquist 
		_hbDecimateStages = 2;
		break;
	default:
		_hbDecimateStages = 0;
	}
		
	std::vector<int16_t> linearCoeffs;
	_dec = new PolyDecimator(decimationRatio_q28, 8, linearCoeffs, 14);
	_decimationRatio_q28 = decimationRatio_q28;
}

void RxThread::Start(Soapy *soapy, RxCallbackIf* cb)
{
	_soapy = soapy;
	_cb = cb;
	_worker = std::thread(&RxThread::workerFunction, this);
}

void RxThread::Stop()
{
	_stop_flag = true;
	if (_worker.joinable()) {
		_worker.join();
	}
	_soapy = 0;
	if(_decH1) {
		delete _decH1;
		_decH1 = 0;
	}
	if(_decH0) {
		delete _decH0;
		_decH0 = 0;
	}
	if(_dec) {
		delete _dec;
		_dec = 0;
	}
	_cb = 0;
}

void RxThread::workerFunction()
{
	_soapy->StartRx();
	int readMax = 1024*16;
	int16_t buf[readMax*2];
	
	while (!_stop_flag) {
		int ret = _soapy->ReadRxBlocking(buf, readMax, 100000);
		if( ret < 0 ) {
			continue;
		}
		int n = ret;

		std::vector<int16_t> inputSamples(buf, buf+n*2);
		std::vector<int16_t> buffer1(n*2, 0);
		std::vector<int16_t> buffer0(n*2, 0);
		
		size_t writeIndex;
		size_t generatedSamples;
		switch(_hbDecimateStages) {
		case 2:
			writeIndex = 0;
			generatedSamples = _decH1->processBlock(inputSamples, buffer1, writeIndex);
			buffer1.resize(generatedSamples*2);
			writeIndex = 0;
			generatedSamples = _decH0->processBlock(buffer1, buffer0, writeIndex);
			buffer0.resize(generatedSamples*2);
			break;
		case 1:
			writeIndex = 0;
			generatedSamples = _decH0->processBlock(inputSamples, buffer0, writeIndex);
			buffer0.resize(generatedSamples*2);
			break;
		default:
			buffer0 = inputSamples; //TODO
		}

		std::vector<int16_t> outputSamples(n*2, 0);
		if(_dec) {
			generatedSamples = _dec->processBlock(buffer0, outputSamples);
			outputSamples.resize(generatedSamples*2);
		} else {
			outputSamples = buffer0;
			generatedSamples = outputSamples.size()/2;
		}
		
		//_cb->ReceiverCallbackFn(buf, n);
		_cb->ReceiverCallbackFn(outputSamples.data(), generatedSamples);
	}

	_soapy->StopRx();
}

}