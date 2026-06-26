#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread() : 
	_stop_flag(false)
{
	_soapy = 0;
	_cb = 0;
	_decH1 = 0;
	_decH0 = 0;
	_dec = 0;
	_hbDecimateStages = 0;
	_readBlockSize = 1024*16;
	_readTimeOut = 100000;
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
	std::lock_guard<std::mutex> lock(_mtx);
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

	if( decimationRatio_q28 != 0) {
		_dec = new PolyDecimator(decimationRatio_q28, 8, 14);
	}
	_decimationRatio_q28 = decimationRatio_q28;
}

void RxThread::TuneDecimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(_mtx);
	
	if(_dec) {
		_dec->TuneDecimationRatio(decimationRatio_q28);
	}
}

void RxThread::Start(Soapy *soapy, RxCallbackIf* cb)
{
	std::lock_guard<std::mutex> lock(_mtx);
	if(_soapy) {
		throw std::runtime_error("Already started");
	}
	_soapy = soapy;
	_cb = cb;
	_worker = std::thread(&RxThread::workerFunction, this);
}

void RxThread::Stop()
{
	_stop_flag = true;
	{
		std::unique_lock<std::mutex> lock(_mtx);

		if (_worker.joinable()) {
			lock.unlock();
			_worker.join();
		}
	}
	std::lock_guard<std::mutex> lock(_mtx);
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
	_soapy = 0;
	_cb = 0;
}
 void deinterleave_vector(int16_t* in, int16_t* io, int16_t* qo, int n)
{
	for(int i=0; i<n; i++) {
		int16_t i_val = in[i*2+0];
		int16_t q_val = in[i*2+1];
		io[i] = i_val;
		qo[i] = q_val;
	}
	/*for(int i=0; i<n; i++) {
		//int16_t i_val = in[i*2+0];
		int16_t q_val = in[i*2+1];
		//io[i] = i_val;
		qo[i] = q_val;
	}*/
}	

 void interleave_vector(int16_t* ii, int16_t* qi, int16_t* out, int n)
{
	for(int i=0; i<n; i++) {
		int16_t i_val = ii[i];
		int16_t q_val = qi[i];
		out[i*2+0] = i_val;
		out[i*2+1] = q_val;
	}
}

void RxThread::workerFunction()
{
	const int blocking = 1; //zero copy helps <10% on harckrf, rtlsdr
	size_t handle;

	_soapy->StartRx();
	int16_t buf[_readBlockSize*2];
	//int16_t *buf = buf2;
	
	while (!_stop_flag) {
		int ret;
		if(blocking) {
			ret = _soapy->ReadRxBlocking(buf, _readBlockSize, _readTimeOut);
		} else {
			int8_t* buf8;
			ret = _soapy->AcqRxBuffer((int16_t**)&buf8, &handle, _readTimeOut);
			for(int i=0; i<ret; i++) {
				buf[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x00) << 8;
				buf[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x00) << 8;
			}
		}
		if( ret < 0 ) {
			continue;
		}
		int n = ret;

		std::vector<int16_t> inputSamples(buf, buf+n*2);
		//std::vector<int16_t> inputSamples(n*2, 0); inputSamples[402] = inputSamples[403] = 0x2000;
		std::vector<int16_t> buffer1(n*2, 0);
		std::vector<int16_t> buffer0(n*2, 0);
		//std::vector<int16_t> buffer0i(n, 0);
		//std::vector<int16_t> buffer0q(n, 0);
		//deinterleave_vector(buf, buffer0i.data(), buffer0q.data(), n);
		
		std::unique_lock<std::mutex> lock(_mtx);

		size_t generatedSamples;
		switch(_hbDecimateStages) {
		case 2:
			generatedSamples = _decH1->processBlock(inputSamples, buffer1);
			buffer1.resize(generatedSamples*2);
			generatedSamples = _decH0->processBlock(buffer1, buffer0);
			buffer0.resize(generatedSamples*2);
			break;
		case 1:
			generatedSamples = _decH0->processBlock(inputSamples, buffer0);
			buffer0.resize(generatedSamples*2);
			break;
		default:
			buffer0 = inputSamples; //TODO
			//interleave_vector(buffer0i.data(), buffer0q.data(), buffer0.data(), n);
			;
		}

		std::vector<int16_t> outputSamples(n*2, 0);
		//std::vector<int16_t> outputSamplesi(n, 0);
		//std::vector<int16_t> outputSamplesq(n, 0);
		if(_dec) {
			generatedSamples = _dec->processBlock(buffer0, outputSamples);
			outputSamples.resize(generatedSamples*2);
			//generatedSamples = _dec->processBlock2(buffer0i, buffer0q, outputSamplesi, outputSamplesq);
			//interleave_vector(outputSamplesi.data(), outputSamplesq.data(), outputSamples.data(), n);
			//outputSamples.resize(generatedSamples*2);
		} else {
			outputSamples = buffer0;
			generatedSamples = outputSamples.size()/2;
		}
		
		lock.unlock();
		
		//_cb->ReceiverCallbackFn(buf, n);
		_cb->ReceiverCallbackFn(outputSamples.data(), generatedSamples);

		if(!blocking) {
			_soapy->RelRxBuffer(handle);
		}
	}

	_soapy->StopRx();
}

}