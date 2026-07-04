#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread() : 
	_stop_flag(false)
{
	_soapy = 0;
	_cb = 0;
	_decH3 = 0;
	_decH2 = 0;
	_decH1 = 0;
	_decH0 = 0;
	_dec_poly0 = 0;
	_dec_poly1 = 0;
	_hbDecimateStages = 0;
	_readBlockSize = 1024*16;
	_readTimeOut = 100000;
	
	_dec_buffer1 = new int16_t[_readBlockSize*2];
	_dec_buffer0 = new int16_t[_readBlockSize*2];
}

RxThread::~RxThread() 
{
	Stop();
	delete _dec_buffer0;
	delete _dec_buffer1;
}

//TODO set iq translate
//for 8-16 poly: BY2_16  BY4_32 BY8_64
//for 4-16 poly: BY2_8   BY4_16 BY8_32 BY16_64
//for 2-16 poly: BY2_4   BY4_8  BY8_16 BY16_32

void RxThread::SetDecimationHb(int ratio, inputBandwidth bw)
{
	std::lock_guard<std::mutex> lock(_mtx);

	if(_decH3) {
		delete _decH3;
		_decH3 = 0;
	}
	if(_decH2) {
		delete _decH2;
		_decH2 = 0;
	}
	if(_decH1) {
		delete _decH1;
		_decH1 = 0;
	}
	if(_decH0) {
		delete _decH0;
		_decH0 = 0;
	}
	
	if(ratio == 1) { // none
		_hbDecimateStages = 0;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case INPUT_BW_DIV_4:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case INPUT_BW_DIV_8:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case INPUT_BW_DIV_16:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		case INPUT_BW_DIV_32:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			break;
		case INPUT_BW_DIV_64:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		_hbDecimateStages = 1;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case INPUT_BW_DIV_8:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case INPUT_BW_DIV_16:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case INPUT_BW_DIV_32:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		case INPUT_BW_DIV_64:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		_hbDecimateStages = 2;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case INPUT_BW_DIV_16:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			_decH2 = new HalfbandDecimator();
			_decH2->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case INPUT_BW_DIV_32:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			_decH2 = new HalfbandDecimator();
			_decH2->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case INPUT_BW_DIV_64:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			_decH2 = new HalfbandDecimator();
			_decH2->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		_hbDecimateStages = 3;
	} else {
		throw std::runtime_error("Only power of 2 ratios supported!");
	}
}

//TODO set phases
void RxThread::SetDecimationPoly(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(_mtx);
	if(_dec_poly1) {
		delete _dec_poly1;
		_dec_poly1 = 0;
	}
	if(_dec_poly0) {
		delete _dec_poly0;
		_dec_poly0 = 0;
	}

	//TODO: second polyphase for very large ratios?
	//_hbDecimateStages = 0;
	//_dec_poly1 = new PolyDecimator(0x40000000,1);

	if( decimationRatio_q28 != 0) {
		_dec_poly0 = new PolyDecimator(decimationRatio_q28, 8); //2^8 = 60dB sin at nyquist
	}
	_decimationRatio_q28 = decimationRatio_q28;
}


uint32_t RxThread::SetDecimation(double ratio, inputBandwidth bw )
{
	double ratio_poly = ratio;
	double ratio_poly_max = 8.0;
	int hb_ratio = 1;
	
	for(int i=0; i<3; i++) {
		if(ratio_poly > ratio_poly_max) {
			hb_ratio *= 2;
			ratio_poly /= 2;
		}		
	}
	
	if(ratio_poly >= 16) {
		throw std::runtime_error("Polyphase ratio too high!");
	}
	uint32_t decimationRatio_q28 = 0x10000000 * ratio_poly;
	
	SetDecimationHb(hb_ratio, bw);
	SetDecimationPoly(decimationRatio_q28);
	
	return decimationRatio_q28;
}

void RxThread::TuneDecimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(_mtx);
	
	if(_dec_poly0) {
		_dec_poly0->TuneDecimationRatio(decimationRatio_q28);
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
	if(_decH3) {
		delete _decH3;
		_decH3 = 0;
	}
	if(_decH2) {
		delete _decH2;
		_decH2 = 0;
	}
	if(_decH1) {
		delete _decH1;
		_decH1 = 0;
	}
	if(_decH0) {
		delete _decH0;
		_decH0 = 0;
	}
	if(_dec_poly1) {
		delete _dec_poly1;
		_dec_poly1 = 0;
	}
	if(_dec_poly0) {
		delete _dec_poly0;
		_dec_poly0 = 0;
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
	
	while (!_stop_flag) {
		int ret;
		if(blocking) {
			ret = _soapy->ReadRxBlocking(_dec_buffer0, _readBlockSize, _readTimeOut);
		} else {
			int8_t* buf8;
			ret = _soapy->AcqRxBuffer((int16_t**)&buf8, &handle, _readTimeOut);
			for(int i=0; i<ret; i++) {
				_dec_buffer0[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				_dec_buffer0[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}
		}
		if( ret < 0 ) {
			continue;
		}
		int n = ret;

		//int16_t* poly_buffer_p;
		int poly_buffer_idx;
		size_t poly_buffer_len;
		
		std::unique_lock<std::mutex> lock(_mtx);

		switch(_hbDecimateStages) {
		case 3:
			poly_buffer_len = _decH0->processBlock(_dec_buffer0, n, _dec_buffer1);
			poly_buffer_len = _decH1->processBlock(_dec_buffer1, poly_buffer_len, _dec_buffer0);
			poly_buffer_len = _decH2->processBlock(_dec_buffer0, poly_buffer_len, _dec_buffer1);
			//poly_buffer_p = _dec_buffer1;
			poly_buffer_idx = 1;
			break;
		case 2:
			poly_buffer_len = _decH0->processBlock(_dec_buffer0, n, _dec_buffer1);
			poly_buffer_len = _decH1->processBlock(_dec_buffer1, poly_buffer_len, _dec_buffer0);
			//poly_buffer_p = _dec_buffer0;
			poly_buffer_idx = 0;
			break;
		case 1:
			poly_buffer_len = _decH0->processBlock(_dec_buffer0, n, _dec_buffer1);
			//poly_buffer_p = _dec_buffer1;
			poly_buffer_idx = 1;
			break;
		default:
			poly_buffer_len = n;
			//poly_buffer_p = _dec_buffer0;
			poly_buffer_idx = 0;
			if(_dec_poly1) {
				poly_buffer_len = _dec_poly1->processBlock(_dec_buffer0, n, _dec_buffer1);
				//poly_buffer_p = _dec_buffer1;
				poly_buffer_idx = 1;
			}
		}

		int16_t* out_buffer_p;
		size_t out_buffer_len;
		if(poly_buffer_idx == 0) {
			if(_dec_poly0) {
				out_buffer_len = _dec_poly0->processBlock(_dec_buffer0, poly_buffer_len, _dec_buffer1);
				out_buffer_p = _dec_buffer1;
			} else {
				out_buffer_len = poly_buffer_len;
				out_buffer_p = _dec_buffer0;
			}
		} else {
			if(_dec_poly0) {
				out_buffer_len = _dec_poly0->processBlock(_dec_buffer1, poly_buffer_len, _dec_buffer0);
				out_buffer_p = _dec_buffer0;
			} else {
				out_buffer_len = poly_buffer_len;
				out_buffer_p = _dec_buffer1;
			}
		}
		lock.unlock();
		
		//_cb->ReceiverCallbackFn(buf, n);
		_cb->ReceiverCallbackFn(out_buffer_p, out_buffer_len);

		if(!blocking) {
			_soapy->RelRxBuffer(handle);
		}
	}

	_soapy->StopRx();
}

}