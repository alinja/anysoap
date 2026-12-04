#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread(int block_size) :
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
	_comp = 0;
	_iq_mod = 0;

	_hbDecimateStages = 0;
	_readBlockSize = block_size;
	_readTimeOut = 100000;
	
	_dec_buffer1 = new int16_t[_readBlockSize*2];
	_dec_buffer0 = new int16_t[_readBlockSize*2];
}

RxThread::~RxThread() 
{
	Stop();
	delete[] _dec_buffer0;
	delete[] _dec_buffer1;
}

void RxThread::SetCompensator(bool dc)
{
	std::lock_guard<std::mutex> lock(_mtx);

	if(_comp) {
		delete _comp;
		_comp = 0;
	}

	if(dc) {
		_comp = new IqCompensator;
	}
}

//TODO set iq translate
void RxThread::SetModulation(double freq_normalized)
{
	std::lock_guard<std::mutex> lock(_mtx);

	if(_iq_mod) {
		delete _iq_mod;
		_iq_mod = 0;
	}

	_iq_mod = new IqModulator(freq_normalized);
}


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
	} else if(ratio == 16) { // BY16
		switch(bw) {
		case INPUT_BW_DIV_32:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			_decH2 = new HalfbandDecimator();
			_decH2->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			_decH3 = new HalfbandDecimator();
			_decH3->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case INPUT_BW_DIV_64:
			_decH0 = new HalfbandDecimator();
			_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			_decH1 = new HalfbandDecimator();
			_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			_decH2 = new HalfbandDecimator();
			_decH2->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			_decH3 = new HalfbandDecimator();
			_decH3->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		_hbDecimateStages = 4;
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
	_test0=0;
	if( decimationRatio_q28 != 0) {
		_dec_poly0 = new PolyDecimator(decimationRatio_q28, 8); //2^8 = 60dB sin at nyquist
		//_test0 = new PolyInterpolator(0x0f000570, 8);//TODO
	}
	_decimationRatio_q28 = decimationRatio_q28;
}


uint32_t RxThread::SetDecimation(double ratio, inputBandwidth bw )
{
	double ratio_poly = ratio;
	double ratio_poly_max = 8.0;
	int hb_ratio = 1;
	
	for(int i=0; i<4; i++) {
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
	
	//std::cout << "RxThread::SetDecimation() hb_ratio = " << hb_ratio << " decimationRatio_q28 = " << (double)decimationRatio_q28/0x10000000 << std::endl;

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

	pthread_t handle = _worker.native_handle();
	const char* threadName = "anysoap_rx";
	pthread_setname_np(handle, threadName);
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
	if(_iq_mod) {
		delete _iq_mod;
		_iq_mod = 0;
	}
	if(_comp) {
		delete _comp;
		_comp = 0;
	}
	_soapy = 0;
	_cb = 0;
}

void RxThread::workerFunction()
{
	const int blocking = 1; //zero copy helps <10% on harckrf, rtlsdr
	size_t handle;
	int16_t* bufs[2] = {_dec_buffer0, _dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len;

	_soapy->StartRx();
	
	while (!_stop_flag) {
		int ret;
		if(blocking) {
			ret = _soapy->ReadRxBlocking(bufs[buf_idx], _readBlockSize, _readTimeOut);
		} else {
			int8_t* buf8;
			ret = _soapy->AcqRxBuffer((int16_t**)&buf8, &handle, _readTimeOut);
			for(int i=0; i<ret; i++) {
				_dec_buffer1[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				_dec_buffer1[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}
		}
		if( ret < 0 ) {
			continue;
		}
		buf_len = ret;

		std::unique_lock<std::mutex> lock(_mtx);

		if(_comp) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _comp->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _iq_mod->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		switch(_hbDecimateStages) {
		case 4:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH3->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 3:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 2:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 1:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		default:
			if(_dec_poly1) {
				buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
				buf_len = _dec_poly1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			}
		}

		if(_dec_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _dec_poly0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		if(_test0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = _test0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		
		//_cb->AnysoapRxCallback(buf, n);
		_cb->AnysoapRxCallback(bufs[buf_idx], buf_len);

		if(!blocking) {
			_soapy->RelRxBuffer(handle);
		}
	}

	_soapy->StopRx();
}

}