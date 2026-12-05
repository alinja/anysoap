#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread(size_t block_size) :
	m_stop_flag(false)
{
	m_soapy = 0;
	m_cb = 0;
	m_decH3 = 0;
	m_decH2 = 0;
	m_decH1 = 0;
	m_decH0 = 0;
	m_dec_poly0 = 0;
	m_dec_poly1 = 0;
	m_comp = 0;
	m_iq_mod = 0;
	m_test0 = 0;

	m_hbDecimateStages = 0;
	m_decimationRatio_q28 = 0x10000000;
	m_readBlockSize = block_size;
	m_readTimeOut = 100000;
	
	m_dec_buffer1 = new int16_t[m_readBlockSize*2];
	m_dec_buffer0 = new int16_t[m_readBlockSize*2];
}

RxThread::~RxThread() 
{
	Stop();
	delete[] m_dec_buffer0;
	delete[] m_dec_buffer1;
}

void RxThread::SetCompensator(bool dc)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(m_comp) {
		delete m_comp;
		m_comp = 0;
	}

	if(dc) {
		m_comp = new IqCompensator;
	}
}

// Shift frequency at input rate
void RxThread::SetFrequencyShift(double shift_normalized)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(m_iq_mod) {
		delete m_iq_mod;
		m_iq_mod = 0;
	}

	m_iq_mod = new IqModulator(shift_normalized);
}


//for 8-16 poly: BY2_16  BY4_32 BY8_64
//for 4-16 poly: BY2_8   BY4_16 BY8_32 BY16_64
//for 2-16 poly: BY2_4   BY4_8  BY8_16 BY16_32

void RxThread::SetDecimationHb(int ratio, UsableBw bw)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(m_decH3) {
		delete m_decH3;
		m_decH3 = 0;
	}
	if(m_decH2) {
		delete m_decH2;
		m_decH2 = 0;
	}
	if(m_decH1) {
		delete m_decH1;
		m_decH1 = 0;
	}
	if(m_decH0) {
		delete m_decH0;
		m_decH0 = 0;
	}
	// The stages are gone: if the setup below throws, the worker must not be left using them
	m_hbDecimateStages = 0;
	
	if(ratio == 1) { // none
		m_hbDecimateStages = 0;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case UsableBw::InFsDiv4:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case UsableBw::InFsDiv8:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 1;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case UsableBw::InFsDiv8:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 2;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 3;
	} else if(ratio == 16) { // BY16
		switch(bw) {
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			m_decH3 = new HalfbandDecimator();
			m_decH3->SetMode(HB_INPUT_BW_DIV_4_ATTN70);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HB_INPUT_BW_DIV_64_ATTN70);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HB_INPUT_BW_DIV_32_ATTN60);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HB_INPUT_BW_DIV_16_ATTN90);
			m_decH3 = new HalfbandDecimator();
			m_decH3->SetMode(HB_INPUT_BW_DIV_8_ATTN65);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 4;
	} else {
		throw std::runtime_error("Only power of 2 ratios supported!");
	}
}

//TODO set phases
void RxThread::SetDecimationPoly(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_dec_poly1) {
		delete m_dec_poly1;
		m_dec_poly1 = 0;
	}
	if(m_dec_poly0) {
		delete m_dec_poly0;
		m_dec_poly0 = 0;
	}

	//TODO: second polyphase for very large ratios?
	//m_hbDecimateStages = 0;
	//m_dec_poly1 = new PolyDecimator(0x40000000,1);
	m_test0=0;
	if( decimationRatio_q28 != 0) {
		m_dec_poly0 = new PolyDecimator(decimationRatio_q28, 8); //2^8 = 60dB sin at nyquist
		//m_test0 = new PolyInterpolator(0x0f000570, 8);//TODO
	}
	m_decimationRatio_q28 = decimationRatio_q28;
}


uint32_t RxThread::SetDecimation(double ratio, UsableBw bw )
{
	double ratio_poly = ratio;
	double ratio_poly_max = 8.0;
	int hb_ratio = 1;

	// Using Half-band filters don't help much for cpu usage in practice,
	// so add them only to support large ratios without excessively long poly filter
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

// For fast fine-tuning without filter update
void RxThread::TuneDecimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	
	if(m_dec_poly0) {
		m_dec_poly0->TuneDecimationRatio(decimationRatio_q28);
	}
}

void RxThread::Start(Soapy *soapy, RxCallbackIf* cb)
{
	if(!soapy) {
		throw std::invalid_argument("RxThread::Start: soapy is null");
	}
	if(!cb) {
		throw std::invalid_argument("RxThread::Start: callback is null");
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_soapy) {
		throw std::runtime_error("Already started");
	}
	m_stop_flag = false; // Stop() leaves it set, so a restart needs it cleared
	m_soapy = soapy;
	m_cb = cb;
	m_worker = std::thread(&RxThread::workerFunction, this);

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_rx";
	pthread_setname_np(handle, threadName);
}

void RxThread::Stop()
{
	m_stop_flag = true;
	{
		std::unique_lock<std::mutex> lock(m_mtx);

		if (m_worker.joinable()) {
			lock.unlock();
			m_worker.join();
		}
	}
	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_decH3) {
		delete m_decH3;
		m_decH3 = 0;
	}
	if(m_decH2) {
		delete m_decH2;
		m_decH2 = 0;
	}
	if(m_decH1) {
		delete m_decH1;
		m_decH1 = 0;
	}
	if(m_decH0) {
		delete m_decH0;
		m_decH0 = 0;
	}
	if(m_dec_poly1) {
		delete m_dec_poly1;
		m_dec_poly1 = 0;
	}
	if(m_dec_poly0) {
		delete m_dec_poly0;
		m_dec_poly0 = 0;
	}
	if(m_iq_mod) {
		delete m_iq_mod;
		m_iq_mod = 0;
	}
	if(m_comp) {
		delete m_comp;
		m_comp = 0;
	}
	m_soapy = 0;
	m_cb = 0;
}

// Entry point of the worker thread. An exception must never leave a thread (it would terminate the
// process), so failures such as a stream that was not set up, a refused activation or a device closed
// under the running thread end the worker here. They are reported on stderr, and Stop() still joins.
void RxThread::workerFunction()
{
	try {
		workerLoop();
	}
	catch (const std::exception& ex) {
		std::cerr << "RxThread: worker stopped: " << ex.what() << std::endl;
	}
	catch (...) {
		std::cerr << "RxThread: worker stopped: unknown error" << std::endl;
	}

	// Leave the stream inactive when the loop ended by an error. Harmless when it already was stopped.
	m_soapy->StopRx();
}

void RxThread::workerLoop()
{
	const int blocking = 1; //zero copy helps <10% on harckrf, rtlsdr
	size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len;

	m_soapy->StartRx();
	
	while (!m_stop_flag) {
		int ret;
		if(blocking) {
			ret = m_soapy->ReadRxBlocking(bufs[buf_idx], m_readBlockSize, m_readTimeOut);
		} else {
			int8_t* buf8;
			ret = m_soapy->AcqRxBuffer((int16_t**)&buf8, &handle, m_readTimeOut);
			for(int i=0; i<ret; i++) {
				m_dec_buffer1[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				m_dec_buffer1[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}
		}
		if( ret < 0 ) {
			continue;
		}
		buf_len = static_cast<size_t>(ret);

		std::unique_lock<std::mutex> lock(m_mtx);

		if(m_comp) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_comp->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(m_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_iq_mod->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		switch(m_hbDecimateStages) {
		case 4:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH3->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 3:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 2:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 1:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_decH0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		default:
			if(m_dec_poly1) {
				buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
				buf_len = m_dec_poly1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			}
		}

		if(m_dec_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_poly0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		if(m_test0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_test0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		
		//m_cb->AnysoapRxCallback(buf, n);
		m_cb->AnysoapRxCallback(bufs[buf_idx], buf_len);

		if(!blocking) {
			m_soapy->RelRxBuffer(handle);
		}
	}
}

}