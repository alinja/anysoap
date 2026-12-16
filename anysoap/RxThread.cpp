#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

RxThread::RxThread(size_t block_size) :
	m_stop_flag(false)
{
	m_soapy = 0;
	m_cb = 0;
	m_dec_h3 = 0;
	m_dec_h2 = 0;
	m_dec_h1 = 0;
	m_dec_h0 = 0;
	m_dec_poly0 = 0;
	m_dec_poly1 = 0;
	m_comp = 0;
	m_iq_mod = 0;
	m_test0 = 0;

	m_hb_decimate_stages = 0;
	m_decimation_ratio_q28 = 0x10000000;
	m_read_block_size = block_size;
	m_read_time_out = 100000;
	
	m_dec_buffer1 = new int16_t[m_read_block_size*2];
	m_dec_buffer0 = new int16_t[m_read_block_size*2];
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

	if(m_dec_h3) {
		delete m_dec_h3;
		m_dec_h3 = 0;
	}
	if(m_dec_h2) {
		delete m_dec_h2;
		m_dec_h2 = 0;
	}
	if(m_dec_h1) {
		delete m_dec_h1;
		m_dec_h1 = 0;
	}
	if(m_dec_h0) {
		delete m_dec_h0;
		m_dec_h0 = 0;
	}
	// The stages are gone: if the setup below throws, the worker must not be left using them
	m_hb_decimate_stages = 0;
	
	if(ratio == 1) { // none
		m_hb_decimate_stages = 0;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case UsableBw::InFsDiv4:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv8:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			break;
		default:
			throw std::runtime_error("RxThread::SetDecimationHb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 1;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case UsableBw::InFsDiv8:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			break;
		default:
			throw std::runtime_error("RxThread::SetDecimationHb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 2;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		default:
			throw std::runtime_error("RxThread::SetDecimationHb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 3;
	} else if(ratio == 16) { // BY16
		switch(bw) {
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			m_dec_h3 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att55dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h3 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		default:
			throw std::runtime_error("RxThread::SetDecimationHb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 4;
	} else {
		throw std::runtime_error("RxThread::SetDecimationHb: only power-of-2 ratios are supported");
	}
}

// TODO(rx): set phases
// Set ratio or 0 for no polyphase decimator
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

	// TODO(rx): second polyphase for very large ratios?
	//m_hb_decimate_stages = 0;
	//m_dec_poly1 = new PolyDecimator(0x40000000,1);
	m_test0=0;
	if( decimationRatio_q28 != 0) {
		m_dec_poly0 = new PolyDecimator(decimationRatio_q28, 8); //2^8 = 60dB sin at nyquist
		//m_test0 = new PolyInterpolator(0x0f000570, 8); // TODO(rx): second polyphase stage
	}
	m_decimation_ratio_q28 = decimationRatio_q28;
}

// Changing filters during streaming is not atomic
uint32_t RxThread::SetDecimation(double ratio, UsableBw bw, BwSpec spec)
{
	(void)spec;
	if(!std::isfinite(ratio) || ratio < 1.0)
		throw std::runtime_error("RxThread::SetDecimation: invalid polyphase ratio");

	// Using Half-band filters don't help much for cpu usage in practice,
	// so add them only to support large ratios without excessively long poly filter
	double ratio_poly = ratio;
	double ratio_poly_max = 8.0;
	int hb_ratio = 1;
	for(int i=0; i<4; i++) {
		if(ratio_poly > ratio_poly_max) {
			hb_ratio *= 2;
			ratio_poly /= 2;
		}		
	}
	// Polyphase filter length grows with ratio, so a sanity check here
	if(ratio_poly > 15.0) {
		throw std::runtime_error("RxThread::SetDecimation: polyphase ratio too high");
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

	std::lock_guard<std::mutex> lock(m_mtx_thread);
	if(m_soapy) {
		throw std::runtime_error("RxThread::Start: already started");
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
	{
		std::unique_lock<std::mutex> lock(m_mtx_thread);
		m_stop_flag = true;

		if(m_worker.joinable()) {
			//lock.unlock();
			m_worker.join();
			m_soapy = 0;
			m_cb = 0;
		}
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	m_hb_decimate_stages = 0;
	if(m_dec_h3) {
		delete m_dec_h3;
		m_dec_h3 = 0;
	}
	if(m_dec_h2) {
		delete m_dec_h2;
		m_dec_h2 = 0;
	}
	if(m_dec_h1) {
		delete m_dec_h1;
		m_dec_h1 = 0;
	}
	if(m_dec_h0) {
		delete m_dec_h0;
		m_dec_h0 = 0;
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
	const int blocking = 1; //zero copy helps <10% on hackrf, rtlsdr
	size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len;

	m_soapy->StartRx();
	
	while(!m_stop_flag) {
		int ret;
		int flags = 0;
		long long timeNs = 0;
		if(blocking) {
			ret = m_soapy->ReadRxBlocking(bufs[buf_idx], m_read_block_size, m_read_time_out, flags, timeNs);
		} else {
			int8_t* buf8;
			ret = m_soapy->AcqRxBuffer((int16_t**)&buf8, &handle, m_read_time_out, flags, timeNs);
			for(int i=0; i<ret; i++) {
				m_dec_buffer1[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				m_dec_buffer1[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}
		}
		if( ret < 0 || (size_t)ret > m_read_block_size) {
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

		switch(m_hb_decimate_stages) {
		case 4:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h3->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 3:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h2->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 2:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 1:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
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
		m_cb->AnysoapRxCallback(bufs[buf_idx], buf_len, flags, timeNs);

		if(!blocking) {
			m_soapy->RelRxBuffer(handle);
		}
	}
}

}