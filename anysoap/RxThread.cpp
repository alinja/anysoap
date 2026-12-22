#include <algorithm>
#include <cmath>
#include <iostream>
#include <chrono>
#include "RxThread.hpp"

namespace anysoap {

namespace {

constexpr double kQ28Unit = 0x10000000;

int poly_phase_bits_for_ratio(uint32_t decimationRatio_q28)
{
	int phase_bits = 8; //TODO this logic would probably be better in PolyDecimator logic
	if(decimationRatio_q28<0x60000000)
		phase_bits = 10;
	if(decimationRatio_q28<0x1c000000)
		phase_bits = 11;
	return phase_bits;
}

int max_halfband_ratio_for_bw(UsableBw bw)
{
	switch(bw) {
	case UsableBw::InFsDiv4: return 2;
	case UsableBw::InFsDiv8: return 4;
	case UsableBw::InFsDiv16: return 8;
	case UsableBw::InFsDiv32: return 16;
	case UsableBw::InFsDiv64: return 16;
	}
	return 1;
}

}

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
	stop();
	delete[] m_dec_buffer0;
	delete[] m_dec_buffer1;
}

void RxThread::set_compensator(bool dc)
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
void RxThread::set_frequency_shift(double shift_normalized)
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

void RxThread::set_decimation_hb(int ratio, UsableBw bw)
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
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			break;
		default:
			throw std::runtime_error("RxThread::set_decimation_hb: unsupported bandwidth");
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
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			break;
		default:
			throw std::runtime_error("RxThread::set_decimation_hb: unsupported bandwidth");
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
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		default:
			throw std::runtime_error("RxThread::set_decimation_hb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 3;
	} else if(ratio == 16) { // BY16
		switch(bw) {
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			m_dec_h3 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			m_dec_h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			m_dec_h3 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		default:
			throw std::runtime_error("RxThread::set_decimation_hb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 4;
	} else {
		throw std::runtime_error("RxThread::set_decimation_hb: only power-of-2 ratios are supported");
	}
}

// Configure the integer pre-decimation stage, or 0 for none. Leaves the fractional stage untouched.
void RxThread::set_decimation_poly_i(int ratio)
{
	if(ratio < 0 || ratio > 15) {
		throw std::invalid_argument("RxThread::set_decimation_poly_i: ratio invalid");
	}

	PolyDecimator* dec_poly1 = 0;
	if(ratio != 0) {
		uint32_t decimationRatio_q28 = static_cast<uint32_t>(ratio) * 0x10000000u;
		dec_poly1 = new PolyDecimator(decimationRatio_q28, 1);
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_dec_poly1) {
		delete m_dec_poly1;
	}
	m_dec_poly1 = dec_poly1;
}

// Set ratio or 0 for no fractional polyphase decimator. Leaves the integer pre-stage untouched.
void RxThread::set_decimation_poly(uint32_t decimationRatio_q28)
{
	PolyDecimator* dec_poly0 = 0;
	if( decimationRatio_q28 != 0) {
		int phase_bits = poly_phase_bits_for_ratio(decimationRatio_q28);
		dec_poly0 = new PolyDecimator(decimationRatio_q28, phase_bits); //2^8 = 60dB sin at nyquist
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	delete m_dec_poly0;
	m_dec_poly0 = dec_poly0;
	m_test0=0;
	m_decimation_ratio_q28 = decimationRatio_q28;
}

// Changing filters during streaming is not atomic
uint32_t RxThread::set_decimation(double ratio, UsableBw bw, BwSpec spec)
{
	(void)spec;
	if(!std::isfinite(ratio) || ratio < 1.0)
		throw std::runtime_error("RxThread::set_decimation: invalid polyphase ratio");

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

	int max_hb_ratio = max_halfband_ratio_for_bw(bw);
	if(hb_ratio > max_hb_ratio) {
		hb_ratio = max_hb_ratio;
		ratio_poly = ratio / hb_ratio;
	}

	uint32_t poly1_decimation_ratio_q28 = 0;
	uint32_t poly0_decimation_ratio_q28 = 0;
	bool two_stage = false;
	if(ratio_poly > 15.0) {
		if(ratio_poly > 15.0 * 15.0) {
			throw std::runtime_error("RxThread::set_decimation: polyphase ratio too high");
		}
		int n = std::min(15, static_cast<int>(std::floor(ratio_poly / 1.5)));
		while(n > 1 && ratio_poly / n < 1.5) {
			n--;
		}
		if(n < 2 || n > 15) {
			throw std::runtime_error("RxThread::set_decimation: polyphase ratio too high");
		}
		double r = ratio_poly / n;
		if(r < 1.5 || r > 15.0) {
			throw std::runtime_error("RxThread::set_decimation: polyphase ratio too high");
		}
		long long r_q28 = std::llround(r * kQ28Unit);
		if(r_q28 < 0x18000000LL || r_q28 > 0xf0000000LL) {
			throw std::runtime_error("RxThread::set_decimation: polyphase ratio too high");
		}
		poly1_decimation_ratio_q28 = static_cast<uint32_t>(n) * 0x10000000u;
		poly0_decimation_ratio_q28 = static_cast<uint32_t>(r_q28);
		two_stage = true;
	} else {
		const double q28 = kQ28Unit * ratio_poly;
		if(q28 > static_cast<double>(0xf0000000u)) {
			throw std::runtime_error("RxThread::set_decimation: polyphase ratio too high");
		}
		poly0_decimation_ratio_q28 = static_cast<uint32_t>(q28);
	}

	set_decimation_hb(hb_ratio, bw);

	PolyDecimator* new_poly1 = 0;
	PolyDecimator* new_poly0 = 0;
	try {
		if(two_stage) {
			new_poly1 = new PolyDecimator(poly1_decimation_ratio_q28, 1);
		}
		int phase_bits = poly_phase_bits_for_ratio(poly0_decimation_ratio_q28);
		new_poly0 = new PolyDecimator(poly0_decimation_ratio_q28, phase_bits);
	} catch(...) {
		delete new_poly1;
		throw;
	}

	{
		std::lock_guard<std::mutex> lock(m_mtx);
		delete m_dec_poly1;
		m_dec_poly1 = new_poly1;
		delete m_dec_poly0;
		m_dec_poly0 = new_poly0;
		m_test0 = 0;
		m_decimation_ratio_q28 = poly0_decimation_ratio_q28;
	}

	//std::cout << "RxThread::set_decimation() hb_ratio = " << hb_ratio << " decimationRatio_q28 = " << (double)poly0_decimation_ratio_q28/0x10000000 << std::endl;

	return two_stage ? 0 : poly0_decimation_ratio_q28;
}

// For fast fine-tuning without filter update
void RxThread::tune_decimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	
	if(m_dec_poly1) {
		throw std::runtime_error("RxThread::tune_decimation: cannot tune with integer polyphase stage configured");
	}
	if(m_dec_poly0) {
		m_dec_poly0->tune_decimation_ratio(decimationRatio_q28);
	}
}

void RxThread::start(Soapy *soapy, RxCallbackIf* cb)
{
	if(!soapy) {
		throw std::invalid_argument("RxThread::start: soapy is null");
	}
	if(!cb) {
		throw std::invalid_argument("RxThread::start: callback is null");
	}

	std::lock_guard<std::mutex> lock(m_mtx_thread);
	if(m_soapy) {
		throw std::runtime_error("RxThread::start: already started");
	}
	m_stop_flag = false; // stop() leaves it set, so a restart needs it cleared
	m_soapy = soapy;
	m_cb = cb;
	m_worker = std::thread(&RxThread::worker_function, this);

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_rx";
	pthread_setname_np(handle, threadName);
}

void RxThread::stop()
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
// under the running thread end the worker here. They are reported on stderr, and stop() still joins.
void RxThread::worker_function()
{
	try {
		worker_loop();
	}
	catch (const std::exception& ex) {
		std::cerr << "RxThread: worker stopped: " << ex.what() << std::endl;
	}
	catch (...) {
		std::cerr << "RxThread: worker stopped: unknown error" << std::endl;
	}

	// Leave the stream inactive when the loop ended by an error. Harmless when it already was stopped.
	m_soapy->stop_rx();
}

void RxThread::worker_loop()
{
	const int blocking = 1; //zero copy helps <10% on hackrf, rtlsdr
	size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len;

	m_soapy->start_rx();
	
	while(!m_stop_flag) {
		int ret;
		int flags = 0;
		long long timeNs = 0;
		if(blocking) {
			ret = m_soapy->read_rx_blocking(bufs[buf_idx], m_read_block_size, m_read_time_out, flags, timeNs);
		} else {
			int8_t* buf8;
			ret = m_soapy->acq_rx_buffer((int16_t**)&buf8, &handle, m_read_time_out, flags, timeNs);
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
			buf_len = m_comp->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(m_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_iq_mod->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		switch(m_hb_decimate_stages) {
		case 4:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h2->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h3->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 3:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h2->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 2:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h1->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		case 1:
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_h0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			break;
		default:
			break;
		}

		if(m_dec_poly1) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_poly1->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		if(m_dec_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_dec_poly0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		if(m_test0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_test0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		
		//m_cb->anysoap_rx_callback(buf, n);
		m_cb->anysoap_rx_callback(bufs[buf_idx], buf_len, flags, timeNs);

		if(!blocking) {
			m_soapy->rel_rx_buffer(handle);
		}
	}
}

}