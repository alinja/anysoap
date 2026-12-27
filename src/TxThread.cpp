#include <iostream>
#include <chrono>
#include <anysoap/TxThread.hpp>
#include "utils.hpp"

namespace anysoap {

TxThread::TxThread(size_t block_size) : 
	m_stop_flag(false)
{
	m_soapy = 0;
	m_cb = 0;
	m_dec_h3 = 0;
	m_dec_h2 = 0;
	m_dec_h1 = 0;
	m_dec_h0 = 0;
	m_int_poly0 = 0;
	m_dec_poly1 = 0;
	m_comp = 0;
	m_iq_mod = 0;

	m_hb_decimate_stages = 0;
	m_decimation_ratio_q28 = 0x10000000;
	if(block_size == 0)
		throw std::invalid_argument("TxThread::TxThread: invalid block_size");
	m_block_size = block_size;
	m_callback_size = block_size;
	m_read_time_out = 100000;
	
	m_dec_buffer1 = new int16_t[m_block_size*2];
	m_dec_buffer0 = new int16_t[m_block_size*2];
}

TxThread::~TxThread() 
{
	stop();
	delete[] m_dec_buffer0;
	delete[] m_dec_buffer1;
}

/*void TxThread::set_compensator(bool dc)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(m_comp) {
		delete m_comp;
		m_comp = 0;
	}

	if(dc) {
		m_comp = new IqCompensator;
	}
}*/

// Shift frequency at output rate
void TxThread::set_frequency_shift(double shift_normalized)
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

/*void TxThread::set_decimation_hb(int ratio, UsableBw bw)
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
	
	if(ratio == 1) { // none
		m_hb_decimate_stages = 0;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case UsableBw::InFsDiv4:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv8:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv32_Att55dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv64_Att70dB);
			break;
		default:
			throw std::runtime_error("TxThread::set_decimation_hb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 1;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case UsableBw::InFsDiv8:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv8_Att65dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv16_Att85dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv32_Att55dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv32_Att55dB);
			break;
		default:
			throw std::runtime_error("TxThread::set_decimation_hb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 2;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case UsableBw::InFsDiv16:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv16_Att85dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv8_Att65dB);
			m_dec_h2 = new HalfbandDecimator();
			m_dec_h2->set_mode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv32:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv32_Att55dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv16_Att85dB);
			m_dec_h2 = new HalfbandDecimator();
			m_dec_h2->set_mode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv64:
			m_dec_h0 = new HalfbandDecimator();
			m_dec_h0->set_mode(HbMode::InFsDiv64_Att70dB);
			m_dec_h1 = new HalfbandDecimator();
			m_dec_h1->set_mode(HbMode::InFsDiv32_Att55dB);
			m_dec_h2 = new HalfbandDecimator();
			m_dec_h2->set_mode(HbMode::InFsDiv16_Att85dB);
			break;
		default:
			throw std::runtime_error("TxThread::set_decimation_hb: unsupported bandwidth");
		}
		m_hb_decimate_stages = 3;
	} else {
		throw std::runtime_error("TxThread::set_decimation_hb: only power-of-2 ratios are supported");
	}
}*/

// TODO(tx): set phases
void TxThread::set_interpolation_poly(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	uint32_t min_decimation = static_cast<uint32_t>(((0x1000 + m_block_size - 1) / m_block_size) * 0x10000);
	if(decimationRatio_q28 < min_decimation || decimationRatio_q28 > 0x10000000)
		throw std::invalid_argument("TxThread::set_interpolation_poly: invalid decimationRatio_q28");

	m_callback_size = m_block_size*(decimationRatio_q28>>16)/0x1000;
	if(m_callback_size < 1) { //should never be triggered
		m_callback_size = 1;
		throw std::invalid_argument("TxThread::set_interpolation_poly: invalid callback block size");
	}

	if(m_dec_poly1) {
		delete m_dec_poly1;
		m_dec_poly1 = 0;
	}
	if(m_int_poly0) {
		delete m_int_poly0;
		m_int_poly0 = 0;
	}

	// TODO(tx): second polyphase for very large ratios?
	//m_hb_decimate_stages = 0;
	//m_dec_poly1 = new PolyDecimator(0x40000000,1);

	int phase_bits = 8;
	if(decimationRatio_q28 < 0x00100000 )
		phase_bits = 10;
	if( decimationRatio_q28 != 0) {
		m_int_poly0 = new PolyInterpolator(decimationRatio_q28, phase_bits); //2^8 = 60dB sin at nyquist
	}
	m_decimation_ratio_q28 = decimationRatio_q28;
}

// Changing filters during streaming is not atomic
uint32_t TxThread::set_interpolation(double ratio, UsableBw bw )
{
	if(!std::isfinite(ratio) || ratio < 1.0 || ratio > m_block_size) //sanity check
		throw std::invalid_argument("TxThread::set_interpolation: invalid ratio");
	double ratio_poly = ratio;
	//double ratio_poly_max = 8.0;
	int hb_ratio = 1;
	
	//Tx interpolation filter size doesn't scale with ratio, so no acute need for halfband filters for high ratios.
	/*for(int i=0; i<3; i++) {
		if(ratio_poly > ratio_poly_max) {
			hb_ratio *= 2;
			ratio_poly /= 2;
		}		
	}*/
	
	/*if(ratio_poly >= 16) {
		throw std::runtime_error("TxThread::set_interpolation: polyphase ratio too high");
	}*/
	//PolyInterpolator takes interpolation ratio in decimationRatio_q28 format
	uint32_t decimationRatio_q28 = 0x10000000 / ratio_poly;
	
	bw=bw;
	//set_decimation_hb(hb_ratio, bw);
	set_interpolation_poly(decimationRatio_q28);

	std::cout << "TxThread::set_interpolation() hb_ratio = " << hb_ratio << " decimationRatio_q28 = " << (double)decimationRatio_q28/0x10000000 << std::endl;

	return decimationRatio_q28;
}
/*
void TxThread::tune_decimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	
	if(m_int_poly0) {
		m_int_poly0->tune_decimation_ratio(decimationRatio_q28);
	}
}
*/
void TxThread::start(Soapy *soapy, TxCallbackIf* cb)
{
	if(!soapy) {
		throw std::invalid_argument("TxThread::start: soapy is null");
	}
	if(!cb) {
		throw std::invalid_argument("TxThread::start: callback is null");
	}

	//std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lock(m_mtx_thread);
	if(m_soapy) {
		throw std::runtime_error("TxThread::start: already started");
	}
	m_stop_flag = false; // stop() leaves it set, so a restart needs it cleared
	m_soapy = soapy;
	m_cb = cb;
	m_worker = std::thread(&TxThread::worker_function, this);

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_tx";
	pthread_setname_np(handle, threadName);
}

void TxThread::stop()
{
	//m_stop_flag = true;
	{
		//std::unique_lock<std::mutex> lock(m_mtx);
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
	if(m_int_poly0) {
		delete m_int_poly0;
		m_int_poly0 = 0;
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
void TxThread::worker_function()
{
	try {
		worker_loop();
	}
	catch (const std::exception& ex) {
		std::cerr << "TxThread: worker stopped: " << ex.what() << std::endl;
	}
	catch (...) {
		std::cerr << "TxThread: worker stopped: unknown error" << std::endl;
	}

	// Leave the stream inactive when the loop ended by an error. Harmless when it already was stopped.
	m_soapy->stop_tx();
}

void TxThread::worker_loop()
{
	const int blocking = 1; //zero copy helps <10% on hackrf, rtlsdr
	//size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	//size_t buf_len =_blockSize;
	size_t buf_len, buf_len_orig;
	uint32_t m_decimation_ratio_q28_orig;

	m_soapy->start_tx();
	
	while(!m_stop_flag) {
		{
			// TODO(tx): size/allocation approach
			std::unique_lock<std::mutex> lock(m_mtx);
			buf_len_orig = m_callback_size;
			m_decimation_ratio_q28_orig = m_decimation_ratio_q28;
		}
		// TODO(tx): ratio may change here, buf_len might become invalid; not supported fully yet, may glitch
		// TODO(tx): define error interface from callback
		// TODO(tx): maybe an additional push style interface too
		//std::cout << "buf_len = " << buf_len << std::endl;
		int flags = 0;
		long long timeNs = 0;
		buf_len = m_cb->anysoap_tx_callback(bufs[buf_idx], buf_len_orig, flags, timeNs);

		std::unique_lock<std::mutex> lock(m_mtx);

		if(buf_len > buf_len_orig)
			buf_len = buf_len_orig;

		if(m_decimation_ratio_q28 != m_decimation_ratio_q28_orig)
			continue; // memory safety check

		/*if(m_comp) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_comp->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}*/


		/*switch(m_hb_decimate_stages) {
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
			if(m_dec_poly1) {
				buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
				buf_len = m_dec_poly1->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
			}
		}*/

		if(m_int_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_int_poly0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(m_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_iq_mod->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		//std::cout << "buf_len2 = " << buf_len << std::endl;
		
		//save_iq_int16_to_octave("trans.txt", bufs[buf_idx], buf_len);
		int ret;
		if(blocking) {
			ret = m_soapy->write_tx_blocking(bufs[buf_idx], buf_len, m_read_time_out, flags, timeNs);
		} else {
			/*int8_t* buf8;
			ret = m_soapy->acq_rx_buffer((int16_t**)&buf8, &handle, m_read_time_out);
			for(int i=0; i<ret; i++) {
				m_dec_buffer1[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				m_dec_buffer1[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}*/
		}
		if(ret < 0 || static_cast<size_t>(ret) != buf_len) {
			//std::cerr << "TX Error or Underflow: " << status << std::endl;
		}

		if(!blocking) {
			//m_soapy->rel_rx_buffer(handle);
		}
	}
}

}