#include <iostream>
#include <chrono>
#include "TxThread.hpp"
#include "utils.hpp"

namespace anysoap {

TxThread::TxThread(size_t block_size) : 
	m_stop_flag(false)
{
	m_soapy = 0;
	m_cb = 0;
	m_decH3 = 0;
	m_decH2 = 0;
	m_decH1 = 0;
	m_decH0 = 0;
	m_int_poly0 = 0;
	m_dec_poly1 = 0;
	m_comp = 0;
	m_iq_mod = 0;

	m_hbDecimateStages = 0;
	m_decimationRatio_q28 = 0x10000000;
	if(block_size == 0)
		throw std::invalid_argument("TxThread::TxThread: invalid block_size");
	m_blockSize = block_size;
	m_CallbackSize = block_size;
	m_readTimeOut = 100000;
	
	m_dec_buffer1 = new int16_t[m_blockSize*2];
	m_dec_buffer0 = new int16_t[m_blockSize*2];
}

TxThread::~TxThread() 
{
	Stop();
	delete[] m_dec_buffer0;
	delete[] m_dec_buffer1;
}

/*void TxThread::SetCompensator(bool dc)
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
void TxThread::SetFrequencyShift(double shift_normalized)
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

/*void TxThread::SetDecimationHb(int ratio, UsableBw bw)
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
	
	if(ratio == 1) { // none
		m_hbDecimateStages = 0;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case UsableBw::InFsDiv4:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv8:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv32_Att55dB);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv64_Att70dB);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 1;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case UsableBw::InFsDiv8:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv8_Att65dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv16_Att85dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv32_Att55dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv16_Att85dB);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv64_Att70dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv32_Att55dB);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 2;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case UsableBw::InFsDiv16:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv16_Att85dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv8_Att65dB);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HbMode::InFsDiv4_Att70dB);
			break;
		case UsableBw::InFsDiv32:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv32_Att55dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv16_Att85dB);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HbMode::InFsDiv8_Att65dB);
			break;
		case UsableBw::InFsDiv64:
			m_decH0 = new HalfbandDecimator();
			m_decH0->SetMode(HbMode::InFsDiv64_Att70dB);
			m_decH1 = new HalfbandDecimator();
			m_decH1->SetMode(HbMode::InFsDiv32_Att55dB);
			m_decH2 = new HalfbandDecimator();
			m_decH2->SetMode(HbMode::InFsDiv16_Att85dB);
			break;
		default:
			throw std::runtime_error("Todo!");
		}
		m_hbDecimateStages = 3;
	} else {
		throw std::runtime_error("Only power of 2 ratios supported!");
	}
}*/

//TODO set phases
void TxThread::SetInterpolationPoly(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	uint32_t min_decimation = static_cast<uint32_t>(((0x1000 + m_blockSize - 1) / m_blockSize) * 0x10000);
	if(decimationRatio_q28 < min_decimation || decimationRatio_q28 > 0x10000000)
		throw std::invalid_argument("TxThread::SetInterpolationPoly: invalid decimationRatio_q28");

	m_CallbackSize = m_blockSize*(decimationRatio_q28>>16)/0x1000;
	if(m_CallbackSize < 1) { //should never be triggered
		m_CallbackSize = 1;
		throw std::invalid_argument("TxThread::SetInterpolation: invalid callback block size");
	}

	if(m_dec_poly1) {
		delete m_dec_poly1;
		m_dec_poly1 = 0;
	}
	if(m_int_poly0) {
		delete m_int_poly0;
		m_int_poly0 = 0;
	}

	//TODO: second polyphase for very large ratios?
	//m_hbDecimateStages = 0;
	//m_dec_poly1 = new PolyDecimator(0x40000000,1);

	if( decimationRatio_q28 != 0) {
		m_int_poly0 = new PolyInterpolator(decimationRatio_q28, 8); //2^8 = 60dB sin at nyquist
	}
	m_decimationRatio_q28 = decimationRatio_q28;
}

// Changing filters during streaming is not atomic
uint32_t TxThread::SetInterpolation(double ratio, UsableBw bw )
{
	if(!std::isfinite(ratio) || ratio < 1.0 || ratio > m_blockSize) //sanity check
		throw std::invalid_argument("TxThread::SetInterpolation: invalid ratio");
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
		throw std::runtime_error("Polyphase ratio too high!");
	}*/
	//PolyInterpolator takes interpolation ratio in decimationRatio_q28 format
	uint32_t decimationRatio_q28 = 0x10000000 / ratio_poly;
	
	bw=bw;
	//SetDecimationHb(hb_ratio, bw);
	SetInterpolationPoly(decimationRatio_q28);

	std::cout << "TxThread::SetInterpolation() hb_ratio = " << hb_ratio << " decimationRatio_q28 = " << (double)decimationRatio_q28/0x10000000 << std::endl;

	return decimationRatio_q28;
}
/*
void TxThread::TuneDecimation(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	
	if(m_int_poly0) {
		m_int_poly0->TuneDecimationRatio(decimationRatio_q28);
	}
}
*/
void TxThread::Start(Soapy *soapy, TxCallbackIf* cb)
{
	if(!soapy) {
		throw std::invalid_argument("TxThread::Start: soapy is null");
	}
	if(!cb) {
		throw std::invalid_argument("TxThread::Start: callback is null");
	}

	//std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lock(m_mtx_thread);
	if(m_soapy) {
		throw std::runtime_error("Already started");
	}
	m_stop_flag = false; // Stop() leaves it set, so a restart needs it cleared
	m_soapy = soapy;
	m_cb = cb;
	m_worker = std::thread(&TxThread::workerFunction, this);

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_tx";
	pthread_setname_np(handle, threadName);
}

void TxThread::Stop()
{
	//m_stop_flag = true;
	{
		//std::unique_lock<std::mutex> lock(m_mtx);
		std::unique_lock<std::mutex> lock(m_mtx_thread);
		m_stop_flag = true;

		if (m_worker.joinable()) {
			//lock.unlock();
			m_worker.join();
			m_soapy = 0;
			m_cb = 0;
		}
	}
	std::lock_guard<std::mutex> lock(m_mtx);
	m_hbDecimateStages = 0;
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
// under the running thread end the worker here. They are reported on stderr, and Stop() still joins.
void TxThread::workerFunction()
{
	try {
		workerLoop();
	}
	catch (const std::exception& ex) {
		std::cerr << "TxThread: worker stopped: " << ex.what() << std::endl;
	}
	catch (...) {
		std::cerr << "TxThread: worker stopped: unknown error" << std::endl;
	}

	// Leave the stream inactive when the loop ended by an error. Harmless when it already was stopped.
	m_soapy->StopTx();
}

void TxThread::workerLoop()
{
	const int blocking = 1; //zero copy helps <10% on harckrf, rtlsdr
	//size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	//size_t buf_len =_blockSize;
	size_t buf_len, buf_len_orig;
	uint32_t m_decimationRatio_q28_orig;

	m_soapy->StartTx();
	
	while (!m_stop_flag) {
		{
			//TODO size/allocation approach
			std::unique_lock<std::mutex> lock(m_mtx);
			buf_len_orig = m_CallbackSize;
			m_decimationRatio_q28_orig = m_decimationRatio_q28;
		}
		//TODO what if ratio changes here, buf_len might become invalid? Not supported yet fully, may glitch!
		//TODO define error interface from callback
		//TODO maybe an additional push style interface too
		//std::cout << "buf_len = " << buf_len << std::endl;
		int flags = 0;
		long long timeNs = 0;
		buf_len = m_cb->AnysoapTxCallback(bufs[buf_idx], buf_len_orig, flags, timeNs);

		std::unique_lock<std::mutex> lock(m_mtx);

		if(buf_len > buf_len_orig)
			buf_len = buf_len_orig;

		if(m_decimationRatio_q28 != m_decimationRatio_q28_orig)
			continue; //memory safeness check

		/*if(m_comp) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_comp->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}*/


		/*switch(m_hbDecimateStages) {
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
		}*/

		if(m_int_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_int_poly0->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(m_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_iq_mod->processBlock(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		//std::cout << "buf_len2 = " << buf_len << std::endl;
		
		//save_iq_int16_to_octave("trans.txt", bufs[buf_idx], buf_len);
		int ret;
		if(blocking) {
			ret = m_soapy->WriteTxBlocking(bufs[buf_idx], buf_len, m_readTimeOut, flags, timeNs);
		} else {
			/*int8_t* buf8;
			ret = m_soapy->AcqRxBuffer((int16_t**)&buf8, &handle, m_readTimeOut);
			for(int i=0; i<ret; i++) {
				m_dec_buffer1[i*2+0] = (int8_t)(buf8[i*2+0] ^ 0x80) << 8;
				m_dec_buffer1[i*2+1] = (int8_t)(buf8[i*2+1] ^ 0x80) << 8;
			}*/
		}
		if (ret < 0 || static_cast<size_t>(ret) != buf_len) {
			//std::cerr << "TX Error or Underflow: " << status << std::endl;
		}

		if(!blocking) {
			//m_soapy->RelRxBuffer(handle);
		}
	}
}

}