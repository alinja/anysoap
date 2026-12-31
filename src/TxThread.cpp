#include <iostream>
#include <chrono>
#include <cmath>
#include <SoapySDR/Constants.h>
#include <anysoap/TxThread.hpp>
#include "utils.hpp"

namespace anysoap {

namespace {

constexpr uint32_t kQ28Unit = 0x10000000;

int select_interpolation_hb_ratio(double ratio, UsableIBw ibw, IBwSpec spec)
{
	double usable_edge;
	switch(ibw) {
	case UsableIBw::InNyq85:
		usable_edge = 0.425;
		break;
	default:
		throw std::invalid_argument("TxThread::set_interpolation: unsupported input bandwidth");
	}

	double required_att_db;
	switch(spec) {
	case IBwSpec::Pass02Attn65:
		required_att_db = 65.0;
		break;
	default:
		throw std::invalid_argument("TxThread::set_interpolation: unsupported bandwidth spec");
	}

	// Only OutFsDiv64_Att70dB stages are instantiated for now. Its usable passband is
	// +-Fs_out/128 and its nominal attenuation is 70 dB.
	constexpr double kHalfbandStageAttnDb = 70.0;
	constexpr double kHalfbandDivisor = 64.0;
	if(kHalfbandStageAttnDb < required_att_db)
		return 1;

	int hb_ratio = 1;
	while(true) {
		const int next_hb_ratio = hb_ratio * 2;
		double next_poly_ratio = ratio / next_hb_ratio;

		if(next_poly_ratio < kHalfbandDivisor * usable_edge)
			break;

		hb_ratio = next_hb_ratio;
	}
	return hb_ratio;
}

}

void TxCallbackIf::anysoap_tx_error(int code, const char* what)
{
	if(code == 0) {
		std::cerr << "anysoap TX worker stopped: " << (what ? what : "") << std::endl;
	} else {
		std::cerr << "anysoap TX error " << code << ": " << (what ? what : "") << std::endl;
	}
}

TxThread::TxThread(size_t block_size) : 
	m_stop_flag(false)
{
	m_soapy = 0;
	m_cb = 0;
	m_int_poly0 = 0;
	m_comp = 0;
	m_iq_mod = 0;
	m_int_buffers0 = nullptr;
	m_int_buffers1 = nullptr;

	m_poly_dec_q28 = kQ28Unit;
	m_decimation_ratio_q28 = kQ28Unit;
	if(block_size == 0)
		throw std::invalid_argument("TxThread::TxThread: invalid block_size");
	m_block_size = block_size;
	m_callback_size = block_size;
	m_read_time_out = 100000;
	
	m_int_buffers0 = new int16_t[m_block_size*2];
	m_int_buffers1 = new int16_t[m_block_size*2];
}

TxThread::~TxThread()
{
	stop();
	clear_interpolation();
	delete[] m_int_buffers0;
	delete[] m_int_buffers1;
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

// Validates the combination of the polyphase ratio and the halfband chain factor (2^hb_stages)
// and, when valid, rebuilds both stages and updates the derived effective ratio and callback
// block size. Called with m_mtx held. On failure returns false and leaves the current
// configuration unchanged.
bool TxThread::_configure_interpolation(uint32_t poly_dec_q28, size_t hb_stages)
{
	if(poly_dec_q28 == 0)
		poly_dec_q28 = kQ28Unit; // disabled polyphase stage
	if(poly_dec_q28 > kQ28Unit || hb_stages >= 32)
		return false;

	const uint64_t hb_ratio = uint64_t(1) << hb_stages;
	const uint32_t total_dec_q28 = static_cast<uint32_t>(poly_dec_q28 / hb_ratio);
	// Leave 1% of the block as headroom for polyphase ratio fine-tuning.
	const bool has_poly = poly_dec_q28 != kQ28Unit;
	const size_t output_budget = has_poly
		? static_cast<size_t>((static_cast<uint64_t>(m_block_size) * 99) / 100)
		: m_block_size;
	const size_t callback_size = static_cast<size_t>(
		(static_cast<uint64_t>(output_budget) * (total_dec_q28 >> 16)) / 0x1000);
	if(callback_size < 1)
		return false;

	// A polyphase ratio of 1x needs no stage; the buffer passes straight to the halfband chain.
	// TODO(tx): second polyphase for very large ratios?
	PolyInterpolator* new_poly = nullptr;
	if(poly_dec_q28 != kQ28Unit) {
		int phase_bits = 11;
		new_poly = new PolyInterpolator(poly_dec_q28, phase_bits); //2^8 = 60dB sin at nyquist
	}

	std::vector<HalfbandInterpolator> new_hb;
	new_hb.reserve(hb_stages);
	for(size_t i = 0; i < hb_stages; ++i) {
		new_hb.emplace_back();
		new_hb.back().set_mode(HbModeI::OutFsDiv64_Att70dB);
	}

	if(m_int_poly0) {
		delete m_int_poly0;
		m_int_poly0 = 0;
	}
	m_int_poly0 = new_poly;
	m_int_hb.swap(new_hb);
	m_poly_dec_q28 = poly_dec_q28;
	m_decimation_ratio_q28 = total_dec_q28;
	m_callback_size = callback_size;
	return true;
}

// Configure only the halfband interpolation stages; 1 disables them.
void TxThread::set_interpolation_hb(int hb_ratio)
{
	if(hb_ratio < 1 || (hb_ratio & (hb_ratio - 1)) != 0)
		throw std::invalid_argument("TxThread::set_interpolation_hb: hb_ratio must be a positive power of two");

	size_t hb_stages = 0;
	for(int r = hb_ratio; r > 1; r /= 2)
		hb_stages++;

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_interpolation(m_poly_dec_q28, hb_stages))
		throw std::invalid_argument("TxThread::set_interpolation_hb: invalid halfband configuration");
}

// TODO(tx): set phases
void TxThread::set_interpolation_poly(uint32_t decimationRatio_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_interpolation(decimationRatio_q28, m_int_hb.size()))
		throw std::invalid_argument("TxThread::set_interpolation_poly: invalid decimationRatio_q28");
}

// Changing filters during streaming is not atomic
uint32_t TxThread::set_interpolation(double ratio, UsableIBw ibw, IBwSpec spec)
{
	if(!std::isfinite(ratio) || ratio < 1.0 || ratio > m_block_size) //sanity check
		throw std::invalid_argument("TxThread::set_interpolation: invalid ratio");

	// PolyInterpolator takes the total interpolation ratio in decimationRatio_q28 format.
	uint32_t decimationRatio_q28 = kQ28Unit / ratio;
	int hb_ratio = select_interpolation_hb_ratio(ratio, ibw, spec);
	uint32_t poly_decimationRatio_q28 = decimationRatio_q28 * hb_ratio;
	size_t hb_stages = 0;
	for(int r = hb_ratio; r > 1; r /= 2)
		hb_stages++;

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_interpolation(poly_decimationRatio_q28, hb_stages))
		throw std::invalid_argument("TxThread::set_interpolation: invalid ratio");

	//std::cout << "TxThread::set_interpolation() hb_ratio = " << hb_ratio << " hb_stages = " << hb_stages << " poly_decimationRatio_q28 = " << (double)0x10000000/poly_decimationRatio_q28 << std::endl;

	return poly_decimationRatio_q28;
}

// Fast polyphase ratio fine-tuning without rebuilding filters. The callback block size stays
// unchanged (it was chosen with 1% headroom), so reject changes that would not fit the buffers.
void TxThread::tune_interpolation(uint32_t poly_dec_q28)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(poly_dec_q28 == 0 || poly_dec_q28 > kQ28Unit)
		throw std::invalid_argument("TxThread::tune_interpolation: invalid polyphase ratio");
	if(!m_int_poly0)
		throw std::runtime_error("TxThread::tune_interpolation: no polyphase interpolation stage configured");

	const uint64_t hb_ratio = uint64_t(1) << m_int_hb.size();
	const uint32_t total_dec_q28 = static_cast<uint32_t>(poly_dec_q28 / hb_ratio);
	if(total_dec_q28 == 0)
		throw std::invalid_argument("TxThread::tune_interpolation: invalid effective ratio");

	const size_t max_poly_out = m_int_poly0->max_output_samples(m_callback_size, poly_dec_q28);
	if(hb_ratio > m_block_size || max_poly_out > m_block_size / hb_ratio)
		throw std::invalid_argument("TxThread::tune_interpolation: ratio would overflow interpolation buffers");

	m_int_poly0->tune_interpolation_ratio(poly_dec_q28);
	m_poly_dec_q28 = poly_dec_q28;
	m_decimation_ratio_q28 = total_dec_q28;
}

void TxThread::start(Soapy *soapy, TxCallbackIf* cb)
{
	if(!soapy) {
		throw std::invalid_argument("TxThread::start: soapy is null");
	}
	if(!cb) {
		throw std::invalid_argument("TxThread::start: callback is null");
	}

	std::lock_guard<std::mutex> lock(m_mtx_thread);
	if(m_soapy) {
		throw std::runtime_error("TxThread::start: already started");
	}

	// Save state so a failed thread creation after activation can be undone completely.
	const bool old_stop_flag = m_stop_flag.load();
	const uint64_t old_overflows = m_overflows.load(std::memory_order_relaxed);
	const uint64_t old_underflows = m_underflows.load(std::memory_order_relaxed);
	const uint64_t old_timeouts = m_timeouts.load(std::memory_order_relaxed);
	const uint64_t old_errors = m_errors.load(std::memory_order_relaxed);
	std::string old_last_error;
	{
		std::lock_guard<std::mutex> error_lock(m_mtx_error);
		old_last_error = m_last_error;
	}

	// Activation can throw runtime_error; nothing in the thread state has changed yet.
	soapy->start_tx();

	m_stop_flag = false; // stop() leaves it set, so a restart needs it cleared
	m_soapy = soapy;
	m_cb = cb;
	m_overflows.store(0, std::memory_order_relaxed);
	m_underflows.store(0, std::memory_order_relaxed);
	m_timeouts.store(0, std::memory_order_relaxed);
	m_errors.store(0, std::memory_order_relaxed);
	{
		std::lock_guard<std::mutex> error_lock(m_mtx_error);
		m_last_error.clear();
	}
	m_running = true;
	try {
		m_worker = std::thread(&TxThread::worker_function, this);
	} catch (...) {
		// Activation succeeded but the thread could not be created: undo everything.
		m_running = false;
		m_soapy = 0;
		m_cb = 0;
		m_stop_flag = old_stop_flag;
		m_overflows.store(old_overflows, std::memory_order_relaxed);
		m_underflows.store(old_underflows, std::memory_order_relaxed);
		m_timeouts.store(old_timeouts, std::memory_order_relaxed);
		m_errors.store(old_errors, std::memory_order_relaxed);
		{
			std::lock_guard<std::mutex> error_lock(m_mtx_error);
			m_last_error.swap(old_last_error);
		}
		try {
			soapy->stop_tx();
		} catch (...) {
		}
		throw;
	}

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_tx";
	pthread_setname_np(handle, threadName);
}

void TxThread::stop()
{
	std::unique_lock<std::mutex> lock(m_mtx_thread);
	m_stop_flag = true;

	if(m_worker.joinable()) {
		m_worker.join();
		m_soapy = 0;
		m_cb = 0;
	}
	m_running = false;
}

StreamStats TxThread::stats() const
{
	return StreamStats{
		m_overflows.load(std::memory_order_relaxed),
		m_underflows.load(std::memory_order_relaxed),
		m_timeouts.load(std::memory_order_relaxed),
		m_errors.load(std::memory_order_relaxed),
	};
}

bool TxThread::running() const
{
	return m_running.load();
}

std::string TxThread::last_error() const
{
	std::lock_guard<std::mutex> lock(m_mtx_error);
	return m_last_error;
}

void TxThread::report_error(int code)
{
	switch(code) {
	case SOAPY_SDR_TIMEOUT:
		m_timeouts.fetch_add(1, std::memory_order_relaxed);
		break;
	case SOAPY_SDR_OVERFLOW:
		m_overflows.fetch_add(1, std::memory_order_relaxed);
		break;
	case SOAPY_SDR_UNDERFLOW:
		m_underflows.fetch_add(1, std::memory_order_relaxed);
		break;
	default:
		m_errors.fetch_add(1, std::memory_order_relaxed);
		break;
	}

	const char* what = Soapy::error_string(code);
	try {
		m_cb->anysoap_tx_error(code, what);
	} catch (...) {
		// A user callback must never escape the worker thread.
	}
}

void TxThread::clear_interpolation()
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if(m_int_poly0) {
		delete m_int_poly0;
		m_int_poly0 = 0;
	}
	m_int_hb.clear();
	m_poly_dec_q28 = kQ28Unit;
	m_decimation_ratio_q28 = kQ28Unit;
	m_callback_size = m_block_size;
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
// process), so failures such as a device closed under the running thread end the worker here.
// The failure is reported through the callback, running()/last_error() and stop() still joins.
void TxThread::worker_function()
{
	std::string error;
	bool failed = false;
	try {
		worker_loop();
	}
	catch (const std::exception& ex) {
		failed = true;
		error = ex.what();
	}
	catch (...) {
		failed = true;
		error = "unknown error";
	}

	if(failed) {
		{
			std::lock_guard<std::mutex> lock(m_mtx_error);
			m_last_error = error;
		}
		m_running = false;
		try {
			m_cb->anysoap_tx_error(0, error.c_str());
		} catch (...) {
			// A user callback must never escape the worker thread.
		}
	}

	// Leave the stream inactive. Harmless when it already was stopped.
	m_running = false;
	try {
		if(m_soapy) {
			m_soapy->stop_tx();
		}
	} catch (...) {
		// Cleanup must never terminate the process or replace the original worker error.
	}
}

void TxThread::worker_loop()
{
	int16_t* bufs[2] = {m_int_buffers0, m_int_buffers1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len, buf_len_orig;
	uint32_t m_decimation_ratio_q28_orig;
	uint32_t m_poly_dec_q28_orig;

	while(!m_stop_flag) {
		{
			// TODO(tx): size/allocation approach
			std::unique_lock<std::mutex> lock(m_mtx);
			buf_len_orig = m_callback_size;
			m_decimation_ratio_q28_orig = m_decimation_ratio_q28;
			m_poly_dec_q28_orig = m_poly_dec_q28;
		}
		// TODO(tx): ratio may change here, buf_len might become invalid; not supported fully yet, may glitch
		// TODO(tx): define error interface from callback
		// TODO(tx): maybe an additional push style interface too
		int flags = 0;
		long long timeNs = 0;
		buf_len = m_cb->anysoap_tx_callback(bufs[buf_idx], buf_len_orig, flags, timeNs);

		std::unique_lock<std::mutex> lock(m_mtx);

		if(buf_len > buf_len_orig)
			buf_len = buf_len_orig;

		if(m_decimation_ratio_q28 != m_decimation_ratio_q28_orig
			|| m_poly_dec_q28 != m_poly_dec_q28_orig
			|| m_callback_size != buf_len_orig)
			continue; // memory safety check

		if(m_int_poly0) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_int_poly0->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		for(auto& stage : m_int_hb) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = stage.process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}

		if(m_iq_mod) {
			buf_idx_from = buf_idx; buf_idx = 1-buf_idx;
			buf_len = m_iq_mod->process_block(bufs[buf_idx_from], buf_len, bufs[buf_idx]);
		}
		lock.unlock();
		
		int ret = m_soapy->write_tx_blocking(bufs[buf_idx], buf_len, m_read_time_out, flags, timeNs);
		if(ret < 0) {
			report_error(ret);
		} else if(static_cast<size_t>(ret) != buf_len) {
			// write_tx_blocking() returns n on success; treat an unexpected sample count as a stream error.
			report_error(SOAPY_SDR_STREAM_ERROR);
		}
	}
}

}