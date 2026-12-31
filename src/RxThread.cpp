#include <algorithm>
#include <cmath>
#include <iostream>
#include <chrono>
#include <SoapySDR/Constants.h>
#include <anysoap/RxThread.hpp>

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

int usable_bw_divisor(RxThread::UsableHbBw bw)
{
	switch(bw) {
	case RxThread::UsableHbBw::InFsDiv4: return 4;
	case RxThread::UsableHbBw::InFsDiv8: return 8;
	case RxThread::UsableHbBw::InFsDiv16: return 16;
	case RxThread::UsableHbBw::InFsDiv32: return 32;
	case RxThread::UsableHbBw::InFsDiv64: return 64;
	}
	return 0;
}

double halfband_stage_att_db(int divisor)
{
	switch(divisor) {
	case 4: return 70.0;
	case 8: return 65.0;
	case 16: return 85.0;
	case 32: return 99.0;
	case 64: return 70.0;
	}
	return 0.0;
}

// Select and build the halfband decimation chain for a ratio and usable bandwidth.
bool build_halfband_decimators(int ratio, RxThread::UsableHbBw bw,
	HalfbandDecimator*& h0, HalfbandDecimator*& h1,
	HalfbandDecimator*& h2, HalfbandDecimator*& h3,
	int& stages)
{
	h0 = 0;
	h1 = 0;
	h2 = 0;
	h3 = 0;
	stages = 0;

	if(ratio == 1) { // none
		return true;
	} else if(ratio == 2) { // BY2
		switch(bw) {
		case RxThread::UsableHbBw::InFsDiv4:
			h0 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case RxThread::UsableHbBw::InFsDiv8:
			h0 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case RxThread::UsableHbBw::InFsDiv16:
			h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		case RxThread::UsableHbBw::InFsDiv32:
			h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			break;
		case RxThread::UsableHbBw::InFsDiv64:
			h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			break;
		default:
			return false;
		}
		stages = 1;
		return true;
	} else if(ratio == 4) { // BY4
		switch(bw) {
		case RxThread::UsableHbBw::InFsDiv8:
			h0 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case RxThread::UsableHbBw::InFsDiv16:
			h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case RxThread::UsableHbBw::InFsDiv32:
			h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		case RxThread::UsableHbBw::InFsDiv64:
			h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			break;
		default:
			return false;
		}
		stages = 2;
		return true;
	} else if(ratio == 8) { // BY8
		switch(bw) {
		case RxThread::UsableHbBw::InFsDiv16:
			h0 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			h2 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case RxThread::UsableHbBw::InFsDiv32:
			h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		case RxThread::UsableHbBw::InFsDiv64:
			h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			break;
		default:
			return false;
		}
		stages = 3;
		return true;
	} else if(ratio == 16) { // BY16
		switch(bw) {
		case RxThread::UsableHbBw::InFsDiv32:
			h0 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			h2 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			h3 = new HalfbandDecimator(HbMode::InFsDiv4_Att70dB);
			break;
		case RxThread::UsableHbBw::InFsDiv64:
			h0 = new HalfbandDecimator(HbMode::InFsDiv64_Att70dB);
			h1 = new HalfbandDecimator(HbMode::InFsDiv32_Att99dB);
			h2 = new HalfbandDecimator(HbMode::InFsDiv16_Att85dB);
			h3 = new HalfbandDecimator(HbMode::InFsDiv8_Att65dB);
			break;
		default:
			return false;
		}
		stages = 4;
		return true;
	}
	return false;
}

RxThread::UsableHbBw select_halfband_bw(double total_ratio, int hb_ratio, UsableOBw obw, OBwSpec spec)
{
	double edge;
	switch(obw) {
	case UsableOBw::OutNyq85:
		edge = 0.425;
		break;
	default:
		throw std::invalid_argument("RxThread::set_decimation: unsupported output bandwidth");
	}

	double required_att_db;
	switch(spec) {
	case OBwSpec::Pass02Attn65:
		required_att_db = 65.0;
		break;
	default:
		throw std::invalid_argument("RxThread::set_decimation: unsupported bandwidth spec");
	}

	if(hb_ratio <= 1)
		return RxThread::UsableHbBw::InFsDiv16;

	// The halfband chain must pass the output usable band. A UsableHbBw with
	// divisor N has passband edge 1/(2N) of its input rate; the output band
	// maps to edge/(total ratio) there.
	const double max_divisor = total_ratio / (2.0 * edge);
	static const struct { RxThread::UsableHbBw bw; int divisor; } candidates[] = {
		{ RxThread::UsableHbBw::InFsDiv64, 64 },
		{ RxThread::UsableHbBw::InFsDiv32, 32 },
		{ RxThread::UsableHbBw::InFsDiv16, 16 },
		{ RxThread::UsableHbBw::InFsDiv8, 8 },
		{ RxThread::UsableHbBw::InFsDiv4, 4 },
	};
	RxThread::UsableHbBw hb_bw = RxThread::UsableHbBw::InFsDiv16;
	bool found = false;
	for(const auto& c : candidates) {
		// A chain of hb_ratio stages needs the last divisor to stay >= 4
		if(c.divisor < 2 * hb_ratio)
			continue;
		if(c.divisor <= max_divisor) {
			hb_bw = c.bw;
			found = true;
			break;
		}
	}
	if(!found)
		throw std::invalid_argument("RxThread::set_decimation: no halfband chain supports the output bandwidth");

	double weakest_att_db = 1e9;
	int divisor = usable_bw_divisor(hb_bw);
	for(int r = hb_ratio; r > 1; r /= 2) {
		weakest_att_db = std::min(weakest_att_db, halfband_stage_att_db(divisor));
		divisor /= 2;
	}
	if(weakest_att_db < required_att_db)
		throw std::invalid_argument("RxThread::set_decimation: halfband chain does not meet bandwidth spec");

	return hb_bw;
}

}

void RxCallbackIf::anysoap_rx_error(int code, const char* what)
{
	if(code == SOAPY_SDR_TIMEOUT) {
		return; // quiet by default: timeouts are normal on a quiet device
	}
	if(code == 0) {
		std::cerr << "anysoap RX worker stopped: " << (what ? what : "") << std::endl;
	} else {
		std::cerr << "anysoap RX error " << code << ": " << (what ? what : "") << std::endl;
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

	m_hb_decimate_stages = 0;
	m_decimation_ratio_q28 = 0x10000000;
	m_hb_ratio = 1;
	m_hb_bw = UsableHbBw::InFsDiv16;
	m_poly1_ratio = 0;
	m_poly0_q28 = 0;
	if(block_size == 0)
		throw std::invalid_argument("RxThread::RxThread: invalid block_size");
	m_read_block_size = block_size;
	m_read_time_out = 100000;
	
	m_dec_buffer1 = new int16_t[m_read_block_size*2];
	m_dec_buffer0 = new int16_t[m_read_block_size*2];
}

RxThread::~RxThread() 
{
	stop();
	clear_decimation();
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

// Build and commit a complete decimation chain. Called with m_mtx held. On invalid input returns
// false and leaves the current stages unchanged.
bool RxThread::_configure_decimation(int hb_ratio, UsableHbBw hb_bw, int poly1_ratio, uint32_t poly0_decimation_ratio_q28)
{
	if(hb_ratio != 1 && hb_ratio != 2 && hb_ratio != 4 && hb_ratio != 8 && hb_ratio != 16)
		return false;
	if(poly1_ratio < 0 || poly1_ratio > 15)
		return false;

	HalfbandDecimator* new_h0 = 0;
	HalfbandDecimator* new_h1 = 0;
	HalfbandDecimator* new_h2 = 0;
	HalfbandDecimator* new_h3 = 0;
	int new_hb_stages = 0;
	PolyDecimator* new_poly1 = 0;
	PolyDecimator* new_poly0 = 0;

	bool hb_ok = false;
	try {
		hb_ok = build_halfband_decimators(hb_ratio, hb_bw,
			new_h0, new_h1, new_h2, new_h3, new_hb_stages);
		if(hb_ok && poly1_ratio > 1) {
			uint32_t decimationRatio_q28 = static_cast<uint32_t>(poly1_ratio) * 0x10000000u;
			new_poly1 = new PolyDecimator(decimationRatio_q28, 1);
		}
		if(hb_ok && poly0_decimation_ratio_q28 != 0) {
			int phase_bits = poly_phase_bits_for_ratio(poly0_decimation_ratio_q28);
			new_poly0 = new PolyDecimator(poly0_decimation_ratio_q28, phase_bits);
		}
	} catch(...) {
		delete new_h0;
		delete new_h1;
		delete new_h2;
		delete new_h3;
		delete new_poly1;
		delete new_poly0;
		throw;
	}
	if(!hb_ok)
		return false;

	// All replacement stages were built successfully; commit them together.
	delete m_dec_h3;
	m_dec_h3 = new_h3;
	delete m_dec_h2;
	m_dec_h2 = new_h2;
	delete m_dec_h1;
	m_dec_h1 = new_h1;
	delete m_dec_h0;
	m_dec_h0 = new_h0;
	m_hb_decimate_stages = new_hb_stages;
	delete m_dec_poly1;
	m_dec_poly1 = new_poly1;
	delete m_dec_poly0;
	m_dec_poly0 = new_poly0;
	m_decimation_ratio_q28 = poly0_decimation_ratio_q28;
	m_hb_ratio = hb_ratio;
	m_hb_bw = hb_bw;
	m_poly1_ratio = poly1_ratio;
	m_poly0_q28 = poly0_decimation_ratio_q28;
	return true;
}

//for 8-16 poly: BY2_16  BY4_32 BY8_64
//for 4-16 poly: BY2_8   BY4_16 BY8_32 BY16_64
//for 2-16 poly: BY2_4   BY4_8  BY8_16 BY16_32
void RxThread::set_decimation_hb(int ratio, RxThread::UsableHbBw bw)
{
	if(ratio != 1 && ratio != 2 && ratio != 4 && ratio != 8 && ratio != 16)
		throw std::invalid_argument("RxThread::set_decimation_hb: only power-of-2 ratios are supported");

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_decimation(ratio, bw, m_poly1_ratio, m_poly0_q28))
		throw std::invalid_argument("RxThread::set_decimation_hb: unsupported bandwidth");
}

// Configure the integer pre-decimation stage, or 0/1 for none.
void RxThread::set_decimation_poly_i(int ratio)
{
	if(ratio < 0 || ratio > 15) {
		throw std::invalid_argument("RxThread::set_decimation_poly_i: ratio invalid");
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_decimation(m_hb_ratio, m_hb_bw, ratio, m_poly0_q28))
		throw std::invalid_argument("RxThread::set_decimation_poly_i: ratio invalid");
}

// Set ratio or 0/1x to disable the fractional polyphase decimator.
void RxThread::set_decimation_poly(uint32_t decimationRatio_q28)
{
	if(decimationRatio_q28 == 0 || decimationRatio_q28 == 0x10000000u)
		decimationRatio_q28 = 0;

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_decimation(m_hb_ratio, m_hb_bw, m_poly1_ratio, decimationRatio_q28))
		throw std::invalid_argument("RxThread::set_decimation_poly: invalid decimationRatio_q28");
}

// Atomically replaces the full decimation chain; filter state is not preserved across streaming.
uint32_t RxThread::set_decimation(double ratio, UsableOBw obw, OBwSpec spec)
{
	if(!std::isfinite(ratio) || ratio < 1.0)
		throw std::invalid_argument("RxThread::set_decimation: invalid polyphase ratio");

	// Transfer factors of 2 into halfband stages while the residual is still above
	// the preferred single-stage ratio. At least a factor of 8 of decimation remains
	// after the last halfband stage, including that stage itself.
	double ratio_poly = ratio;
	int hb_ratio = 1;
	while(ratio_poly > 8.0 && hb_ratio < 16) {
		hb_ratio *= 2;
		ratio_poly /= 2.0;
	}

	const UsableHbBw hb_bw = select_halfband_bw(ratio, hb_ratio, obw, spec);

	// If still too large for poly0, transfer the largest integer factor <= 15
	// that leaves poly0 at least 1.5 into the integer poly1 stage.
	int poly1_ratio = 0;
	if(ratio_poly > 15.0) {
		poly1_ratio = static_cast<int>(std::min(15.0, ratio_poly / 1.5));
		ratio_poly /= poly1_ratio;
	}

	if(ratio_poly > 15.0) {
		throw std::invalid_argument("RxThread::set_decimation: polyphase ratio too high");
	}
	const uint32_t poly0_decimation_ratio_q28 =
		static_cast<uint32_t>(std::llround(ratio_poly * kQ28Unit));
	const uint32_t min_q28 = poly1_ratio ? 0x18000000u : 0x10000000u;
	if(poly0_decimation_ratio_q28 < min_q28 || poly0_decimation_ratio_q28 > 0xf0000000u) {
		throw std::invalid_argument("RxThread::set_decimation: polyphase ratio too high");
	}

	std::lock_guard<std::mutex> lock(m_mtx);
	if(!_configure_decimation(hb_ratio, hb_bw, poly1_ratio, poly0_decimation_ratio_q28))
		throw std::invalid_argument("RxThread::set_decimation: invalid stage configuration");

	//std::cout << "RxThread::set_decimation() hb_ratio = " << hb_ratio << " hb_bw_div = " << (hb_ratio > 1 ? usable_bw_divisor(hb_bw) : 0) << " poly1_ratio = " << poly1_ratio << " poly0_decimationRatio_q28 = " << poly0_decimation_ratio_q28/(double)0x10000000 << std::endl;

	return poly0_decimation_ratio_q28;
}

void RxThread::clear_decimation()
{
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
	m_decimation_ratio_q28 = 0x10000000;
	m_hb_ratio = 1;
	m_hb_bw = UsableHbBw::InFsDiv16;
	m_poly1_ratio = 0;
	m_poly0_q28 = 0;
	if(m_iq_mod) {
		delete m_iq_mod;
		m_iq_mod = 0;
	}
	if(m_comp) {
		delete m_comp;
		m_comp = 0;
	}
}

// For fast fine-tuning without filter update
void RxThread::tune_decimation(uint32_t decimationRatio_q28)
{
	if(decimationRatio_q28 < 0x10000000u || decimationRatio_q28 > 0xf0000000u)
		throw std::invalid_argument("RxThread::tune_decimation: decimationRatio_q28 invalid");

	std::lock_guard<std::mutex> lock(m_mtx);

	if(!m_dec_poly0)
		throw std::runtime_error("RxThread::tune_decimation: no polyphase decimation stage configured");
	m_dec_poly0->tune_decimation_ratio(decimationRatio_q28);
	m_decimation_ratio_q28 = decimationRatio_q28;
	m_poly0_q28 = decimationRatio_q28;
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
	soapy->start_rx();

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
		m_worker = std::thread(&RxThread::worker_function, this);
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
			soapy->stop_rx();
		} catch (...) {
		}
		throw;
	}

	pthread_t handle = m_worker.native_handle();
	const char* threadName = "anysoap_rx";
	pthread_setname_np(handle, threadName);
}

void RxThread::stop()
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

StreamStats RxThread::stats() const
{
	return StreamStats{
		m_overflows.load(std::memory_order_relaxed),
		m_underflows.load(std::memory_order_relaxed),
		m_timeouts.load(std::memory_order_relaxed),
		m_errors.load(std::memory_order_relaxed),
	};
}

bool RxThread::running() const
{
	return m_running.load();
}

std::string RxThread::last_error() const
{
	std::lock_guard<std::mutex> lock(m_mtx_error);
	return m_last_error;
}

void RxThread::report_error(int code)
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
		m_cb->anysoap_rx_error(code, what);
	} catch (...) {
		// A user callback must never escape the worker thread.
	}
}

// Entry point of the worker thread. An exception must never leave a thread (it would terminate the
// process), so failures such as a device closed under the running thread end the worker here.
// The failure is reported through the callback, running()/last_error() and stop() still joins.
void RxThread::worker_function()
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
			m_cb->anysoap_rx_error(0, error.c_str());
		} catch (...) {
			// A user callback must never escape the worker thread.
		}
	}

	// Leave the stream inactive. Harmless when it already was stopped.
	m_running = false;
	try {
		if(m_soapy) {
			m_soapy->stop_rx();
		}
	} catch (...) {
		// Cleanup must never terminate the process or replace the original worker error.
	}
}

void RxThread::worker_loop()
{
	const int blocking = 1; //zero copy helps <10% on hackrf, rtlsdr
	size_t handle;
	int16_t* bufs[2] = {m_dec_buffer0, m_dec_buffer1};
	int buf_idx_from = 0;
	int buf_idx = 1;
	size_t buf_len;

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
		if(ret < 0) {
			report_error(ret);
			continue;
		}
		if(static_cast<size_t>(ret) > m_read_block_size) {
			report_error(SOAPY_SDR_CORRUPTION);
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
		lock.unlock();
		
		m_cb->anysoap_rx_callback(bufs[buf_idx], buf_len, flags, timeNs);

		if(!blocking) {
			m_soapy->rel_rx_buffer(handle);
		}
	}
}

}