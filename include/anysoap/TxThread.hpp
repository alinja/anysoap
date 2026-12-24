#ifndef ANYSOAP_TX_THREAD_HPP
#define ANYSOAP_TX_THREAD_HPP
#include <thread>
#include <atomic>

#include <anysoap/Soapy.hpp>
#include <anysoap/PolyDecimator.hpp>
#include <anysoap/HalfbandDecimator.hpp>
#include <anysoap/IqCompensator.hpp>
#include <anysoap/IqModulator.hpp>
#include <anysoap/RxThread.hpp>

//
// Organizes the TX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * DC compensation
// * IQ demodulation
// * Polyphase interpolation with Halfband pre-filters
//
// Lifecycle:
// * start() throws std::invalid_argument for a null Soapy or callback, and std::runtime_error if already started.
// * stop() joins the worker and releases all configured processing stages, so configure again before restarting.
//   The thread can be started again after stop().
// * Errors inside the worker (stream not set up, activation refused, device closed under the running thread)
//   end the worker and are reported on stderr; stop() still works. stop the thread before closing the device.
//

namespace anysoap {

class TxCallbackIf {
public:
	virtual ~TxCallbackIf() = default;
	//virtual void receiver_callback_fn(int16_t* iq, size_t n) = 0;
	// Fills the block and sets flags/timeNs for the following writeStream() call. Set
	// SOAPY_SDR_HAS_TIME in flags if timeNs carries a valid timestamp.
	virtual size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) = 0;
	// TODO(tx): return value from callback?
};

class TxThread {
public:
	TxThread(size_t block_size = 1024*16);
	TxThread(const TxThread&) = delete;
	TxThread& operator=(const TxThread&) = delete;
	~TxThread();

	//void set_compensator(bool dc = true);
	void set_frequency_shift(double shift_normalized);
	//void set_decimation_hb(int ratio, UsableBw bw);
	void set_interpolation_poly(uint32_t decimationRatio_q28);
	uint32_t set_interpolation(double ratio, UsableBw bw=UsableBw::InFsDiv16);
	//void tune_decimation(uint32_t decimationRatio_q28);
	void start(Soapy *soapy, TxCallbackIf* cb);
	void stop();

private:
	void worker_function();
	void worker_loop();

	std::mutex m_mtx;          //protects processing states
	std::mutex m_mtx_thread;   //protects thread state
	std::thread m_worker;
	std::atomic<bool> m_stop_flag;
	Soapy* m_soapy;
	uint32_t m_decimation_ratio_q28;
	int m_hb_decimate_stages;
	size_t m_block_size;
	size_t m_callback_size;
	int m_read_time_out;
	
	int16_t* m_dec_buffer1;
	int16_t* m_dec_buffer0;

	IqModulator* m_iq_mod;
	IqCompensator* m_comp;
	HalfbandDecimator* m_dec_h3;
	HalfbandDecimator* m_dec_h2;
	HalfbandDecimator* m_dec_h1;
	HalfbandDecimator* m_dec_h0;
	PolyDecimator* m_dec_poly1;
	PolyDecimator* m_dec_poly0;
	PolyInterpolator* m_int_poly0;
	TxCallbackIf* m_cb;
};

}

#endif // ANYSOAP_TX_THREAD_HPP
