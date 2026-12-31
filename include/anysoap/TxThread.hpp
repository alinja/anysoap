#ifndef ANYSOAP_TX_THREAD_HPP
#define ANYSOAP_TX_THREAD_HPP
#include <thread>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include <anysoap/Soapy.hpp>
#include <anysoap/StreamStats.hpp>
#include <anysoap/PolyInterpolator.hpp>
#include <anysoap/HalfbandInterpolator.hpp>
#include <anysoap/IqCompensator.hpp>
#include <anysoap/IqModulator.hpp>

//
// Organizes the TX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * Constructor throws std::invalid_argument for a zero block size.
// * DC compensation
// * IQ demodulation
// * Polyphase interpolation with Halfband pre-filters
//
// Lifecycle:
// * start() throws std::invalid_argument for a null Soapy or callback, and std::runtime_error if already
//   started or if the stream is not set up or cannot be activated. A failed start() leaves running(),
//   stats() and last_error() unchanged.
// * stop() joins the worker but keeps all configured processing stages, stats() and last_error(), so the
//   configuration persists across stop()/start() cycles. The thread can be started again after stop()
//   without reconfiguring. If the worker ended because of an exception, stop() must be called before start().
// * clear_interpolation() releases the interpolation stages (polyphase and halfband chain) and resets
//   the ratio to 1.0, so the thread streams passthrough afterwards. The destructor releases everything.
// * Stream write errors are reported through TxCallbackIf::anysoap_tx_error() and counted in stats().
//   An exception in the worker ends the worker, sets running() false, stores last_error() and reports
//   code 0 through the callback. stop() still works. Stop the thread before closing the device.
//

namespace anysoap {

class TxCallbackIf {
public:
	virtual ~TxCallbackIf() = default;
	// Fills the block and sets flags/timeNs for the following writeStream() call. Set
	// SOAPY_SDR_HAS_TIME in flags if timeNs carries a valid timestamp.
	virtual size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) = 0;

	// Called from the TX thread when writing fails. Same code table and rules as
	// RxCallbackIf::anysoap_rx_error(); -1 (timeout) and -7 (underflow) are the usual ones.
	// The default implementation prints one line to stderr, including for timeouts.
	virtual void anysoap_tx_error(int code, const char* what);
	// TODO(tx): return value from callback?
};

// Usable input BW percentage relative to input Nyquist
enum class UsableIBw { InNyq85 };

// BW definition default: 0.2 dB passband, 65 dB image attenuation outside usable band
enum class IBwSpec { Pass02Attn65 };

class TxThread {
public:
	TxThread(size_t block_size = 1024*16);
	TxThread(const TxThread&) = delete;
	TxThread& operator=(const TxThread&) = delete;
	~TxThread();

	//void set_compensator(bool dc = true);
	void set_frequency_shift(double shift_normalized);
	// Configure only the halfband interpolation chain factor (power of two; 1 disables it).
	// The polyphase ratio is kept; the callback block size follows the combined ratio.
	void set_interpolation_hb(int hb_ratio);
	// Configure only the polyphase interpolation stage's own ratio in q28 (0x10000000 = 1x).
	// 0 or 1x disables the polyphase stage. The halfband chain is kept and the callback block
	// size follows the combined ratio.
	void set_interpolation_poly(uint32_t decimationRatio_q28);
	// Configure the interpolation chain and return the polyphase stage's own ratio in q28
	// (0x10000000 = 1x), suitable for tune_interpolation() when a polyphase stage is configured.
	uint32_t set_interpolation(double ratio,
		UsableIBw ibw=UsableIBw::InNyq85, IBwSpec spec=IBwSpec::Pass02Attn65);
	// Fine-tune only the polyphase stage ratio in q28 without rebuilding filters. The halfband
	// chain is unchanged, the callback size is unchanged, and a tune that would overflow the
	// block-size buffers is rejected without changing the current configuration. Throws
	// std::runtime_error when no polyphase interpolation stage is configured.
	void tune_interpolation(uint32_t poly_dec_q28);
	void start(Soapy *soapy, TxCallbackIf* cb);
	void stop();
	// Counters since the last successful start(); safe from any thread.
	StreamStats stats() const;
	// True between a successful start() and worker exit or stop().
	bool running() const;
	// Text of the exception that ended the worker, empty if none. Retained after stop() and
	// cleared by the next successful start(). Safe from any thread.
	std::string last_error() const;
	// Releases the interpolation stages and resets the ratio to 1.0 (passthrough).
	// stop() keeps the configuration; call this explicitly to discard it.
	void clear_interpolation();

private:
	void worker_function();
	void worker_loop();
	void report_error(int code);
	bool _configure_interpolation(uint32_t poly_dec_q28, size_t hb_stages);

	std::mutex m_mtx;          //protects processing states
	std::mutex m_mtx_thread;   //protects thread state
	mutable std::mutex m_mtx_error; //protects m_last_error
	std::thread m_worker;
	std::atomic<bool> m_stop_flag;
	std::atomic<bool> m_running{false};
	std::atomic<uint64_t> m_overflows{0};
	std::atomic<uint64_t> m_underflows{0};
	std::atomic<uint64_t> m_timeouts{0};
	std::atomic<uint64_t> m_errors{0};
	std::string m_last_error;
	Soapy* m_soapy;
	uint32_t m_poly_dec_q28;        // polyphase stage's own ratio (q28, 0x10000000 = 1x)
	uint32_t m_decimation_ratio_q28; // effective total ratio (polyphase / halfband factor), q28
	size_t m_block_size;
	size_t m_callback_size;
	int m_read_time_out;
	
	int16_t* m_int_buffers0;
	int16_t* m_int_buffers1;

	std::vector<HalfbandInterpolator> m_int_hb;

	IqModulator* m_iq_mod;
	IqCompensator* m_comp;
	PolyInterpolator* m_int_poly0;
	TxCallbackIf* m_cb;
};

}

#endif // ANYSOAP_TX_THREAD_HPP
