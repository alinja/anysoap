#ifndef ANYSOAP_RX_THREAD_HPP
#define ANYSOAP_RX_THREAD_HPP
#include <thread>
#include <atomic>
#include <cstdint>
#include <string>

#include <anysoap/Soapy.hpp>
#include <anysoap/StreamStats.hpp>
#include <anysoap/PolyDecimator.hpp>
#include <anysoap/HalfbandDecimator.hpp>
#include <anysoap/IqCompensator.hpp>
#include <anysoap/IqModulator.hpp>

//
// Organizes the RX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * Constructor throws std::invalid_argument for a zero block size.
// * DC compensation
// * IQ demodulation
// * Polyphase decimation with Halfband pre-filters, an optional integer pre-stage
//   (set_decimation_poly_i) and a fractional polyphase stage (set_decimation_poly)
//
// Lifecycle:
// * start() throws std::invalid_argument for a null Soapy or callback, and std::runtime_error if already
//   started or if the stream is not set up or cannot be activated. A failed start() leaves running(),
//   stats() and last_error() unchanged.
// * stop() joins the worker and clears the device/callback references, but keeps the configured processing
//   stages, stats() and last_error(), so a later start() reuses them. The thread can be started again
//   after stop(). If the worker ended because of an exception, stop() must be called before start().
// * clear_decimation() releases all configured processing stages (halfband, polyphase, IQ modulator,
//   compensator) so the next run is passthrough.
// * Stream read errors are reported through RxCallbackIf::anysoap_rx_error() and counted in stats().
//   An exception in the worker ends the worker, sets running() false, stores last_error() and reports
//   code 0 through the callback. stop() still works. Stop the thread before closing the device.
//

namespace anysoap {

class RxCallbackIf {
public:
	virtual ~RxCallbackIf() = default;
	// Called from the RX thread with the block and the SoapySDR flags/timestamp of its first
	// input sample. timeNs is only valid when (flags & SOAPY_SDR_HAS_TIME) is set.
	virtual void anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs) = 0;

	// Called from the RX thread when reading fails. 'code' is the SoapySDR return code of the read:
	//    -1  SOAPY_SDR_TIMEOUT        no samples arrived in time (normal on a quiet device)
	//    -2  SOAPY_SDR_STREAM_ERROR   the stream had an error
	//    -3  SOAPY_SDR_CORRUPTION     data was corrupted (also: device returned more samples than asked)
	//    -4  SOAPY_SDR_OVERFLOW       device dropped samples because they were not read fast enough
	//    -5  SOAPY_SDR_NOT_SUPPORTED  the device does not support the operation
	//    -6  SOAPY_SDR_TIME_ERROR     a timestamp was wrong
	//    -7  SOAPY_SDR_UNDERFLOW      (TX) the device ran out of samples
	//     0  the worker thread ended because of an exception; 'what' is the exception text
	// For codes below 0, 'what' is the SoapySDR text for the code (SoapySDR::errToStr).
	// 'what' is only valid for the duration of this call.
	// Called on the worker thread: keep it short, do not block, do not call stop().
	// The default implementation prints one line to stderr, except for -1 (RX timeout).
	// Override it to change the behaviour, or override with an empty body to silence printing.
	virtual void anysoap_rx_error(int code, const char* what);
};


//Usable output BW percentage relative to nyquist
enum class UsableOBw { OutNyq85 };

// BW definition default: 0.2 dB passband, 65 dB alias attenuation on usable band
enum class OBwSpec { Pass02Attn65 };

class RxThread {
public:
	// Usable input BW, for set_decimation_hb() direct use
	enum class UsableHbBw { InFsDiv4, InFsDiv8, InFsDiv16, InFsDiv32, InFsDiv64 };

	RxThread(size_t block_size = 1024*16);
	RxThread(const RxThread&) = delete;
	RxThread& operator=(const RxThread&) = delete;
	~RxThread();

	void set_compensator(bool dc = true);
	void set_frequency_shift(double shift_normalized);
	void set_decimation_hb(int ratio, UsableHbBw bw);
	// Configure only the integer pre-decimation stage; 0 or 1 disables it
	void set_decimation_poly_i(int ratio);
	// Configure only the final/fractional polyphase stage; 0 or 1x (0x10000000) disables it
	void set_decimation_poly(uint32_t decimationRatio_q28);
	// Configure the decimation chain and return the fractional polyphase stage's own ratio in q28,
	// including when the integer pre-stage is also used. The return value can be passed to
	// tune_decimation().
	uint32_t set_decimation(double ratio, UsableOBw obw=UsableOBw::OutNyq85, OBwSpec spec=OBwSpec::Pass02Attn65);
	// Clear all configured RX processing stages and return to passthrough
	void clear_decimation();
	// Fine-tune the fractional polyphase stage ratio in q28 without rebuilding filters. Works whenever
	// that stage is configured, including alongside the integer pre-stage. Throws std::runtime_error
	// when no polyphase decimation stage is configured.
	void tune_decimation(uint32_t decimationRatio_q28);
	void start(Soapy *soapy, RxCallbackIf* cb);
	void stop();
	// Counters since the last successful start(); safe from any thread.
	StreamStats stats() const;
	// True between a successful start() and worker exit or stop().
	bool running() const;
	// Text of the exception that ended the worker, empty if none. Retained after stop() and
	// cleared by the next successful start(). Safe from any thread.
	std::string last_error() const;

private:
	void worker_function();
	void worker_loop();
	void report_error(int code);
	bool _configure_decimation(int hb_ratio, UsableHbBw hb_bw, int poly1_ratio, uint32_t poly0_decimation_ratio_q28);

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
	uint32_t m_decimation_ratio_q28;
	int m_hb_ratio;
	UsableHbBw m_hb_bw;
	int m_poly1_ratio;
	uint32_t m_poly0_q28;
	int m_hb_decimate_stages;
	size_t m_read_block_size;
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
	RxCallbackIf* m_cb;
};

}

#endif // ANYSOAP_RX_THREAD_HPP
