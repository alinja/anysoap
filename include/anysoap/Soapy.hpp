#ifndef ANYSOAP_SOAPY_HPP
#define ANYSOAP_SOAPY_HPP
#include <SoapySDR/Device.hpp>
#include <stdint.h>
#include <mutex>
#include <atomic>

//
// Wrapper of a SoapySDR device. Device string can be used to configure the device
//
//
// read_rx_blocking() waits for n samples to arrive in Soapy device's buffer or less when timeout. Data appears in 128Ksample chunks with rtlsdr and hackrf. Limesdr = 1280/2040/4080 depending on latency param
//
// Reading, writing and buffer access throw std::runtime_error when the device is not open or the stream is not set up
// (or was closed), instead of touching a missing device.
//
// read_rx_blocking(), acq_rx_buffer() and write_tx_blocking() return the sample count on success,
// otherwise a negative SoapySDR error code (SOAPY_SDR_TIMEOUT, SOAPY_SDR_OVERFLOW, ...).
// These functions never print; error_string() formats a code for display.
//

namespace anysoap {
	
// Locks mutex and checks the device pointer in the constructor. The lock is held
// while the device is accessed through ->
class LockedAccess {
public:
	LockedAccess(std::mutex& m, SoapySDR::Device& iq) : m_lock(m), m_sdr(iq) {}
	LockedAccess(const LockedAccess&) = delete;
	LockedAccess& operator=(const LockedAccess&) = delete;
	LockedAccess(LockedAccess&&) = delete;
	LockedAccess& operator=(LockedAccess&&) = delete;

	SoapySDR::Device* operator->() { return &m_sdr; }
private:
	std::unique_lock<std::mutex> m_lock;
	SoapySDR::Device& m_sdr;
};


class Soapy {
public:
	// Opens a device by SoapySDR device string such as "driver=rtlsdr,serial=00000002"
	// or first SDR found (sound cards are skipped).
	explicit Soapy(const std::string& args = "");
	// Takes ownership of a device created with SoapySDR::Device::make(): Soapy calls unmake() on it.
	// nullptr opens nothing, call open() later.
	explicit Soapy(SoapySDR::Device* device);
	Soapy(const Soapy&) = delete;
	Soapy& operator=(const Soapy&) = delete;
	~Soapy();

	// For opening a device later
	void open(const std::string& args = "");
	void open(SoapySDR::Device* device);
	bool is_open() const { std::lock_guard<std::mutex> lock(m_mtx); return m_sdr != nullptr; }

	LockedAccess locked() { 
		if(!m_sdr) {
			throw std::runtime_error("SDR not set up");
		}
		// Race condition if other thread is closing - not supported
		return LockedAccess(m_mtx, *m_sdr);
	}
	
	int setup_rx();
	int setup_rx(SoapySDR::Kwargs streamArgs);
	// Activate the RX stream. flags/timeNs/numElems are passed to SoapySDR::activateStream;
	// timeNs is only meaningful together with SOAPY_SDR_HAS_TIME. If the stream is already
	// active the call returns 1 and the arguments are ignored.
	int start_rx(int flags = 0, long long timeNs = 0, size_t numElems = 0);
	int read_rx_blocking(int16_t* iq, size_t n, int timeout_us);
	// Same as above, but reports the SoapySDR flags and timestamp of the block. flags/timeNs are
	// outputs and are meaningful when the call returns a positive sample count.
	int read_rx_blocking(int16_t* iq, size_t n, int timeout_us, int& flags, long long& timeNs);
	int acq_rx_buffer(int16_t** iq, size_t *handle, int timeout_us);
	int acq_rx_buffer(int16_t** iq, size_t *handle, int timeout_us, int& flags, long long& timeNs);
	int rel_rx_buffer(size_t handle);
	int stop_rx(int flags = 0, long long timeNs = 0);
	void close_rx();

	int setup_tx();
	int setup_tx(SoapySDR::Kwargs streamArgs);
	// See start_rx() for the meaning of flags/timeNs/numElems.
	int start_tx(int flags = 0, long long timeNs = 0, size_t numElems = 0);
	int write_tx_blocking(int16_t* iq, size_t n, int timeout_us);
	// Writes all n samples, looping over partial writes by the device. A positive timeout_us is an
	// overall deadline for the whole buffer; negative or zero is passed to the device as-is.
	// Returns n on success, otherwise the negative SoapySDR error code. flags is in/out: its value
	// is passed to writeStream and is replaced by the last sub-write's output flags. timeNs is the
	// timestamp of the first sample and is only used with SOAPY_SDR_HAS_TIME; if the write is
	// split, only the first sub-write is timed (later ones are sent without a timestamp).
	// SOAPY_SDR_END_BURST combined with a device that returns partial writes is not supported.
	int write_tx_blocking(int16_t* iq, size_t n, int timeout_us, int& flags, long long timeNs);
	int stop_tx(int flags = 0, long long timeNs = 0);
	void close_tx();

	void close();


	bool is_rx_active() const { return m_rx_active.load(); }
	bool is_tx_active() const { return m_tx_active.load(); }

	// Text for a SoapySDR error code (SoapySDR::errToStr), or "UNKNOWN" if unrecognized.
	static const char* error_string(int ret);

private:
	// Throw std::runtime_error unless the device is open and the stream is set up. Caller holds the stream mutex.
	void require_rx_stream() const;
	void require_tx_stream() const;

	mutable std::mutex m_mtx;
	std::mutex m_mtx_rx;
	std::mutex m_mtx_tx;

	SoapySDR::Device *m_sdr;
	SoapySDR::Stream *m_rxStream;
	SoapySDR::Stream *m_txStream;

	std::atomic<bool> m_rx_active{false};
	std::atomic<bool> m_tx_active{false};
};
}
#endif // ANYSOAP_SOAPY_HPP