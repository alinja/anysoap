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
// ReadRxBlocking() waits for n samples to arrive in Soapy device's buffer or less when timeout. Data appears in 128Ksample chunks with rtlsdr and hackrf. Limesdr = 1280/2040/4080 depending on latency param 
//
// Reading, writing and buffer access throw std::runtime_error when the device is not open or the stream is not set up
// (or was closed), instead of touching a missing device.
//

namespace anysoap {
	
//Locks mutex in constructor, releases in destructor after sdr is referenced via ->
class LockedAccess {
public:
	LockedAccess(std::mutex& m, SoapySDR::Device& d) : m_lock(m), m_sdr(d) {}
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
	Soapy(std::string devicestr = "");
	Soapy(const Soapy&) = delete;
	Soapy& operator=(const Soapy&) = delete;
	~Soapy();

	int OpenDeviceStr(std::string devicestr = "");
	int AutoOpen(std::string driver = "");
	//int SetOpenedDevice(SoapySDR::Device* sdr);
	
	LockedAccess Locked() { 
		if(!m_sdr) {
			throw std::runtime_error("SDR not set up");
		}
		// Race condition if other thread is closing - not supported
		return LockedAccess(m_mtx, *m_sdr);
	}
	
	int SetupRx();
	int SetupRx(SoapySDR::Kwargs streamArgs);
	// Activate the RX stream. flags/timeNs/numElems are passed to SoapySDR::activateStream;
	// timeNs is only meaningful together with SOAPY_SDR_HAS_TIME. If the stream is already
	// active the call returns 1 and the arguments are ignored.
	int StartRx(int flags = 0, long long timeNs = 0, size_t numElems = 0);
	int ReadRxBlocking(int16_t* d, size_t n, int timeout_us);
	// Same as above, but reports the SoapySDR flags and timestamp of the block. flags/timeNs are
	// outputs and are meaningful when the call returns a positive sample count.
	int ReadRxBlocking(int16_t* d, size_t n, int timeout_us, int& flags, long long& timeNs);
	int AcqRxBuffer(int16_t** d, size_t *handle, int timeout_us);
	int AcqRxBuffer(int16_t** d, size_t *handle, int timeout_us, int& flags, long long& timeNs);
	int RelRxBuffer(size_t handle);
	int StopRx(int flags = 0, long long timeNs = 0);
	void CloseRx();

	int SetupTx();
	int SetupTx(SoapySDR::Kwargs streamArgs);
	// See StartRx() for the meaning of flags/timeNs/numElems.
	int StartTx(int flags = 0, long long timeNs = 0, size_t numElems = 0);
	int WriteTxBlocking(int16_t* d, size_t n, int timeout_us);
	// Writes all n samples, looping over partial writes by the device. A positive timeout_us is an
	// overall deadline for the whole buffer; negative or zero is passed to the device as-is.
	// Returns n on success, otherwise the negative SoapySDR error code. flags is in/out: its value
	// is passed to writeStream and is replaced by the last sub-write's output flags. timeNs is the
	// timestamp of the first sample and is only used with SOAPY_SDR_HAS_TIME; if the write is
	// split, only the first sub-write is timed (later ones are sent without a timestamp).
	// SOAPY_SDR_END_BURST combined with a device that returns partial writes is not supported.
	int WriteTxBlocking(int16_t* d, size_t n, int timeout_us, int& flags, long long timeNs);
	int StopTx(int flags = 0, long long timeNs = 0);
	void CloseTx();

	void CloseAll();


	bool isRxActive() const { return m_rx_active.load(); }
	bool isTxActive() const { return m_tx_active.load(); }

private:
	// Throw std::runtime_error unless the device is open and the stream is set up. Caller holds the stream mutex.
	void requireRxStream() const;
	void requireTxStream() const;

	std::mutex m_mtx;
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