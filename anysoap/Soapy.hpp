#ifndef SOAPY_HPP
#define SOAPY_HPP
#include <SoapySDR/Device.hpp>
#include <stdint.h>
#include <mutex>
#include <atomic>

//
// Wrapper of a SoapySDR device. Device string can be used to configure the device
//
// ReadRxBlocking() waits for n samples to arrive in Soapy device's buffer or less when timeout. Data appears in 128Ksample chunks with rtlsdr and hackrf. Limesdr = 1020/2040/4080 depending on latency param 
//
//

namespace anysoap {
	
//Locks mutex in constructor, releases in destructor after sdr is referenced via ->
class LockedAccess {
public:
	LockedAccess(std::mutex& m, SoapySDR::Device& d) : _lock(m), _sdr(d) {}
	LockedAccess(const LockedAccess&) = delete;
	LockedAccess& operator=(const LockedAccess&) = delete;
	LockedAccess(LockedAccess&&) = delete;
	LockedAccess& operator=(LockedAccess&&) = delete;

	SoapySDR::Device* operator->() { return &_sdr; }
private:
	std::unique_lock<std::mutex> _lock;
	SoapySDR::Device& _sdr;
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
		if(!_sdr) {
			throw std::runtime_error("SDR not set up");
		}
		return LockedAccess(_mtx, *_sdr);
	}
	
	int SetupRx();
	int SetupRx(SoapySDR::Kwargs streamArgs);
	int StartRx();
	int ReadRxBlocking(int16_t* d, int n, int timeout_us);
	int AcqRxBuffer(int16_t** d, size_t *handle, int timeout_us);
	int RelRxBuffer(size_t handle);
	void StopRx();
	void CloseRx();

	int SetupTx();
	int SetupTx(SoapySDR::Kwargs streamArgs);
	int StartTx();
	int WriteTxBlocking(int16_t* d, int n, int timeout_us);
	void StopTx();
	void CloseTx();

	void CloseAll();


	bool isRxActive() const { return _rx_active.load(); }
	bool isTxActive() const { return _tx_active.load(); }

private:

	std::mutex _mtx;
	std::mutex _mtxRx;
	std::mutex _mtxTx;
	
	SoapySDR::Device *_sdr;
	SoapySDR::Stream *_rxStream;
	SoapySDR::Stream *_txStream;

	std::atomic<bool> _rx_active{false};
	std::atomic<bool> _tx_active{false};
};
}
#endif // SOAPY_HPP
