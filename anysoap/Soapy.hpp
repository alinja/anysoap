#ifndef SOAPY_HPP
#define SOAPY_HPP
#include <SoapySDR/Device.hpp>
#include <stdint.h>
#include <mutex>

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
	Soapy();
	~Soapy();

	int AutoOpen();
	//int SetOpenedDevice(SoapySDR::Device* sdr);
	
	int AutoConfigRx();
	//std::mutex& GetMutex();
	//SoapySDR::Device* GetDevice();
	LockedAccess Sdr() { return LockedAccess(_mtx, *_sdr); }
	
	int StartRx();
	int ReadRxBlocking(int16_t* d, int n, int timeout_us);
	int StopRx();

	int AutoClose();


private:

	std::mutex _mtx;
	
	SoapySDR::Device *_sdr;
	SoapySDR::Stream *_rxStream;
};
}
#endif // SOAPY_HPP
