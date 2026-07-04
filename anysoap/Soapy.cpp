#include <iostream>
#include <chrono>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>

#include "Soapy.hpp"

namespace anysoap {

Soapy::Soapy(std::string devicestr)
{
	_sdr = 0;
	_rxStream = 0;
	if(!devicestr.empty()) {
		OpenDeviceStr(devicestr);
	}
}

Soapy::~Soapy() 
{
	CloseAll();
}

int Soapy::OpenDeviceStr(std::string devicestr)
{
	std::lock_guard<std::mutex> lock(_mtx);
	if(_sdr) {
		throw std::runtime_error("Device already opened");
	}
	
	SoapySDR::Device *sdr = SoapySDR::Device::make(devicestr);
	if (!sdr) {
		throw std::runtime_error("Cannot open device");
	}
	
	_sdr = sdr;
	return 1;
}

int Soapy::AutoOpen(std::string driver)
{
	std::lock_guard<std::mutex> lock(_mtx);
	if(_sdr) {
		throw std::runtime_error("Device already opened");
	}

	// List available devices
	SoapySDR::KwargsList results = SoapySDR::Device::enumerate();
	if (results.empty()) {
		throw std::runtime_error("No devices found");
	}
	std::cout << "Found " << results.size() << " device(s):" << std::endl;
	int choose = -1;
	int chooseany = -1;
	for (size_t i = 0; i < results.size(); i++) {
		std::cout << "  Device #" << i << ": " << results[i]["driver"] << ": " << results[i]["label"] << std::endl;
		if(choose < 0 && results[i]["driver"] != "audio") {
			chooseany = i;
			if( results[i]["driver"] == driver) {
				choose = i;
			}
		}
	}

	if (choose < 0)
		choose = chooseany;

	if (choose < 0) {
		throw std::runtime_error("No matching devices found");
	}
	// Use the first device
	SoapySDR::Kwargs args = results[choose];
	SoapySDR::Device *sdr = SoapySDR::Device::make(args);
	if (!sdr) {
		throw std::runtime_error("Cannot open device");
	}
	
	_sdr = sdr;
	return 1;
}

int Soapy::SetupRx()
{
	//std::lock_guard<std::mutex> lock(_mtx);
	std::lock_guard<std::mutex> lock(_mtxRx);
	if(!_sdr) {
		throw std::runtime_error("SDR not set up");
	}
	if(_rxStream) {
		throw std::runtime_error("Stream already set up");
	}

	//TODO
	SoapySDR::Kwargs streamArgs;
	//streamArgs["buflen"] = "131072";
	//streamArgs["buflen"] = "8192";
	//streamArgs["buffers"] = "8";      // 8 ring buffers
	//streamArgs["bufferLength"] = "32768"; 
	//streamArgs["bufferLength"] = "65536"; 
	//streamArgs["numBuffers"] = "16";
	//streamArgs["latency"] = "1.0";
	//streamArgs["linkFormat"] = "CS16";

	// Stream setup
	SoapySDR::Stream *rxStream = _sdr->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, {0}, streamArgs);
	//size_t bufferSamples = _sdr->getStreamMTU(rxStream);
	//std::cout << "StreamMTU size: " << bufferSamples << " samples" << std::endl;
	
	if (!rxStream) {
		//std::cerr << "Failed to setup stream!" << std::endl;
		throw std::runtime_error("Failed to setup stream!");
		//return 0;
	}
	_rxStream = rxStream;
	return 1;
}

int Soapy::StartRx()
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	int ret = _sdr->activateStream(_rxStream);
	if (ret) {
		//std::cerr << "Failed to activate stream!" << ret << std::endl;
		throw std::runtime_error("Failed to activate stream!");
		//return 0;
	}
	return 1;
}

static void test_signal(int16_t* d, int n)
{
	const bool test_sin = 1;
	if(test_sin) {
		static int sctr = 0;
		static double phase = 0;
		double f_per_fs = 0;
		for(int i=0; i<n; i++) {
			f_per_fs = 0.00107+0.00000002*sctr;
			f_per_fs = 0.497;
			d[i*2+0] = 20000 * cos(phase);
			d[i*2+1] = 20000 * sin(phase);
			phase += 2*M_PI*f_per_fs;
			sctr++;
		}
		if(f_per_fs>1.0) {
			sctr=0;
			std::cout << "*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n*\n" << std::endl;
			std::cout << "f_per_fs=" << f_per_fs << std::endl;
		}
	}
	const bool test_imp = 0;
	if(test_imp) {
		for(int i=0; i<n; i++) {
			d[i*2+0] = 0;
			d[i*2+1] = 0;
		}
		d[0] = 30000;
		d[1] = 30000;
	}
}

//Waits for n samples to arrive or less when timeout. Data appears if 128K chunks with rtlsdr and hackrf. Limesdr < 4K 
int Soapy::ReadRxBlocking(int16_t* d, int n, int timeout_us)
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	// Read some samples
	int ret;
	long long timeNs;
	int flags;
	void *buffs[] = {d};
	ret = _sdr->readStream(_rxStream, buffs, n, flags, timeNs, timeout_us);
	if (ret < -1) {
		if(ret == -4 )
			std::cerr << "SOAPY_SDR_OVERFLOW" << std::endl;
		else
			std::cerr << "Error reading stream: " << ret << std::endl;
		//throw std::runtime_error("Error reading stream!");
	} else {
		if(ret == -1 )
			std::cout << "Timeout" << std::endl;
		else {
			//std::cout << "Read " << ret << " samples." << std::endl;
		}
	}

	//test_signal(d, n);
	return ret;
}

int Soapy::AcqRxBuffer(int16_t** d, size_t *handle, int timeout_us)
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	// Read some samples
	int ret;
	long long timeNs;
	int flags;

	ret = _sdr->acquireReadBuffer(_rxStream, *handle, (const void **)d, flags, timeNs, timeout_us);
	if (ret < -1) {
		if(ret == -4 )
			std::cerr << "SOAPY_SDR_OVERFLOW" << std::endl;
		else
			std::cerr << "Error reading stream: " << ret << std::endl;
		//throw std::runtime_error("Error reading stream!");
	} else {
		if(ret == -1 )
			std::cout << "Timeout" << std::endl;
		else {
			//std::cout << "Read " << ret << " samples." << *handle << std::endl;
		}
	}
	return ret;
}

int Soapy::RelRxBuffer(size_t handle)
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	_sdr->releaseReadBuffer(_rxStream, handle);

	return 0;
}

void Soapy::StopRx()
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	_sdr->deactivateStream(_rxStream);
}

void Soapy::CloseRx()
{
	
	std::lock_guard<std::mutex> lock(_mtxRx);

	if(_rxStream) {
		_sdr->closeStream(_rxStream);
		_rxStream = 0;
	}
}

void Soapy::CloseAll()
{
	//TODO
	//StopRx();
	
	CloseRx();
	
	std::lock_guard<std::mutex> lock(_mtx);

	if(_sdr) {
		SoapySDR::Device::unmake(_sdr);
		_sdr = 0;
	}
}

}