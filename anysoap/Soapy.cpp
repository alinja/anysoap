#include <iostream>
#include <chrono>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>

#include "Soapy.hpp"

namespace anysoap {

Soapy::Soapy()
{
	
}

Soapy::~Soapy() 
{
	//stop();
}

int Soapy::AutoOpen()
{
	std::lock_guard<std::mutex> lock(_mtx);

	// List available devices
	SoapySDR::KwargsList results = SoapySDR::Device::enumerate();
	if (results.empty()) {
		std::cerr << "No SoapySDR devices found!" << std::endl;
		return 0;
	}
	std::cout << "Found " << results.size() << " device(s):" << std::endl;
	int choose = -1;
	for (size_t i = 0; i < results.size(); i++) {
		std::cout << "  Device #" << i << ": " << results[i]["driver"] << ": " << results[i]["label"] << std::endl;
		if(choose < 0 && results[i]["driver"] != "audio") {
			choose = i;
		}
	}

	// Use the first device
	SoapySDR::Kwargs args = results[choose];
	args["reset"] = "1";
	SoapySDR::Device *sdr = SoapySDR::Device::make(args);
	if (!sdr) {
		std::cerr << "Failed to open device!" << std::endl;
		return 0;
	}
	
	_sdr = sdr;
	return 1;
}

int Soapy::AutoConfigRx()
{
	std::lock_guard<std::mutex> lock(_mtx);

	// Configure RX
	_sdr->setSampleRate(SOAPY_SDR_RX, 0, 1.0e6);
	_sdr->setBandwidth(SOAPY_SDR_RX, 0, 0.75e6);
	_sdr->setFrequency(SOAPY_SDR_RX, 0, 100.0e6);
	_sdr->setGain(SOAPY_SDR_RX, 0, 40.0);

	return 1;
}

int Soapy::StartRx()
{
	std::lock_guard<std::mutex> lock(_mtx);

	SoapySDR::Kwargs streamArgs;
	//streamArgs["buflen"] = "262144"; // 256 KB
	//streamArgs["buffers"] = "4";      // 8 ring buffers

	// Stream setup
	SoapySDR::Stream *rxStream = _sdr->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, {0}, streamArgs);
	//size_t bufferSamples = _sdr->getStreamMTU(rxStream);
	//std::cout << "Current buffer size: " << bufferSamples << " samples" << std::endl;
	
	if (!rxStream) {
		std::cerr << "Failed to setup stream!" << std::endl;
		return 0;
	}

	_sdr->activateStream(rxStream);
	_rxStream = rxStream;
	return 1;
}

int Soapy::ReadRxBlocking(int16_t* d, int n, int timeout_us)
{
	std::lock_guard<std::mutex> lock(_mtx);

	// Read some samples
	int ret;
	long long timeNs;
	int flags;
	void *buffs[] = {d};
	ret = _sdr->readStream(_rxStream, buffs, n, flags, timeNs, timeout_us);
	if (ret < -1) {
		std::cerr << "Error reading stream: " << ret << std::endl;
	} else {
		//std::cout << "Read " << ret << " samples." << std::endl;
	}
	return ret;
}

int Soapy::StopRx()
{
	std::lock_guard<std::mutex> lock(_mtx);

	_sdr->deactivateStream(_rxStream);

	return 1;
}

int Soapy::AutoClose()
{
	std::lock_guard<std::mutex> lock(_mtx);

	// Cleanup
	_sdr->closeStream(_rxStream);
	SoapySDR::Device::unmake(_sdr);
	return 1;

}

}