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
	_txStream = 0;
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
	SoapySDR::Kwargs streamArgs;
	return SetupRx(streamArgs);
}

int Soapy::SetupRx(SoapySDR::Kwargs streamArgs)
{
	//std::lock_guard<std::mutex> lock(_mtx);
	std::lock_guard<std::mutex> lock(_mtxRx);
	if(!_sdr) {
		throw std::runtime_error("SDR not set up");
	}
	if(_rxStream) {
		throw std::runtime_error("Stream already set up");
	}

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

	if(!_sdr) {
		throw std::runtime_error("SDR not set up");
	}
	if(!_rxStream) {
		throw std::runtime_error("RX stream not set up");
	}
	if(_rx_active) {
		return 1; // already active
	}

	int ret = _sdr->activateStream(_rxStream);
	if (ret) {
		throw std::runtime_error("Failed to activate RX stream!");
	}
	_rx_active = true;
	return 1;
}

static void test_signal(int16_t* d, int n)
{
	const bool test_sin = 0;
	if(test_sin) {
		static int sctr = 0;
		static double phase = 0;
		double f_per_fs = 0;
		for(int i=0; i<n; i++) {
			f_per_fs = 0.00107+0.00000002*sctr;
			//f_per_fs = 0.007;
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

//Waits for n samples to arrive or less when timeout. Data appears in 128Ksample chunks with rtlsdr and hackrf. Limesdr = 1020/2040/4080 depending on latency param . overflow?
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
		if(ret == -1 ) {
			//std::cout << "Timeout" << std::endl;
		} else {
			//std::cout << "Read " << ret << " samples." << std::endl;
		}
	}

	test_signal(d, n); //does nothing unless enabled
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
		if(ret == -1 ) {
			//std::cout << "Timeout" << std::endl;
		} else {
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

	if(!_sdr || !_rxStream) {
		return; // nothing to stop
	}
	if(!_rx_active) {
		return; // not active, nothing to deactivate
	}

	_sdr->deactivateStream(_rxStream);
	_rx_active = false;
}

void Soapy::CloseRx()
{
	std::lock_guard<std::mutex> lock(_mtxRx);

	if(_rx_active) {
		_sdr->deactivateStream(_rxStream);
		_rx_active = false;
	}

	if(_rxStream) {
		_sdr->closeStream(_rxStream);
		_rxStream = 0;
	}
}





int Soapy::SetupTx()
{
	SoapySDR::Kwargs streamArgs;
	return SetupTx(streamArgs);
}

int Soapy::SetupTx(SoapySDR::Kwargs streamArgs)
{
	std::lock_guard<std::mutex> lock(_mtxTx);
	if(!_sdr) {
		throw std::runtime_error("SDR not set up");
	}
	if(_txStream) {
		throw std::runtime_error("Stream already set up");
	}

	// Stream setup
	SoapySDR::Stream *txStream = _sdr->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16, {0}, streamArgs);
	//size_t bufferSamples = _sdr->getStreamMTU(txStream);
	//std::cout << "StreamMTU size: " << bufferSamples << " samples" << std::endl;
	
	if (!txStream) {
		throw std::runtime_error("Failed to setup stream!");
	}
	_txStream = txStream;
	return 1;
}

int Soapy::StartTx()
{
	std::lock_guard<std::mutex> lock(_mtxTx);

	if(!_sdr) {
		throw std::runtime_error("SDR not set up");
	}
	if(!_txStream) {
		throw std::runtime_error("TX stream not set up");
	}
	if(_tx_active) {
		return 1; // already active
	}

	int ret = _sdr->activateStream(_txStream);
	if (ret) {
		throw std::runtime_error("Failed to activate TX stream!");
	}
	_tx_active = true;
	return 1;
}

//writes to tx buffer if al buffers are full, block until there is spce or timeout in case of timout nothing written. device driver writes in chunks todevice. underflow
int Soapy::WriteTxBlocking(int16_t* d, int n, int timeout_us)
{
	std::lock_guard<std::mutex> lock(_mtxTx);

	// Read some samples
	int ret;
	long long timeNs = 0;
	int flags;
	void *buffs[] = {d};
	ret = _sdr->writeStream(_txStream, buffs, n, flags, timeNs, timeout_us);
	if (ret != n) {
		if(ret == -7 )
			std::cerr << "SOAPY_SDR_UNDERFLOW" << std::endl;
		else if(ret == -1 ) {
			std::cout << "TX Timeout" << std::endl;
		} else {
			std::cerr << "Error writing stream: " << ret << std::endl;
		}
	} else {
		//std::cout << "Wrote " << ret << " samples." << std::endl;
	}

	//test_signal(d, n);
	return ret;
}

void Soapy::StopTx()
{
	std::lock_guard<std::mutex> lock(_mtxTx);

	if(!_sdr || !_txStream) {
		return; // nothing to stop
	}
	if(!_tx_active) {
		return; // not active, nothing to deactivate
	}

	_sdr->deactivateStream(_txStream);
	_tx_active = false;
}

void Soapy::CloseTx()
{
	
	std::lock_guard<std::mutex> lock(_mtxTx);

	if(_tx_active) {
		_sdr->deactivateStream(_txStream);
		_tx_active = false;
	}

	if(_txStream) {
		_sdr->closeStream(_txStream);
		_txStream = 0;
	}
}



void Soapy::CloseAll()
{
	// Stop both streams first (deactivate only if active)
	StopRx();
	StopTx();

	// Then close stream handles
	CloseRx();
	CloseTx();

	std::lock_guard<std::mutex> lock(_mtx);

	if(_sdr) {
		SoapySDR::Device::unmake(_sdr);
		_sdr = 0;
	}
}

}