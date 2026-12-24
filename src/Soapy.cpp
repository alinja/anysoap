#include <iostream>
#include <chrono>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Constants.h>

#include <anysoap/Soapy.hpp>

namespace anysoap {

Soapy::Soapy(std::string devicestr)
{
	m_sdr = 0;
	m_rxStream = 0;
	m_txStream = 0;
	if(!devicestr.empty()) {
		open_device_str(devicestr);
	}
}

Soapy::~Soapy() 
{
	close_all();
}

// Callers hold m_mtx_rx / m_mtx_tx, which also protect the stream pointers. close_all() closes the
// streams (clearing the pointers) before it releases the device, so a stream that is still set up
// implies a device that is still open.
void Soapy::require_rx_stream() const
{
	if(!m_sdr) {
		throw std::runtime_error("Soapy::require_rx_stream: SDR not set up");
	}
	if(!m_rxStream) {
		throw std::runtime_error("Soapy::require_rx_stream: RX stream not set up");
	}
}

void Soapy::require_tx_stream() const
{
	if(!m_sdr) {
		throw std::runtime_error("Soapy::require_tx_stream: SDR not set up");
	}
	if(!m_txStream) {
		throw std::runtime_error("Soapy::require_tx_stream: TX stream not set up");
	}
}

int Soapy::open_device_str(std::string devicestr)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_sdr) {
		throw std::runtime_error("Soapy::open_device_str: device already opened");
	}
	
	SoapySDR::Device *sdr = SoapySDR::Device::make(devicestr);
	if(!sdr) {
		throw std::runtime_error("Soapy::open_device_str: cannot open device");
	}
	
	m_sdr = sdr;
	return 1;
}

int Soapy::auto_open(std::string driver)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	if(m_sdr) {
		throw std::runtime_error("Soapy::auto_open: device already opened");
	}

	// List available devices
	SoapySDR::KwargsList results = SoapySDR::Device::enumerate();
	if(results.empty()) {
		throw std::runtime_error("Soapy::auto_open: no devices found");
	}
	std::cout << "Found " << results.size() << " device(s):" << std::endl;
	int choose = -1;
	int chooseany = -1;
	for(size_t i = 0; i < results.size(); i++) {
		std::cout << "  Device #" << i << ": " << results[i]["driver"] << ": " << results[i]["label"] << std::endl;
		if(choose < 0 && results[i]["driver"] != "audio") {
			chooseany = i;
			if( results[i]["driver"] == driver) {
				choose = i;
			}
		}
	}

	if(choose < 0)
		choose = chooseany;

	if(choose < 0) {
		throw std::runtime_error("Soapy::auto_open: no matching devices found");
	}
	// Use the first device
	SoapySDR::Kwargs args = results[choose];
	SoapySDR::Device *sdr = SoapySDR::Device::make(args);
	if(!sdr) {
		throw std::runtime_error("Soapy::auto_open: cannot open device");
	}
	
	m_sdr = sdr;
	return 1;
}

int Soapy::setup_rx()
{
	SoapySDR::Kwargs streamArgs;
	return setup_rx(streamArgs);
}

int Soapy::setup_rx(SoapySDR::Kwargs streamArgs)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockr(m_mtx_rx);
	if(!m_sdr) {
		throw std::runtime_error("Soapy::setup_rx: SDR not set up");
	}
	if(m_rxStream) {
		throw std::runtime_error("Soapy::setup_rx: stream already set up");
	}

	// Stream setup
	SoapySDR::Stream *rxStream = m_sdr->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, {0}, streamArgs);
	//size_t bufferSamples = m_sdr->getStreamMTU(rxStream);
	//std::cout << "StreamMTU size: " << bufferSamples << " samples" << std::endl;
	
	if(!rxStream) {
		//std::cerr << "Failed to setup stream!" << std::endl;
		throw std::runtime_error("Soapy::setup_rx: failed to set up stream");
		//return 0;
	}
	m_rxStream = rxStream;
	return 1;
}

int Soapy::start_rx(int flags, long long timeNs, size_t numElems)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockr(m_mtx_rx);

	if(!m_sdr) {
		throw std::runtime_error("Soapy::start_rx: SDR not set up");
	}
	if(!m_rxStream) {
		throw std::runtime_error("Soapy::start_rx: RX stream not set up");
	}
	if(m_rx_active) {
		return 1; // already active
	}

	int ret = m_sdr->activateStream(m_rxStream, flags, timeNs, numElems);
	if(ret) {
		throw std::runtime_error("Soapy::start_rx: failed to activate RX stream");
	}
	m_rx_active = true;
	return 1;
}

static void test_signal(int16_t* iq, size_t n)
{
	const bool test_sin = 0;
	if(test_sin) {
		static int sctr = 0;
		static double phase = 0;
		double f_per_fs = 0;
		for(size_t i=0; i<n; i++) {
			f_per_fs = 0.00107+0.00000002*sctr;
			//f_per_fs = 0.007;
			iq[i*2+0] = 20000 * cos(phase);
			iq[i*2+1] = 20000 * sin(phase);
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
		for(size_t i=0; i<n; i++) {
			iq[i*2+0] = 0;
			iq[i*2+1] = 0;
		}
		iq[0] = 30000;
		iq[1] = 30000;
	}
}

//Waits for n samples to arrive or less when timeout. Data appears in 128Ksample chunks with rtlsdr and hackrf. Limesdr = 1020/2040/4080 depending on latency param . overflow?
int Soapy::read_rx_blocking(int16_t* iq, size_t n, int timeout_us)
{
	int flags = 0;
	long long timeNs = 0;
	return read_rx_blocking(iq, n, timeout_us, flags, timeNs);
}

int Soapy::read_rx_blocking(int16_t* iq, size_t n, int timeout_us, int& flags, long long& timeNs)
{
	std::lock_guard<std::mutex> lockr(m_mtx_rx);
	require_rx_stream();

	// Read some samples
	int ret;
	void *buffs[] = {iq};
	ret = m_sdr->readStream(m_rxStream, buffs, n, flags, timeNs, timeout_us);
	if(ret < -1) {
		if(ret == -4 )
			std::cerr << "SOAPY_SDR_OVERFLOW" << std::endl;
		else
			std::cerr << "Error reading stream: " << ret << std::endl;
		//throw std::runtime_error("Soapy::read_rx_blocking: error reading stream");
	} else {
		if(ret == -1 ) {
			//std::cout << "Timeout" << std::endl;
		} else {
			//std::cout << "Read " << ret << " samples." << std::endl;
		}
	}

	test_signal(iq, n); //does nothing unless enabled
	return ret;
}

int Soapy::acq_rx_buffer(int16_t** iq, size_t *handle, int timeout_us)
{
	int flags = 0;
	long long timeNs = 0;
	return acq_rx_buffer(iq, handle, timeout_us, flags, timeNs);
}

int Soapy::acq_rx_buffer(int16_t** iq, size_t *handle, int timeout_us, int& flags, long long& timeNs)
{
	std::lock_guard<std::mutex> lockr(m_mtx_rx);
	require_rx_stream();

	// Read some samples
	int ret;

	ret = m_sdr->acquireReadBuffer(m_rxStream, *handle, (const void **)iq, flags, timeNs, timeout_us);
	if(ret < -1) {
		if(ret == -4 )
			std::cerr << "SOAPY_SDR_OVERFLOW" << std::endl;
		else
			std::cerr << "Error reading stream: " << ret << std::endl;
		//throw std::runtime_error("Soapy::acq_rx_buffer: error reading stream");
	} else {
		if(ret == -1 ) {
			//std::cout << "Timeout" << std::endl;
		} else {
			//std::cout << "Read " << ret << " samples." << *handle << std::endl;
		}
	}
	return ret;
}

int Soapy::rel_rx_buffer(size_t handle)
{
	std::lock_guard<std::mutex> lockr(m_mtx_rx);
	require_rx_stream();

	(void)m_sdr->releaseReadBuffer(m_rxStream, handle);

	return 0;
}

int Soapy::stop_rx(int flags, long long timeNs)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockr(m_mtx_rx);

	if(!m_sdr || !m_rxStream) {
		return 0; // nothing to stop
	}
	if(!m_rx_active) {
		return 0; // not active, nothing to deactivate
	}

	m_rx_active = false;
	return m_sdr->deactivateStream(m_rxStream, flags, timeNs);
}

void Soapy::close_rx()
{
	stop_rx();

	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockr(m_mtx_rx);

	if(m_rxStream) {
		m_sdr->closeStream(m_rxStream);
		m_rxStream = 0;
	}
}





int Soapy::setup_tx()
{
	SoapySDR::Kwargs streamArgs;
	return setup_tx(streamArgs);
}

int Soapy::setup_tx(SoapySDR::Kwargs streamArgs)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockt(m_mtx_tx);
	if(!m_sdr) {
		throw std::runtime_error("Soapy::setup_tx: SDR not set up");
	}
	if(m_txStream) {
		throw std::runtime_error("Soapy::setup_tx: stream already set up");
	}

	// Stream setup
	SoapySDR::Stream *txStream = m_sdr->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16, {0}, streamArgs);
	//size_t bufferSamples = m_sdr->getStreamMTU(txStream);
	//std::cout << "StreamMTU size: " << bufferSamples << " samples" << std::endl;
	
	if(!txStream) {
		throw std::runtime_error("Soapy::setup_tx: failed to set up stream");
	}
	m_txStream = txStream;
	return 1;
}

int Soapy::start_tx(int flags, long long timeNs, size_t numElems)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockt(m_mtx_tx);

	if(!m_sdr) {
		throw std::runtime_error("Soapy::start_tx: SDR not set up");
	}
	if(!m_txStream) {
		throw std::runtime_error("Soapy::start_tx: TX stream not set up");
	}
	if(m_tx_active) {
		return 1; // already active
	}

	int ret = m_sdr->activateStream(m_txStream, flags, timeNs, numElems);
	if(ret) {
		throw std::runtime_error("Soapy::start_tx: failed to activate TX stream");
	}
	m_tx_active = true;
	return 1;
}

//writes to tx buffer if al buffers are full, block until there is spce or timeout in case of timout nothing written. device driver writes in chunks todevice. underflow
//soapysdr typically pushes the data directly to device driver
//devices typically collect data up to 256Ksample chunk before subitting it to USB2, or 1020/2040 samples for USB3
//device may return a partial write or copy data to two chunks
//shorter-than chunck writes may send shorter USB packets
//devices block when max num of buffers are full, and this the only flow control currently
int Soapy::write_tx_blocking(int16_t* iq, size_t n, int timeout_us)
{
	int flags = 0;
	return write_tx_blocking(iq, n, timeout_us, flags, 0);
}

int Soapy::write_tx_blocking(int16_t* iq, size_t n, int timeout_us, int& flags, long long timeNs)
{
	std::lock_guard<std::mutex> lockt(m_mtx_tx);
	require_tx_stream();

	if(n == 0) {
		return 0;
	}

	const int inputFlags = flags;
	const bool hasDeadline = timeout_us > 0;
	const auto deadline = std::chrono::steady_clock::now()
		+ std::chrono::microseconds(hasDeadline ? timeout_us : 0);

	size_t written = 0;
	int last_flags = inputFlags;

	// A device may accept only part of the buffer or copy it to several chunks, so keep writing
	// the remainder. A positive timeout_us is an overall deadline for the whole buffer.
	while(written < n) {
		int chunkFlags = inputFlags;
		long long chunkTimeNs = timeNs;
		if(written > 0) {
			// Timestamp is for the first sample in the block
			chunkFlags &= ~SOAPY_SDR_HAS_TIME;
			chunkTimeNs = 0;
		}

		int callTimeout = timeout_us;
		if(hasDeadline) {
			const auto now = std::chrono::steady_clock::now();
			if(now >= deadline) {
				flags = chunkFlags;
				return SOAPY_SDR_TIMEOUT;
			}
			callTimeout = static_cast<int>(
				std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count());
			if(callTimeout <= 0) {
				callTimeout = 1;
			}
		}

		void *buffs[] = {iq + written * 2};
		int ret = m_sdr->writeStream(m_txStream, buffs, n - written,
			chunkFlags, chunkTimeNs, callTimeout);

		if(ret < 0) {
			if(ret == SOAPY_SDR_UNDERFLOW)
				std::cerr << "SOAPY_SDR_UNDERFLOW" << std::endl;
			else if(ret == SOAPY_SDR_TIMEOUT)
				std::cerr << "TX Timeout" << std::endl;
			else
				std::cerr << "Error writing stream: " << ret << std::endl;
			if(written > 0) {
				std::cerr << "TX: " << written << " of " << n
					<< " samples written before the error" << std::endl;
			}
			flags = chunkFlags;
			return ret;
		}
		if(ret == 0) {
			// No progress and no error: do not spin forever.
			std::cerr << "TX Timeout" << std::endl;
			flags = chunkFlags;
			return SOAPY_SDR_TIMEOUT;
		}

		size_t accepted = static_cast<size_t>(ret);
		if(accepted > n - written) {
			accepted = n - written;
		}
		written += accepted;
		last_flags = chunkFlags;
	}

	flags = last_flags;
	return static_cast<int>(written);
}

int Soapy::stop_tx(int flags, long long timeNs)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockt(m_mtx_tx);

	if(!m_sdr || !m_txStream) {
		return 0; // nothing to stop
	}
	if(!m_tx_active) {
		return 0; // not active, nothing to deactivate
	}

	m_tx_active = false;
	return m_sdr->deactivateStream(m_txStream, flags, timeNs);
}

void Soapy::close_tx()
{
	stop_tx();
	
	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockt(m_mtx_tx);

	if(m_txStream) {
		m_sdr->closeStream(m_txStream);
		m_txStream = 0;
	}
}



void Soapy::close_all()
{
	// stop both streams first (deactivate only if active)
	stop_rx();
	stop_tx();

	// Then close stream handles
	close_rx();
	close_tx();

	std::lock_guard<std::mutex> lock(m_mtx);
	std::lock_guard<std::mutex> lockr(m_mtx_rx);
	std::lock_guard<std::mutex> lockt(m_mtx_tx);

	if(m_sdr) {
		SoapySDR::Device::unmake(m_sdr);
		m_sdr = 0;
	}
}

}