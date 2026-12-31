#include <iostream>
#include <fstream>
#include <cstdint>
#include <string>
#include <vector>
#include <cstdlib>
#include <chrono>
#include <csignal>
#include <thread>
#include <stdio.h>

#include <SoapySDR/Device.hpp>

#include <anysoap/anysoap.hpp>

static volatile std::sig_atomic_t g_stop = 0;
static void handle_sigint(int) { g_stop = 1; }

bool save_iq_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1) {

    std::ofstream out(filename);
    if(!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for(size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[2 * i];
        int16_t q_part = raw_data[2 * i + 1];
        out << i_part;
        if(q_part >= 0) {
            out << "+";
        }
        out << q_part << "i";

        if(columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if(i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if(columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

#include <fftw3.h>
static void fft_print(int16_t* iq, int n)
{
	fftw_complex* in  = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);
	fftw_complex* out = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);

	for(int i = 0; i < n; ++i) {
		in[i][0] = iq[i*2];
		in[i][1] = iq[i*2+1];
	}

	fftw_plan p_forward = fftw_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE);
	fftw_execute(p_forward);

	int binsize = 16;
	for(int i = 0; i < n; i+=binsize) {
		float ampl2 = 0;
		for(int j=0; j<binsize; j++) {
			int k = (i+n/2)%n + j;
			ampl2 += out[k][0]*out[k][0] + out[k][1]*out[k][1];
		}
		ampl2 /= binsize;
		float rms = sqrt(ampl2/n);
		float dbfsb = 20*log10(rms/(0x7fff));
		int bar = (80+dbfsb)/1;
		if( dbfsb < -100) dbfsb = -100;
		//std::cout << i << ": " << ampl2 << "\n";
		//std::cout << i << ": " << dbfsb << "\n";
		std::cout << i << ": " ;
		for(int j=0; j<bar; j++) {
			if(j%10==9)
				std::cout << "|";
			else
				std::cout << "*";
		}
		std::cout << "\n";
	}

	float sum = 0;
	for(int i=0; i<n; i++) {
		float ampl2 = out[i][0]*out[i][0] + out[i][1]*out[i][1];
		sum += ampl2/n;
	}
	float rms = sqrt(sum/n);
	float dbfs = 20*log10(rms/(0x7fff));
	std::cout << "FFTRms: " << rms << "\t" << dbfs << " dBfs" << std::endl;


}
static void sum_print(int16_t* iq, size_t n)
{
	int64_t sum = 0;
	for(size_t idx = 0; idx < n; idx++) {
		int16_t i = iq[idx*2];
		int16_t q = iq[idx*2+1];
		//std::cout << i << " " << q << std::endl;
		int64_t ampl2 = i*i + q*q;
		sum += ampl2;
	}

	//std::cout << "sum: " << sum << std::endl;
	double rms = sqrt(sum/n);
	double dbfs = 20*log10(rms/(0x7fff));
	std::cout << "Rms: " << rms << "\t" << dbfs << " dBfs" << std::endl;
}

class TestRxHandler : public anysoap::RxCallbackIf {
public:
	virtual void anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs);
};

void TestRxHandler::anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs)
{
	(void)flags;
	(void)timeNs;
	static int print_ctr=0;
	static size_t sample_ctr=0;
	static auto start_time = std::chrono::steady_clock::now();

	//std::this_thread::sleep_for(std::chrono::milliseconds(100));
	
	//std::cout << "Main Read " << n << " samples." << std::endl;
	sample_ctr += n;
	if(print_ctr++%16 == 0) {

		
		auto now = std::chrono::steady_clock::now();
		auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
		if(elapsed_ms > 200) {
			
			if(n>=512) {
				fft_print(iq, 512);
			}
			sum_print(iq, n);
			
			std::cout << "===== N=" << n << " " << elapsed_ms << "ms fs: " << (sample_ctr*0.001/elapsed_ms) << " MSPS" << std::endl;
			//read with f=dlmread('capt.txt'); freqz(f/2^15); stem(f)
			save_iq_int16_to_octave("capt.txt", iq, n);

			start_time = now;
			sample_ctr = 0;
		}
	}
}

int main(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	std::signal(SIGINT, handle_sigint);

	try {
		// TestRxHandler does all the work with received samples while main thread sleeps
		TestRxHandler rxCallBack = TestRxHandler();

		// Soapy object wraps the device, handling locking and stuff
		anysoap::Soapy sdr;
		//anysoap::Soapy sdr = anysoap::Soapy("driver=rtlsdr");

		// Configure thru locked access
		// Set Samplerate and BW so that hw filter attenuates aliases from outside sampling band low enough
		sdr.locked()->setSampleRate(SOAPY_SDR_RX, 0, 2.0e6);
		sdr.locked()->setBandwidth(SOAPY_SDR_RX, 0, 1.5e6); 
		sdr.locked()->setFrequency(SOAPY_SDR_RX, 0, 92.6e6);
		sdr.locked()->setGain(SOAPY_SDR_RX, 0, 60.0);
		sdr.setup_rx();

		// Rxthread organizes the sample processing in RX direction
		anysoap::RxThread rx = anysoap::RxThread();
		rx.set_compensator();
		rx.set_decimation(2.0/0.2); //default UsableOBw::OutNyq85
		//rx.set_decimation_hb(8, anysoap::RxThread::UsableHbBw::InFsDiv16); rx.set_decimation_poly(0x14070000);
		//rx.set_decimation_hb(4, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0x28700000);
		//rx.set_decimation_hb(2, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0x50300000);
		//rx.set_decimation_hb(1, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0xa0700000);
		
		rx.start(&sdr, &rxCallBack);

		// Wait for Ctrl-C and stop data flow
		while(!g_stop) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
	
		rx.stop();
		const anysoap::StreamStats stats = rx.stats();
		std::cout << "RX stats: overflows=" << stats.overflows
			<< " underflows=" << stats.underflows
			<< " timeouts=" << stats.timeouts
			<< " errors=" << stats.errors << std::endl;
		sdr.close();
	}
	catch (const std::exception &ex) {
		std::cerr << "Exception: " << ex.what() << std::endl;
	}
	
	std::cout << "Done!" << std::endl;
	
	return EXIT_SUCCESS;
}
