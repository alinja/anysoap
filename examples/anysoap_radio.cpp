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

#include "FmDemodulator.hpp"
#include "FmRadioMpxDecoder.hpp"
#include "AlsaThread.hpp"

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
	fftw_destroy_plan(p_forward);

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

	fftw_free(in);
	fftw_free(out);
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

AlsaThread *gAlsa;
FmDemodulator *gFmDemod;
FmRadioMpxDecoder *gFmDecoder;
anysoap::PolyDecimator *gDecim;

class TestRxHandler : public anysoap::RxCallbackIf {
public:
	virtual void anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs);
};

// This callback is called from RX thread, with locks released
void TestRxHandler::anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs)
{
	(void)flags;
	(void)timeNs;
	static int print_ctr=0;
	static size_t sample_ctr=0;
	static auto start_time = std::chrono::steady_clock::now();
	int16_t buf_dem[1024*16];
	int16_t buf_mpx_baseband[1024*16];
	int16_t buf_audio[1024*16];

	size_t n_dem = gFmDemod->process_block(iq, n, buf_dem);
	size_t n_mpx_baseband = gDecim->process_block(buf_dem, n_dem, buf_mpx_baseband);
	size_t n_audio = gFmDecoder->process_block(buf_mpx_baseband, n_mpx_baseband, buf_audio);
	
    std::vector<int16_t> chunk(buf_audio, buf_audio+n_audio*2);
	gAlsa->add_samples(chunk);

	//std::cout << "Main Read " << n << " samples." << std::endl;
	sample_ctr += n;
	if(print_ctr++%64 == 0) {
		auto now = std::chrono::steady_clock::now();
		auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
		if(elapsed_ms > 200) {
			if(n>=256) {
				fft_print(iq, 256);
			}
			sum_print(iq, n);
			
			std::cout << "===== N=" << n << " " << elapsed_ms << "ms fs: " << (sample_ctr*0.001/elapsed_ms) << " MSPS" << std::endl;
			//read with f=dlmread('capt.txt'); freqz(f/2^15); stem(f)
			save_iq_int16_to_octave("capt.txt", iq, n);
			
			//read with f=dlmread('capt.txt'); freqz(f/2^15); iq=dlmread('demod.txt'); stem(iq)
			save_iq_int16_to_octave("demod.txt", buf_audio, n_audio);

			start_time = now;
			sample_ctr = 0;
		}
	}
}

int main(int argc, char *argv[])
{
	std::signal(SIGINT, handle_sigint);

	int offtune_khz = 50;
	double rx_freq = 89.8e6;
	double fs = 2.0e6;
	double fs_demod = 48000.0*6;
	(void)argc;
	(void)argv;
	try {
		//
		// FM radio decoding to audio rate (as an example callback consuming the received samples)
		//
		gFmDemod = new FmDemodulator(75000.0/fs_demod);
		gDecim = new anysoap::PolyDecimator(0x60000000, 1);
		gFmDecoder = new FmRadioMpxDecoder();
		TestRxHandler rxCallBack = TestRxHandler();

		// Audio output
		gAlsa = new AlsaThread("default", 48000, 2);

		//
		// Soapy device and decimation pipeline setup
		//
		anysoap::Soapy sdr;
		
		// First choose center freq and analog BW so that desired signal fits in +/-BW/2
		sdr.locked()->setFrequency(SOAPY_SDR_RX, 0, rx_freq + offtune_khz*1000.0);
		sdr.locked()->setBandwidth(SOAPY_SDR_RX, 0, 0.5e6);
		
		// Choose samplerate so high that analog filter attenuates signals 
		// from alias frequencies by a desired amount (see your sdr/chip specs)
		sdr.locked()->setSampleRate(SOAPY_SDR_RX, 0, fs);
		
		// Choose gain so that everything in analog BW window fits in baseband ADC dynamic range (to avoid clipping)
		sdr.locked()->setGain(SOAPY_SDR_RX, 0, 85.0);

		// Setup the Soapy stream level
		SoapySDR::Kwargs streamArgs;
		streamArgs["latency"] = "1.0";
		sdr.setup_rx(streamArgs);

		// Create a receiver thread that will start calling callback when samples arrive
		anysoap::RxThread rx = anysoap::RxThread(1024*16);
		//rx.set_compensator();
		rx.set_frequency_shift(offtune_khz*1000.0/fs);
		
		// Setup decimation from SDR sample rate to fixed multiple of audio sample rate
		rx.set_decimation(fs/fs_demod, anysoap::UsableOBw::OutNyq85); 
		rx.start(&sdr, &rxCallBack);

		// Start audio output thread after a delay, assuming callback has pushed already
		// enough audio samples to the buffer
		std::this_thread::sleep_for(std::chrono::milliseconds(200));
		if(!gAlsa->start()) {
			throw std::runtime_error("Alsa start failed");
			return 1;
		}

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
