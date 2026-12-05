#ifndef ANYSOAP_RX_THREAD_HPP
#define ANYSOAP_RX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "PolyInterpolator.hpp"
#include "HalfbandDecimator.hpp"
#include "IqCompensator.hpp"
#include "IqModulator.hpp"

//
// Organizes the RX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * DC compensation
// * IQ demodulation
// * Polyphase decimation with Halfband pre-filters
//

namespace anysoap {

class RxCallbackIf {
public:
	virtual ~RxCallbackIf() = default;
	virtual void AnysoapRxCallback(int16_t* d, int n) = 0;
};

typedef enum {
	INPUT_BW_DIV_4,
	INPUT_BW_DIV_8,
	INPUT_BW_DIV_16,
	INPUT_BW_DIV_32,
	INPUT_BW_DIV_64
} inputBandwidth;

class RxThread {
public:
	RxThread(int block_size = 1024*16);
	RxThread(const RxThread&) = delete;
	RxThread& operator=(const RxThread&) = delete;
	~RxThread();

	void SetCompensator(bool dc = true);
	void SetModulation(double freq_normalized);
	void SetDecimationHb(int ratio, inputBandwidth bw);
	void SetDecimationPoly(uint32_t decimationRatio_q28);
	uint32_t SetDecimation(double ratio, inputBandwidth bw=INPUT_BW_DIV_16);
	void TuneDecimation(uint32_t decimationRatio_q28);
	void Start(Soapy *soapy, RxCallbackIf* cb);
	void Stop();

private:
	void workerFunction();

	std::mutex m_mtx;
	std::thread m_worker;
	std::atomic<bool> m_stop_flag;
	Soapy* m_soapy;
	uint32_t m_decimationRatio_q28;
	int m_hbDecimateStages;
	int m_readBlockSize;
	int m_readTimeOut;
	
	int16_t* m_dec_buffer1;
	int16_t* m_dec_buffer0;

	IqModulator* m_iq_mod;
	IqCompensator* m_comp;
	HalfbandDecimator* m_decH3;
	HalfbandDecimator* m_decH2;
	HalfbandDecimator* m_decH1;
	HalfbandDecimator* m_decH0;
	PolyDecimator* m_dec_poly1;
	PolyDecimator* m_dec_poly0;
	PolyInterpolator* m_test0;
	RxCallbackIf* m_cb;
};

}

#endif // ANYSOAP_RX_THREAD_HPP
