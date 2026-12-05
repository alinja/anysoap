#ifndef ANYSOAP_TX_THREAD_HPP
#define ANYSOAP_TX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "HalfbandDecimator.hpp"
#include "IqCompensator.hpp"
#include "IqModulator.hpp"

//
// Organizes the TX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * DC compensation
// * IQ demodulation
// * Polyphase interpolation with Halfband pre-filters
//
#include "RxThread.hpp"

namespace anysoap {

class TxCallbackIf {
public:
	virtual ~TxCallbackIf() = default;
	//virtual void ReceiverCallbackFn(int16_t* d, int n) = 0;
	virtual size_t AnysoapTxCallback(int16_t* d, int n) = 0;
};

/*typedef enum {
	INPUT_BW_DIV_4,
	INPUT_BW_DIV_8,
	INPUT_BW_DIV_16,
	INPUT_BW_DIV_32,
	INPUT_BW_DIV_64
} inputBandwidth;*/

class TxThread {
public:
	TxThread(int block_size = 1024*16);
	TxThread(const TxThread&) = delete;
	TxThread& operator=(const TxThread&) = delete;
	~TxThread();

	//void SetCompensator(bool dc = true);
	void SetModulation(double freq_normalized);
	//void SetDecimationHb(int ratio, inputBandwidth bw);
	void SetInterpolationPoly(uint32_t decimationRatio_q28);
	uint32_t SetInterpolation(double ratio, inputBandwidth bw=INPUT_BW_DIV_16);
	//void TuneDecimation(uint32_t decimationRatio_q28);
	void Start(Soapy *soapy, TxCallbackIf* cb);
	void Stop();

private:
	void workerFunction();

	std::mutex m_mtx;
	std::thread m_worker;
	std::atomic<bool> m_stop_flag;
	Soapy* m_soapy;
	uint32_t m_decimationRatio_q28;
	int m_hbDecimateStages;
	int m_blockSize;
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
	PolyInterpolator* m_int_poly0;
	TxCallbackIf* m_cb;
};

}

#endif // ANYSOAP_TX_THREAD_HPP
