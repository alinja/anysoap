#ifndef AS_RX_THREAD_HPP
#define AS_RX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "HalfbandDecimator.hpp"
//#include "HalfbandDecimatorD.hpp"

namespace anysoap {

class RxCallbackIf {
public:
	virtual ~RxCallbackIf() = default;
	virtual void ReceiverCallbackFn(int16_t* d, int n) = 0;
};

/*typedef enum {
	BY1_NONE,	
	BY2_BW1_4, // Decimate by 2, usable BW 1/4 of input nyquist, 70dB alias attn
	BY2_BW1_8,
	BY4_BW1_8,
	BY2_BW1_8_60DB,
	BY2_BW1_4_80DB,
	BY2_BW1_8_80DB,
	BY2_BW1_16_45DB
} halfbandMode;
*/
typedef enum {
	INPUT_BW_DIV_4,
	INPUT_BW_DIV_8,
	INPUT_BW_DIV_16,
	INPUT_BW_DIV_32,
	INPUT_BW_DIV_64
} inputBandwidth;

class RxThread {
public:
	RxThread();
	~RxThread();

	void SetDecimationHb(int ratio, inputBandwidth bw);
	void SetDecimationPoly(uint32_t decimationRatio_q28);
	uint32_t SetDecimation(double ratio, inputBandwidth bw=INPUT_BW_DIV_16);
	void TuneDecimation(uint32_t decimationRatio_q28);
	void Start(Soapy *soapy, RxCallbackIf* cb);
	void Stop();

private:
	void workerFunction();

	std::mutex _mtx;
	std::thread _worker;
	std::atomic<bool> _stop_flag;
	Soapy* _soapy;
	uint32_t _decimationRatio_q28;
	int _hbDecimateStages;
	int _readBlockSize;
	int _readTimeOut;
	
	int16_t* _dec_buffer1;
	int16_t* _dec_buffer0;

	HalfbandDecimator* _decH3;
	HalfbandDecimator* _decH2;
	HalfbandDecimator* _decH1;
	HalfbandDecimator* _decH0;
	PolyDecimator* _dec_poly1;
	PolyDecimator* _dec_poly0;
	RxCallbackIf* _cb;
};

}

#endif // AS_RX_THREAD_HPP
