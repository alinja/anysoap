#ifndef ANYSOAP_IQ_COMPENSATOR_HPP
#define ANYSOAP_IQ_COMPENSATOR_HPP

#include <vector>
#include <cstdint>
#include <cstddef>

//
// IqCompensator compensates input DC offset (and possibly IQ imbalances in future?)
//

namespace anysoap {

class IqCompensator {
public:
	IqCompensator();

	size_t process_block(int16_t* d_in, size_t n, int16_t* d_out);
	//size_t process_block2(int16_t* d_in, size_t n, int16_t* d_out);

private:
	//int32_t m_dc_acc_i;
	//int32_t m_dc_acc_q;
	int64_t m_dc_acc_i;
	int64_t m_dc_acc_q;
};

}
#endif // ANYSOAP_IQ_COMPENSATOR_HPP
