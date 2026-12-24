#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include <anysoap/IqCompensator.hpp>

namespace anysoap {

IqCompensator::IqCompensator()
{
	m_dc_acc_i = 0;
	m_dc_acc_q = 0;
}

size_t IqCompensator::process_block(int16_t* iq_in, size_t n, int16_t* iq_out) 
{
	size_t oidx = 0;
	const int acc_q_size = 32;
	const int mu_shift = 24;

	for(size_t i = 0; i < n; ++i) {
		int16_t sample_i = iq_in[i << 1];
		int16_t sample_q = iq_in[(i << 1) + 1];

		m_dc_acc_i = (((int64_t)sample_i<<acc_q_size) >> mu_shift) + (m_dc_acc_i - (m_dc_acc_i >> mu_shift));
		m_dc_acc_q = (((int64_t)sample_q<<acc_q_size) >> mu_shift) + (m_dc_acc_q - (m_dc_acc_q >> mu_shift));
		
		iq_out[oidx*2]   = sample_i - (m_dc_acc_i >> acc_q_size);
		iq_out[oidx*2+1] = sample_q - (m_dc_acc_q >> acc_q_size);
		oidx += 1;
	}

	return oidx;
}

}
