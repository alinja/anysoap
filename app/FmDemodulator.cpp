#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cmath>

#include "FmDemodulator.hpp"

//chebyshev minmax atan2
//z2 = z * z
//angle = z * (1.0 - z2 * (0.3333333 - z2 * (0.2 - z2 * (0.1428571 - z2 * 0.1111111))))

/*static int16_t saturate_to_int16(int64_t value) {
	if (value > 32767) return 32767;
	if (value < -32768) return -32768;
	return static_cast<int16_t>(value);
}*/

FmDemodulator::FmDemodulator(double max_deviation_normalized)
{
	m_prev_i = 0;
	m_prev_q = 0;
	m_deltaphi_maxdeviation =  16384.0 / (max_deviation_normalized * 2 * M_PI);
}



#define CORDIC_STAGES 15

static const int16_t cordic_angles[15] = {
    4096, 2418, 1278,  649,  326,  163,   81,   41,
      20,   10,    5,    3,    1,    1,    0
};

// returns [-16384, 16384], corresponding to [-PI, PI]
int16_t approx_atan2_cordic(int32_t y, int32_t x) {
    if (x == 0 && y == 0) return 0;

    int32_t current_x = x;
    int32_t current_y = y;
    int32_t angle = 0;

    if (x < 0) {
        if (y >= 0) {
            current_x = y;
            current_y = -x;
            angle = 8192;  // +PI/2
        } else {
            current_x = -y;
            current_y = x;
            angle = -8192; // -PI/2
        }
    }

    // CORDIC-iterations
    for (int i = 0; i < CORDIC_STAGES; i++) {
        int32_t next_x;
        int32_t next_y;

        if (current_y >= 0) {
            next_x = current_x + (current_y >> i);
            next_y = current_y - (current_x >> i);
            angle += cordic_angles[i];
        } else {
            next_x = current_x - (current_y >> i);
            next_y = current_y + (current_x >> i);
            angle -= cordic_angles[i];
        }

        current_x = next_x;
        current_y = next_y;
    }

    if (x < 0) {
        if (y >= 0) {
            angle = 16384 - (8192 - angle);
        } else {
            angle = -16384 - (-8192 - angle);
        }
    }

    if (angle > 16384) angle = 16384;
    if (angle < -16384) angle = -16384;

    return (int16_t)angle;
}



int32_t fast_atan2_i32_16bit(int32_t y, int32_t x) {
    static const int32_t cordic_angles[] = {
        16384, 9672, 5110, 2594, 1302, 652, 326, 163,
        81,    41,   20,   10,   5,    3,   1,   1
    };

    if (x == 0 && y == 0) {
        return 0;
    }

    int32_t angle = 0;
    int32_t xi = x;
    int32_t yi = y;

    if (xi < 0) {
        if (yi >= 0) {
            xi = -xi;
            yi = -yi;
            angle += 65536; // +pi
        } else {
            xi = -xi;
            yi = -yi;
            angle -= 65536; // -pi
        }
    }

    uint32_t abs_xi = (xi < 0) ? -xi : xi;
    uint32_t abs_yi = (yi < 0) ? -yi : yi;
    uint32_t max_val = (abs_xi > abs_yi) ? abs_xi : abs_yi;

    if (max_val > 0) {
        int leading_zeros = __builtin_clz(max_val);
        int shift = leading_zeros - 3;
        
        if (shift > 0) {
            xi <<= shift;
            yi <<= shift;
        } else if (shift < 0) {
            xi >>= -shift;
            yi >>= -shift;
        }
    }

    for (int i = 0; i < 16; i++) {
        int32_t x_new;
        if (yi >= 0) {
            x_new = xi + (yi >> i);
            yi = yi - (xi >> i);
            angle += cordic_angles[i];
        } else {
            x_new = xi - (yi >> i);
            yi = yi + (xi >> i);
            angle -= cordic_angles[i];
        }
        xi = x_new;
    }

    return angle;
}


//Full angle calculation
size_t FmDemodulator::processBlock(int16_t* d_in, size_t n, int16_t* d_out) 
{
	size_t oidx = 0;

	for (size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = d_in[i << 1] >> 1;
		int16_t sample_q = d_in[(i << 1) + 1] >> 1;
		
		// delta = sample/prev without dividing by abs(prev)^2 = sample*prev':
		int32_t delta_i = sample_i*m_prev_i + sample_q*m_prev_q;
		int32_t delta_q = sample_q*m_prev_i - sample_i*m_prev_q;
		m_prev_i = sample_i;
		m_prev_q = sample_q;
		
		float delta_phase = std::atan2((float)delta_q, (float)delta_i);
		//float delta_phase = approx_atan2_cordic(delta_q>>1, delta_i>>1) * M_PI / 16384.0;
		//float delta_phase = (float)fast_atan2_i32_16bit(delta_q, delta_i) * M_PI / 65536.0;
		//std::cout << "delta_q " << delta_q << " " << delta_i << std::endl;
		//std::cout << "delta_phase " << delta_phase << " " << delta_phase2 << std::endl;
		
		d_out[oidx*2]   = delta_phase * m_deltaphi_maxdeviation;
		d_out[oidx*2+1] = 0;
		oidx += 1;
	}

	return oidx;
}

// Output imaginary part of diff, works monotonically to about pi/2, usable for binary FSK
size_t FmDemodulator::processBlock2(int16_t* d_in, size_t n, int16_t* d_out) 
{
	size_t oidx = 0;

	for (size_t i = 0; i < n; ++i) {
		//Double ring buffer for maskless data access
		int16_t sample_i = d_in[i << 1] >> 1;
		int16_t sample_q = d_in[(i << 1) + 1] >> 1;
		
		// delta = sample/prev without dividing by abs(prev)^2 = sample*prev':
		//int32_t delta_i = sample_i*m_prev_i + sample_q*m_prev_q;
		int32_t delta_q = sample_q*m_prev_i - sample_i*m_prev_q;
		int32_t ampl2 = m_prev_i*m_prev_i + m_prev_q*m_prev_q;
		ampl2 /= 16384;
		if(ampl2 == 0)
			ampl2 = 1;
		//delta_i /= ampl2;
		delta_q /= ampl2;
		m_prev_i = sample_i;
		m_prev_q = sample_q;
		
		
		d_out[oidx*2]   = delta_q;
		d_out[oidx*2+1] = 0;
		//d_out[oidx*2]   = delta_i;
		//d_out[oidx*2+1] = delta_q;
		oidx += 1;
	}

	return oidx;
}
