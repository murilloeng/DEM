//std
#include <cmath>
#include <stdexcept>

//DEM
#include "DEM/inc/Walls/Plane.hpp"

namespace dem
{
	namespace walls
	{
		//constructor
		Plane::Plane(const double* point, const double* normal) : m_ramp{0}, m_omega{0, 0, 0}, m_center{0, 0, 0}
		{
			//norm
			const double s = sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
			if(s == 0) throw std::runtime_error("Plane: normal must be non-zero!");
			//data
			for(unsigned i = 0; i < 3; i++)
			{
				m_point[i] = point[i];
				m_normal[i] = normal[i] / s;
			}
		}

		//destructor
		Plane::~Plane(void)
		{
			return;
		}

		//data
		double Plane::ramp(void) const
		{
			return m_ramp;
		}
		double Plane::ramp(double ramp)
		{
			return m_ramp = ramp;
		}

		const double* Plane::point(void) const
		{
			return m_point;
		}
		const double* Plane::normal(void) const
		{
			return m_normal;
		}

		const double* Plane::omega(void) const
		{
			return m_omega;
		}
		const double* Plane::omega(const double* omega)
		{
			for(unsigned i = 0; i < 3; i++) m_omega[i] = omega[i];
			return m_omega;
		}

		const double* Plane::center(void) const
		{
			return m_center;
		}
		const double* Plane::center(const double* center)
		{
			for(unsigned i = 0; i < 3; i++) m_center[i] = center[i];
			return m_center;
		}

		//geometry
		double Plane::distance(const double* x) const
		{
			//signed distance, positive on the normal side
			double d = 0;
			for(unsigned i = 0; i < 3; i++) d += (x[i] - m_point[i]) * m_normal[i];
			return d;
		}

		//motion
		double Plane::angle(double t) const
		{
			//rotation angle about omega: speed grows linearly up to |omega| during the ramp
			const double w = sqrt(m_omega[0] * m_omega[0] + m_omega[1] * m_omega[1] + m_omega[2] * m_omega[2]);
			return t < m_ramp ? w * t * t / (2 * m_ramp) : w * (t - m_ramp / 2);
		}
		void Plane::rotation(double t, double* R) const
		{
			//rotation matrix (row major) about omega by angle(t)
			const double w = sqrt(m_omega[0] * m_omega[0] + m_omega[1] * m_omega[1] + m_omega[2] * m_omega[2]);
			const double a = angle(t), c = cos(a), s = sin(a);
			const double k[] = {w ? m_omega[0] / w : 0, w ? m_omega[1] / w : 0, w ? m_omega[2] / w : 1};
			R[0] = c + k[0] * k[0] * (1 - c);
			R[1] = k[0] * k[1] * (1 - c) - k[2] * s;
			R[2] = k[0] * k[2] * (1 - c) + k[1] * s;
			R[3] = k[1] * k[0] * (1 - c) + k[2] * s;
			R[4] = c + k[1] * k[1] * (1 - c);
			R[5] = k[1] * k[2] * (1 - c) - k[0] * s;
			R[6] = k[2] * k[0] * (1 - c) - k[1] * s;
			R[7] = k[2] * k[1] * (1 - c) + k[0] * s;
			R[8] = c + k[2] * k[2] * (1 - c);
		}
		void Plane::state(double t, double* point, double* normal, double* omega) const
		{
			//rotation
			double R[9];
			rotation(t, R);
			const double f = m_ramp > 0 ? fmin(t / m_ramp, 1.0) : 1.0;
			const double d[] = {m_point[0] - m_center[0], m_point[1] - m_center[1], m_point[2] - m_center[2]};
			//state
			for(unsigned i = 0; i < 3; i++)
			{
				omega[i] = f * m_omega[i];
				point[i] = m_center[i] + R[3 * i + 0] * d[0] + R[3 * i + 1] * d[1] + R[3 * i + 2] * d[2];
				normal[i] = R[3 * i + 0] * m_normal[0] + R[3 * i + 1] * m_normal[1] + R[3 * i + 2] * m_normal[2];
			}
		}
	}
}
