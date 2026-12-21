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
		Plane::Plane(const double* point, const double* normal)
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
		const double* Plane::point(void) const
		{
			return m_point;
		}
		const double* Plane::normal(void) const
		{
			return m_normal;
		}

		//geometry
		double Plane::distance(const double* x) const
		{
			//signed distance, positive on the normal side
			double d = 0;
			for(unsigned i = 0; i < 3; i++) d += (x[i] - m_point[i]) * m_normal[i];
			return d;
		}
	}
}
