#pragma once

namespace dem
{
	namespace walls
	{
		class Plane
		{
		public:
			//constructor
			Plane(const double*, const double*);

			//destructor
			~Plane(void);

			//data
			double ramp(double);
			double ramp(void) const;

			const double* point(void) const;
			const double* normal(void) const;

			const double* omega(void) const;
			const double* omega(const double*);

			const double* center(void) const;
			const double* center(const double*);

			//geometry
			double distance(const double*) const;

			//motion
			double angle(double) const;
			void rotation(double, double*) const;
			void state(double, double*, double*, double*) const;

		protected:
			//data
			double m_ramp;
			double m_point[3];
			double m_omega[3];
			double m_center[3];
			double m_normal[3];
		};
	}
}
