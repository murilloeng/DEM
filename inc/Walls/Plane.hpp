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
			const double* point(void) const;
			const double* normal(void) const;

			//geometry
			double distance(const double*) const;

		protected:
			//data
			double m_point[3];
			double m_normal[3];
		};
	}
}
