#pragma once

namespace dem
{
	class Model;
}

namespace dem
{
	namespace particles
	{
		class Particle
		{
		public:
			//constructor
			Particle(const double*, double, double);

			//destructor
			virtual ~Particle(void);

			//data
			double mass(void) const;
			double birth(double);
			double birth(void) const;
			double radius(void) const;
			double density(void) const;

			const double* force(void) const;
			const double* omega(void) const;
			const double* omega(const double*);
			const double* position(void) const;
			const double* position(const double*);
			const double* velocity(void) const;
			const double* velocity(const double*);

			//forces
			void force_reset(void);
			void force_add(const double*, double = 1);

			//analysis
			virtual void check(void) const;
			virtual void update(double);

		protected:
			//data
			double m_mass;
			double m_birth;
			double m_radius;
			double m_density;
			double m_force[3];
			double m_omega[3];
			double m_position[3];
			double m_velocity[3];
		};
	}
}
