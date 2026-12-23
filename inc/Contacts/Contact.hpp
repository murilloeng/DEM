#pragma once

namespace dem
{
	namespace walls
	{
		class Plane;
	}
	namespace particles
	{
		class Particle;
	}
}

namespace dem
{
	namespace contacts
	{
		class Contact
		{
		public:
			//constructor
			Contact(void);

			//destructor
			~Contact(void);

			//data
			double stiffness(double);
			double stiffness(void) const;

			double restitution(double);
			double restitution(void) const;

			double friction(double);
			double friction(void) const;

			double rolling(double);
			double rolling(void) const;

			double stiffness_ratio(double);
			double stiffness_ratio(void) const;

			//analysis
			void check(void) const;
			double damping(double) const;
			double duration(double) const;
			double damping_ratio(void) const;

			//forces
			bool apply(particles::Particle*, const walls::Plane*) const;
			bool apply(particles::Particle*, particles::Particle*) const;
			bool force(const particles::Particle*, const walls::Plane*, double*) const;
			bool force(const particles::Particle*, const particles::Particle*, double*) const;

		protected:
			//forces
			double force_normal(double, double, double) const;

			//data
			double m_rolling;
			double m_friction;
			double m_stiffness;
			double m_restitution;
			double m_damping_ratio;
			double m_stiffness_ratio;
		};
	}
}
