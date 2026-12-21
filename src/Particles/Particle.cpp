//std
#include <cmath>
#include <stdexcept>

//DEM
#include "DEM/inc/Particles/Particle.hpp"

namespace dem
{
	namespace particles
	{
		//constructor
		Particle::Particle(const double* position, double radius, double density) :
			m_radius(radius), m_density(density), m_force{0, 0, 0}, m_position{position[0], position[1], position[2]}, m_velocity{0, 0, 0}
		{
			return;
		}

		//destructor
		Particle::~Particle(void)
		{
			return;
		}

		//data
		double Particle::mass(void) const
		{
			return 4 * M_PI * m_density * m_radius * m_radius * m_radius / 3;
		}
		double Particle::radius(void) const
		{
			return m_radius;
		}
		double Particle::density(void) const
		{
			return m_density;
		}

		const double* Particle::force(void) const
		{
			return m_force;
		}
		const double* Particle::position(void) const
		{
			return m_position;
		}
		const double* Particle::velocity(void) const
		{
			return m_velocity;
		}
		const double* Particle::velocity(const double* velocity)
		{
			for(unsigned i = 0; i < 3; i++) m_velocity[i] = velocity[i];
			return m_velocity;
		}

		//forces
		void Particle::force_reset(void)
		{
			for(unsigned i = 0; i < 3; i++) m_force[i] = 0;
		}
		void Particle::force_add(const double* force, double scale)
		{
			for(unsigned i = 0; i < 3; i++) m_force[i] += scale * force[i];
		}

		//analysis
		void Particle::check(void) const
		{
			if(m_radius <= 0) throw std::runtime_error("Particle: radius must be positive!");
			if(m_density <= 0) throw std::runtime_error("Particle: density must be positive!");
		}
		void Particle::update(double step)
		{
			const double m = mass();
			for(unsigned i = 0; i < 3; i++)
			{
				m_velocity[i] += step * m_force[i] / m;
				m_position[i] += step * m_velocity[i];
			}
		}
	}
}