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
			m_mass{4 * M_PI * density * radius * radius * radius / 3}, m_birth{0}, m_radius{radius}, m_density{density}, m_force{0, 0, 0}, m_omega{0, 0, 0}, m_position{position[0], position[1], position[2]}, m_velocity{0, 0, 0}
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
			return m_mass;
		}
		double Particle::birth(void) const
		{
			return m_birth;
		}
		double Particle::birth(double birth)
		{
			return m_birth = birth;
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
		const double* Particle::omega(void) const
		{
			return m_omega;
		}
		const double* Particle::omega(const double* omega)
		{
			for(unsigned i = 0; i < 3; i++) m_omega[i] = omega[i];
			return m_omega;
		}
		const double* Particle::position(void) const
		{
			return m_position;
		}
		const double* Particle::position(const double* position)
		{
			for(unsigned i = 0; i < 3; i++) m_position[i] = position[i];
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
			m_force[0] = m_force[1] = m_force[2] = 0;
		}
		void Particle::force_add(const double* force, double scale)
		{
			m_force[0] += scale * force[0];
			m_force[1] += scale * force[1];
			m_force[2] += scale * force[2];
		}

		//analysis
		void Particle::check(void) const
		{
			if(m_radius <= 0) throw std::runtime_error("Particle: radius must be positive!");
			if(m_density <= 0) throw std::runtime_error("Particle: density must be positive!");
		}
		void Particle::update(double step)
		{
			//data
			const double m = m_mass;
			//velocity
			m_velocity[0] += step * m_force[0] / m;
			m_velocity[1] += step * m_force[1] / m;
			m_velocity[2] += step * m_force[2] / m;
			//position
			m_position[0] += step * m_velocity[0];
			m_position[1] += step * m_velocity[1];
			m_position[2] += step * m_velocity[2];
		}
	}
}