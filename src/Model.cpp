//std
#include <cmath>
#include <cstdio>
#include <stdexcept>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Walls/Plane.hpp"
#include "DEM/inc/Particles/Particle.hpp"

namespace dem
{
	//constructor
	Model::Model(void) : m_time(0), m_step(1.00e-03), m_time_max(1.00e+00), m_gravity{0, 0, -9.81}, m_record(1), m_counter(0)
	{
		return;
	}

	//destructor
	Model::~Model(void)
	{
		clear();
	}

	//data
	double Model::time(void) const
	{
		return m_time;
	}

	double Model::step(void) const
	{
		return m_step;
	}
	double Model::step(double step)
	{
		return m_step = step;
	}

	double Model::time_max(void) const
	{
		return m_time_max;
	}
	double Model::time_max(double time_max)
	{
		return m_time_max = time_max;
	}

	const double* Model::gravity(void) const
	{
		return m_gravity;
	}
	const double* Model::gravity(const double* gravity)
	{
		for(uint32_t i = 0; i < 3; i++) m_gravity[i] = gravity[i];
		return m_gravity;
	}

	uint32_t Model::record(void) const
	{
		return m_record;
	}
	uint32_t Model::record(uint32_t record)
	{
		return m_record = record;
	}

	uint32_t Model::record_steps(void) const
	{
		return m_particles.empty() ? 0 : uint32_t(m_record_positions.size() / (3 * m_particles.size()));
	}
	const double* Model::record_position(uint32_t step, uint32_t index) const
	{
		return m_record_positions.data() + 3 * (step * m_particles.size() + index);
	}

	contacts::Contact& Model::contact(void)
	{
		return m_contact;
	}
	const contacts::Contact& Model::contact(void) const
	{
		return m_contact;
	}

	walls::Plane* Model::plane(uint32_t index) const
	{
		return m_planes[index];
	}
	const std::vector<walls::Plane*>& Model::planes(void) const
	{
		return m_planes;
	}

	particles::Particle* Model::particle(uint32_t index) const
	{
		return m_particles[index];
	}
	const std::vector<particles::Particle*>& Model::particles(void) const
	{
		return m_particles;
	}

	//create
	void Model::create_plane(const double* point, const double* normal)
	{
		m_planes.push_back(new walls::Plane(point, normal));
	}
	void Model::create_particle(const double* position, double radius, double density)
	{
		m_particles.push_back(new particles::Particle(position, radius, density));
	}

	//solve
	void Model::clear(void)
	{
		for(walls::Plane* plane : m_planes) delete plane;
		for(particles::Particle* particle : m_particles) delete particle;
		m_planes.clear();
		m_particles.clear();
		m_record_positions.clear();
	}
	void Model::solve(void)
	{
		check();
		setup();
		record_state();
		while(m_time + 0.5 * m_step < m_time_max)
		{
			update();
			m_counter++;
			m_time += m_step;
			if(m_counter % m_record == 0) record_state();
		}
	}
	void Model::check(void)
	{
		if(m_step <= 0) throw std::runtime_error("Model: time step must be positive!");
		if(m_time_max <= 0) throw std::runtime_error("Model: maximum time must be positive!");
		if(m_record == 0) throw std::runtime_error("Model: record interval must be positive!");
		for(const particles::Particle* particle : m_particles) particle->check();
		//contacts
		if(m_particles.size() > 1 || (!m_particles.empty() && !m_planes.empty()))
		{
			//time step (at least 10 steps per contact)
			m_contact.check();
			double mass_min = m_particles[0]->mass();
			for(const particles::Particle* particle : m_particles) mass_min = fmin(mass_min, particle->mass());
			const double t_c = m_contact.duration(m_particles.size() > 1 ? mass_min / 2 : mass_min);
			if(m_step > t_c / 10)
			{
				char message[256];
				sprintf(message, "Model: time step %.2e too large for contact duration %.2e (use step <= %.2e)!", m_step, t_c, t_c / 10);
				throw std::runtime_error(message);
			}
		}
	}
	void Model::setup(void)
	{
		m_time = 0;
		m_counter = 0;
		m_record_positions.clear();
	}
	void Model::update(void)
	{
		//external forces
		for(particles::Particle* particle : m_particles)
		{
			particle->force_reset();
			particle->force_add(m_gravity, particle->mass());
		}
		//contacts: particle-particle (brute force)
		const uint32_t np = uint32_t(m_particles.size());
		for(uint32_t i = 0; i < np; i++)
		{
			for(uint32_t j = i + 1; j < np; j++)
			{
				m_contact.apply(m_particles[i], m_particles[j]);
			}
		}
		//contacts: particle-wall
		for(particles::Particle* particle : m_particles)
		{
			for(const walls::Plane* plane : m_planes)
			{
				m_contact.apply(particle, plane);
			}
		}
		//semi-implicit Euler: velocities -> positions
		for(particles::Particle* particle : m_particles)
		{
			particle->update(m_step);
		}
	}
	void Model::record_state(void)
	{
		for(const particles::Particle* particle : m_particles)
		{
			m_record_positions.insert(m_record_positions.end(), particle->position(), particle->position() + 3);
		}
	}
}
