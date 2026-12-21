//std
#include <cmath>
#include <stdexcept>

//DEM
#include "DEM/inc/Model.hpp"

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

	particles::Particle* Model::particle(uint32_t index) const
	{
		return m_particles[index];
	}
	const std::vector<particles::Particle*>& Model::particles(void) const
	{
		return m_particles;
	}

	//create
	void Model::create_particle(const double* position, double radius, double density)
	{
		m_particles.push_back(new particles::Particle(position, radius, density));
	}

	//solve
	void Model::clear(void)
	{
		for(particles::Particle* particle : m_particles) delete particle;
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
	}
	void Model::setup(void)
	{
		m_time = 0;
		m_counter = 0;
		m_record_positions.clear();
	}
	void Model::update(void)
	{
		//semi-implicit Euler: forces -> velocities -> positions
		for(particles::Particle* particle : m_particles)
		{
			particle->force_reset();
			particle->force_add(m_gravity, particle->mass());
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