//std
#include <cmath>
#include <chrono>
#include <algorithm>
#include <cstdio>
#include <stdexcept>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Walls/Plane.hpp"
#include "DEM/inc/Particles/Particle.hpp"

namespace dem
{
	//constructor
	Model::Model(void) : m_time(0), m_step(1.00e-03), m_time_max(1.00e+00), m_gravity{0, 0, -9.81}, m_silent(false), m_record(1), m_counter(0), m_cell_size(0), m_radius_max(0), m_cell_min{0, 0, 0}, m_cell_count{0, 0, 0}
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

	bool Model::silent(void) const
	{
		return m_silent;
	}
	bool Model::silent(bool silent)
	{
		return m_silent = silent;
	}

	uint32_t Model::record_steps(void) const
	{
		return m_particles.empty() ? 0 : uint32_t(m_record_positions.size() / (3 * m_particles.size()));
	}
	const float* Model::record_position(uint32_t step, uint32_t index) const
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
		const auto t0 = std::chrono::steady_clock::now();
		const uint32_t ns = uint32_t(m_time_max / m_step + 0.5);
		while(m_time + 0.5 * m_step < m_time_max)
		{
			update();
			m_counter++;
			m_time += m_step;
			if(m_counter % m_record == 0) record_state();
			if(!m_silent && (m_counter % std::max(ns / 20, 1u) == 0 || m_counter == ns))
			{
				const double te = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
				printf("step: %d / %d time: %.3e elapsed: %.1f s remaining: %.1f s\n", m_counter, ns, m_time, te, te * (ns - m_counter) / m_counter);
			}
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
		m_radius_max = 0;
		m_record_positions.clear();
		for(const particles::Particle* particle : m_particles) m_radius_max = fmax(m_radius_max, particle->radius());
	}
	void Model::update(void)
	{
		//forces
		contact_grid();
		contact_forces();
		//semi-implicit Euler: velocities -> positions
		const uint32_t np = uint32_t(m_particles.size());
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			m_particles[i]->update(m_step);
		}
	}
	void Model::record_state(void)
	{
		for(const particles::Particle* particle : m_particles)
		{
			const double* x = particle->position();
			m_record_positions.push_back(float(x[0]));
			m_record_positions.push_back(float(x[1]));
			m_record_positions.push_back(float(x[2]));
		}
	}

	//contacts
	void Model::contact_grid(void)
	{
		//data
		const uint32_t np = uint32_t(m_particles.size());
		if(np == 0) return;
		//bounds
		double x_min[] = {+INFINITY, +INFINITY, +INFINITY};
		double x_max[] = {-INFINITY, -INFINITY, -INFINITY};
		#pragma omp parallel for reduction(min:x_min[:3]) reduction(max:x_max[:3]) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			const double* x = m_particles[i]->position();
			for(uint32_t j = 0; j < 3; j++)
			{
				x_min[j] = fmin(x_min[j], x[j]);
				x_max[j] = fmax(x_max[j], x[j]);
			}
		}
		//cells: size >= largest contact distance, at most ~2 cells per particle
		m_cell_size = 2 * m_radius_max;
		while(true)
		{
			double nc = 1;
			for(uint32_t j = 0; j < 3; j++)
			{
				m_cell_min[j] = x_min[j];
				m_cell_count[j] = uint32_t((x_max[j] - x_min[j]) / m_cell_size) + 1;
				nc *= m_cell_count[j];
			}
			if(nc <= 2.0 * np + 64) break;
			m_cell_size *= cbrt(nc / (2.0 * np + 64)) * 1.01;
		}
		//index
		const uint32_t nc = m_cell_count[0] * m_cell_count[1] * m_cell_count[2];
		m_cell_index.resize(np);
		m_cell_items.resize(np);
		m_cell_start.assign(nc + 1, 0);
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			uint32_t c[3];
			const double* x = m_particles[i]->position();
			for(uint32_t j = 0; j < 3; j++)
			{
				c[j] = std::min(uint32_t((x[j] - m_cell_min[j]) / m_cell_size), m_cell_count[j] - 1);
			}
			m_cell_index[i] = c[0] + m_cell_count[0] * (c[1] + m_cell_count[1] * c[2]);
		}
		//counting sort
		for(uint32_t i = 0; i < np; i++) m_cell_start[m_cell_index[i] + 1]++;
		for(uint32_t c = 0; c < nc; c++) m_cell_start[c + 1] += m_cell_start[c];
		std::vector<uint32_t> position(m_cell_start.begin(), m_cell_start.end() - 1);
		for(uint32_t i = 0; i < np; i++) m_cell_items[position[m_cell_index[i]]++] = i;
	}
	void Model::contact_forces(void)
	{
		//data
		const uint32_t np = uint32_t(m_particles.size());
		const uint32_t n0 = m_cell_count[0], n1 = m_cell_count[1], n2 = m_cell_count[2];
		//particles
		#pragma omp parallel for schedule(dynamic, 256) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			//gravity
			particles::Particle* particle = m_particles[i];
			const double m = particle->mass();
			double f[] = {m * m_gravity[0], m * m_gravity[1], m * m_gravity[2]};
			//cell
			const uint32_t c = m_cell_index[i];
			const uint32_t c0 = c % n0, c1 = (c / n0) % n1, c2 = c / (n0 * n1);
			//particle-particle: neighbor cells
			for(uint32_t k2 = c2 ? c2 - 1 : 0; k2 <= std::min(c2 + 1, n2 - 1); k2++)
			{
				for(uint32_t k1 = c1 ? c1 - 1 : 0; k1 <= std::min(c1 + 1, n1 - 1); k1++)
				{
					for(uint32_t k0 = c0 ? c0 - 1 : 0; k0 <= std::min(c0 + 1, n0 - 1); k0++)
					{
						const uint32_t k = k0 + n0 * (k1 + n1 * k2);
						for(uint32_t q = m_cell_start[k]; q < m_cell_start[k + 1]; q++)
						{
							const uint32_t j = m_cell_items[q];
							if(j != i) m_contact.force(particle, m_particles[j], f);
						}
					}
				}
			}
			//particle-wall
			for(const walls::Plane* plane : m_planes)
			{
				m_contact.force(particle, plane, f);
			}
			//apply
			particle->force_reset();
			particle->force_add(f);
		}
	}
}
