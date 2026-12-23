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
	Model::Model(void) : m_time(0), m_step(1.00e-03), m_time_max(1.00e+00), m_gravity{0, 0, -9.81}, m_silent(false), m_born(0), m_record(1), m_counter(0), m_cell_size(0), m_radius_max(0), m_cell_min{0, 0, 0}, m_cell_axes{0, 1, 2}, m_cell_count{0, 0, 0}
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
	double Model::record_time(uint32_t step) const
	{
		return m_record_times[step];
	}
	const double* Model::record_grid(uint32_t step) const
	{
		return m_record_grids.data() + 7 * step;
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
		m_record_grids.clear();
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
				printf("step: %d / %d (%5.1f%%) time: %.3e elapsed: %.1f s\n", m_counter, ns, 100.0 * m_counter / ns, m_time, te);
			}
		}
		finish();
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
		//data
		m_time = 0;
		m_counter = 0;
		m_radius_max = 0;
		m_record_grids.clear();
		m_record_positions.clear();
		m_record_times.clear();
		//state
		m_index.clear();
		m_mass.clear();
		m_force.clear();
		m_radius.clear();
		m_position.clear();
		m_velocity.clear();
		for(const particles::Particle* particle : m_particles) m_radius_max = fmax(m_radius_max, particle->radius());
		//births
		m_born = 0;
		m_births.resize(m_particles.size());
		for(uint32_t i = 0; i < m_births.size(); i++) m_births[i] = i;
		std::stable_sort(m_births.begin(), m_births.end(), [this](uint32_t a, uint32_t b) { return m_particles[a]->birth() < m_particles[b]->birth(); });
		//walls
		update_walls();
		//particles born at start
		insert_particles();
	}
	void Model::finish(void)
	{
		const uint32_t np = uint32_t(m_index.size());
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			particles::Particle* particle = m_particles[m_index[i]];
			particle->position(&m_position[3 * i]);
			particle->velocity(&m_velocity[3 * i]);
			particle->force_reset();
			particle->force_add(&m_force[3 * i]);
		}
	}
	void Model::update(void)
	{
		//births and walls
		update_walls();
		insert_particles();
		if(m_index.empty()) return;
		//forces
		contact_grid();
		contact_forces();
		//semi-implicit Euler: velocities -> positions
		const double h = m_step;
		const uint32_t np = uint32_t(m_index.size());
		double* x = m_position.data();
		double* v = m_velocity.data();
		const double* f = m_force.data();
		const double* m = m_mass.data();
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			v[3 * i + 0] += h * f[3 * i + 0] / m[i];
			v[3 * i + 1] += h * f[3 * i + 1] / m[i];
			v[3 * i + 2] += h * f[3 * i + 2] / m[i];
			x[3 * i + 0] += h * v[3 * i + 0];
			x[3 * i + 1] += h * v[3 * i + 1];
			x[3 * i + 2] += h * v[3 * i + 2];
		}
	}
	void Model::record_state(void)
	{
		//grid: min(3) size(1) count(3)
		contact_cells();
		m_record_grids.push_back(m_cell_min[0]);
		m_record_grids.push_back(m_cell_min[1]);
		m_record_grids.push_back(m_cell_min[2]);
		m_record_grids.push_back(m_cell_size);
		m_record_grids.push_back(m_cell_count[0]);
		m_record_grids.push_back(m_cell_count[1]);
		m_record_grids.push_back(m_cell_count[2]);
		//time
		m_record_times.push_back(m_time);
		//positions
		const uint32_t np = uint32_t(m_index.size());
		const uint64_t offset = m_record_positions.size();
		m_record_positions.resize(offset + 3 * uint64_t(m_particles.size()));
		float* r = m_record_positions.data() + offset;
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			const uint64_t j = 3 * uint64_t(m_index[i]);
			r[j + 0] = float(m_position[3 * i + 0]);
			r[j + 1] = float(m_position[3 * i + 1]);
			r[j + 2] = float(m_position[3 * i + 2]);
		}
		//positions: particles not born yet
		for(uint32_t i = m_born; i < m_births.size(); i++)
		{
			const uint64_t j = 3 * uint64_t(m_births[i]);
			const double* x = m_particles[m_births[i]]->position();
			r[j + 0] = float(x[0]);
			r[j + 1] = float(x[1]);
			r[j + 2] = float(x[2]);
		}
	}
	void Model::update_walls(void)
	{
		//walls: point(3) normal(3) center(3) omega(3) at the current time
		m_walls.resize(12 * m_planes.size());
		for(uint32_t i = 0; i < m_planes.size(); i++)
		{
			double* w = &m_walls[12 * i];
			m_planes[i]->state(m_time, w, w + 3, w + 9);
			w[6] = m_planes[i]->center()[0];
			w[7] = m_planes[i]->center()[1];
			w[8] = m_planes[i]->center()[2];
		}
	}
	void Model::insert_particles(void)
	{
		while(m_born < m_births.size() && m_particles[m_births[m_born]]->birth() <= m_time + 0.5 * m_step)
		{
			const uint32_t i = m_births[m_born++];
			const particles::Particle* particle = m_particles[i];
			const double* x = particle->position();
			const double* v = particle->velocity();
			m_index.push_back(i);
			m_mass.push_back(particle->mass());
			m_radius.push_back(particle->radius());
			m_force.insert(m_force.end(), {0, 0, 0});
			m_position.insert(m_position.end(), {x[0], x[1], x[2]});
			m_velocity.insert(m_velocity.end(), {v[0], v[1], v[2]});
		}
	}

	//contacts
	void Model::contact_bounds(double* x_min, double* x_max) const
	{
		const double* x = m_position.data();
		const uint32_t np = uint32_t(m_index.size());
		double a0 = +INFINITY, a1 = +INFINITY, a2 = +INFINITY;
		double b0 = -INFINITY, b1 = -INFINITY, b2 = -INFINITY;
		#pragma omp parallel for schedule(static) reduction(min:a0,a1,a2) reduction(max:b0,b1,b2) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			a0 = fmin(a0, x[3 * i + 0]);
			a1 = fmin(a1, x[3 * i + 1]);
			a2 = fmin(a2, x[3 * i + 2]);
			b0 = fmax(b0, x[3 * i + 0]);
			b1 = fmax(b1, x[3 * i + 1]);
			b2 = fmax(b2, x[3 * i + 2]);
		}
		x_min[0] = a0, x_min[1] = a1, x_min[2] = a2;
		x_max[0] = b0, x_max[1] = b1, x_max[2] = b2;
	}
	void Model::contact_cells(void)
	{
		//data
		const uint32_t np = uint32_t(m_index.size());
		if(np == 0) return;
		//bounds
		double x_min[3], x_max[3];
		contact_bounds(x_min, x_max);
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
		//axes: cell index runs fastest along the axis with fewest cells
		m_cell_axes[0] = 0, m_cell_axes[1] = 1, m_cell_axes[2] = 2;
		std::stable_sort(m_cell_axes, m_cell_axes + 3, [this](uint32_t a, uint32_t b) { return m_cell_count[a] < m_cell_count[b]; });
	}
	void Model::contact_grid(void)
	{
		//cells
		contact_cells();
		const uint32_t np = uint32_t(m_index.size());
		if(np == 0) return;
		//index
		const double* x = m_position.data();
		const uint32_t a0 = m_cell_axes[0], a1 = m_cell_axes[1], a2 = m_cell_axes[2];
		const uint32_t n0 = m_cell_count[a0], n1 = m_cell_count[a1], n2 = m_cell_count[a2];
		const uint32_t nc = n0 * n1 * n2;
		m_cell_index.resize(np);
		m_cell_items.resize(np);
		m_cell_start.resize(nc + 2);
		#pragma omp parallel if(np > 1000)
		{
			#pragma omp for schedule(static)
			for(uint32_t c = 0; c < nc + 2; c++)
			{
				m_cell_start[c] = 0;
			}
			#pragma omp for schedule(static)
			for(uint32_t i = 0; i < np; i++)
			{
				uint32_t c[3];
				c[0] = std::min(uint32_t((x[3 * i + 0] - m_cell_min[0]) / m_cell_size), m_cell_count[0] - 1);
				c[1] = std::min(uint32_t((x[3 * i + 1] - m_cell_min[1]) / m_cell_size), m_cell_count[1] - 1);
				c[2] = std::min(uint32_t((x[3 * i + 2] - m_cell_min[2]) / m_cell_size), m_cell_count[2] - 1);
				m_cell_index[i] = c[a0] + n0 * (c[a1] + n1 * c[a2]);
				#pragma omp atomic
				m_cell_start[m_cell_index[i] + 2]++;
			}
		}
		//counting sort: m_cell_start[c] = first slot of cell c
		for(uint32_t c = 2; c < nc + 2; c++) m_cell_start[c] += m_cell_start[c - 1];
		#pragma omp parallel if(np > 1000)
		{
			#pragma omp for schedule(static)
			for(uint32_t i = 0; i < np; i++)
			{
				uint32_t q;
				#pragma omp atomic capture
				q = m_cell_start[m_cell_index[i] + 1]++;
				m_cell_items[q] = i;
			}
			//deterministic order inside each cell
			#pragma omp for schedule(static)
			for(uint32_t c = 0; c < nc; c++)
			{
				for(uint32_t q = m_cell_start[c] + 1; q < m_cell_start[c + 1]; q++)
				{
					const uint32_t i = m_cell_items[q];
					uint32_t p = q;
					for(; p > m_cell_start[c] && m_cell_items[p - 1] > i; p--) m_cell_items[p] = m_cell_items[p - 1];
					m_cell_items[p] = i;
				}
			}
		}
		//reorder: particles of each cell are contiguous
		const uint32_t* p = m_cell_items.data();
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t q = 0; q < np; q++)
		{
			m_cell_index[q] = m_index[p[q]];
		}
		contact_reorder(m_position, 3);
		contact_reorder(m_velocity, 3);
		contact_reorder(m_mass, 1);
		contact_reorder(m_radius, 1);
		m_index.swap(m_cell_index);
	}
	void Model::contact_reorder(std::vector<double>& data, uint32_t size)
	{
		const uint32_t* p = m_cell_items.data();
		const uint32_t np = uint32_t(m_index.size());
		m_buffer.resize(size * np);
		if(size == 1)
		{
			#pragma omp parallel for schedule(static) if(np > 1000)
			for(uint32_t q = 0; q < np; q++)
			{
				m_buffer[q] = data[p[q]];
			}
		}
		else
		{
			#pragma omp parallel for schedule(static) if(np > 1000)
			for(uint32_t q = 0; q < np; q++)
			{
				m_buffer[3 * q + 0] = data[3 * p[q] + 0];
				m_buffer[3 * q + 1] = data[3 * p[q] + 1];
				m_buffer[3 * q + 2] = data[3 * p[q] + 2];
			}
		}
		data.swap(m_buffer);
	}
	void Model::contact_forces(void)
	{
		//data
		const double* m = m_mass.data();
		const double* r = m_radius.data();
		const double* x = m_position.data();
		const double* v = m_velocity.data();
		const double* walls = m_walls.data();
		const double k = m_contact.stiffness();
		const uint32_t nw = uint32_t(m_planes.size());
		const uint32_t np = uint32_t(m_index.size());
		const double z = m_contact.damping_ratio();
		const uint32_t* cs = m_cell_start.data();
		const uint32_t n0 = m_cell_count[m_cell_axes[0]];
		const uint32_t n1 = m_cell_count[m_cell_axes[1]];
		const uint32_t n2 = m_cell_count[m_cell_axes[2]];
		double* f = m_force.data();
		if(np == 0) return;
		//gravity and particle-wall
		#pragma omp parallel for schedule(static) if(np > 1000)
		for(uint32_t i = 0; i < np; i++)
		{
			const double mi = m[i], ri = r[i];
			const double x0 = x[3 * i + 0], x1 = x[3 * i + 1], x2 = x[3 * i + 2];
			const double v0 = v[3 * i + 0], v1 = v[3 * i + 1], v2 = v[3 * i + 2];
			double f0 = mi * m_gravity[0], f1 = mi * m_gravity[1], f2 = mi * m_gravity[2];
			for(uint32_t w = 0; w < nw; w++)
			{
				const double* p = &walls[12 * w + 0];
				const double* n = &walls[12 * w + 3];
				const double* c = &walls[12 * w + 6];
				const double* o = &walls[12 * w + 9];
				const double dw = (x0 - p[0]) * n[0] + (x1 - p[1]) * n[1] + (x2 - p[2]) * n[2];
				const double overlap = ri - dw;
				if(overlap <= 0) continue;
				//wall velocity at the contact point: omega x (xc - c)
				const double y0 = x0 - dw * n[0] - c[0];
				const double y1 = x1 - dw * n[1] - c[1];
				const double y2 = x2 - dw * n[2] - c[2];
				const double u0 = o[1] * y2 - o[2] * y1;
				const double u1 = o[2] * y0 - o[0] * y2;
				const double u2 = o[0] * y1 - o[1] * y0;
				const double vn = (v0 - u0) * n[0] + (v1 - u1) * n[1] + (v2 - u2) * n[2];
				const double fn = k * overlap - 2 * z * sqrt(mi * k) * vn;
				f0 += fn * n[0];
				f1 += fn * n[1];
				f2 += fn * n[2];
			}
			f[3 * i + 0] = f0;
			f[3 * i + 1] = f1;
			f[3 * i + 2] = f2;
		}
		//particle-particle: each pair once (half stencil of 13 neighbor cells)
		//a row (c1, c2) writes to rows (c1..c1+1, c2) and (c1-1..c1+1, c2+1), so rows with
		//c1 mod 3 and c2 mod 2 equal never write to the same particles: 6 conflict free passes
		for(uint32_t pass = 0; pass < 6; pass++)
		{
			const uint32_t p1 = pass % 3, p2 = pass / 3;
			const uint32_t m1 = n1 > p1 ? (n1 - p1 + 2) / 3 : 0;
			const uint32_t m2 = n2 > p2 ? (n2 - p2 + 1) / 2 : 0;
			#pragma omp parallel for schedule(dynamic, 4) if(np > 1000)
			for(uint32_t row = 0; row < m1 * m2; row++)
			{
				const uint32_t c1 = p1 + 3 * (row % m1), c2 = p2 + 2 * (row / m1);
				for(uint32_t c0 = 0; c0 < n0; c0++)
				{
					//neighbor ranges (x neighbors are contiguous)
					uint32_t na = 0, qa[5], qb[5];
					const uint32_t c = c0 + n0 * (c1 + n1 * c2);
					if(cs[c] == cs[c + 1]) continue;
					const uint32_t a0 = c0 ? c0 - 1 : 0, b0 = std::min(c0 + 1, n0 - 1);
					if(c1 + 1 < n1)
					{
						const uint32_t s = n0 * (c1 + 1 + n1 * c2);
						qa[na] = cs[s + a0], qb[na] = cs[s + b0 + 1], na++;
					}
					if(c2 + 1 < n2)
					{
						for(uint32_t k1 = c1 ? c1 - 1 : 0; k1 <= std::min(c1 + 1, n1 - 1); k1++)
						{
							const uint32_t s = n0 * (k1 + n1 * (c2 + 1));
							qa[na] = cs[s + a0], qb[na] = cs[s + b0 + 1], na++;
						}
					}
					//particles
					for(uint32_t i = cs[c]; i < cs[c + 1]; i++)
					{
						//same cell (after i) and next x cell
						qa[na] = i + 1, qb[na] = cs[c0 + 1 < n0 ? c + 2 : c + 1];
						const double mi = m[i], ri = r[i];
						const double x0 = x[3 * i + 0], x1 = x[3 * i + 1], x2 = x[3 * i + 2];
						const double v0 = v[3 * i + 0], v1 = v[3 * i + 1], v2 = v[3 * i + 2];
						double f0 = 0, f1 = 0, f2 = 0;
						for(uint32_t a = 0; a <= na; a++)
						{
							for(uint32_t j = qa[a]; j < qb[a]; j++)
							{
								const double rs = ri + r[j];
								const double d0 = x[3 * j + 0] - x0;
								const double d1 = x[3 * j + 1] - x1;
								const double d2 = x[3 * j + 2] - x2;
								const double dd = d0 * d0 + d1 * d1 + d2 * d2;
								if(dd >= rs * rs || dd == 0) continue;
								const double d = sqrt(dd);
								const double e0 = d0 / d, e1 = d1 / d, e2 = d2 / d;
								const double vn = (v[3 * j + 0] - v0) * e0 + (v[3 * j + 1] - v1) * e1 + (v[3 * j + 2] - v2) * e2;
								const double fn = k * (rs - d) - 2 * z * sqrt(mi * m[j] / (mi + m[j]) * k) * vn;
								f0 -= fn * e0;
								f1 -= fn * e1;
								f2 -= fn * e2;
								f[3 * j + 0] += fn * e0;
								f[3 * j + 1] += fn * e1;
								f[3 * j + 2] += fn * e2;
							}
						}
						f[3 * i + 0] += f0;
						f[3 * i + 1] += f1;
						f[3 * i + 2] += f2;
					}
				}
			}
		}
	}
}
