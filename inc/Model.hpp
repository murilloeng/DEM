#pragma once

//std
#include <vector>
#include <cstdint>

namespace dem
{
	namespace particles
	{
		class Particle;
	}
}

namespace dem
{
	class Model
	{
	public:
		//constructor
		Model(void);

		//destructor
		~Model(void);

		//data
		double time(void) const;

		double step(void) const;
		double step(double);

		double time_max(void) const;
		double time_max(double);

		const double* gravity(void) const;
		const double* gravity(const double*);

		uint32_t record(void) const;
		uint32_t record(uint32_t);

		uint32_t record_steps(void) const;
		const double* record_position(uint32_t, uint32_t) const;

		particles::Particle* particle(uint32_t) const;
		const std::vector<particles::Particle*>& particles(void) const;

		//create
		void create_particle(const double*, double, double);

		//solve
		virtual void clear(void);
		virtual void solve(void);
		virtual void check(void);
		virtual void setup(void);
		virtual void update(void);
		virtual void record_state(void);

	protected:
		//data
		double m_time;
		double m_step;
		double m_time_max;
		double m_gravity[3];
		uint32_t m_record;
		uint32_t m_counter;
		std::vector<double> m_record_positions;
		std::vector<particles::Particle*> m_particles;
	};
}