#pragma once

//std
#include <vector>
#include <cstdint>

//DEM
#include "DEM/inc/Contacts/Contact.hpp"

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

		contacts::Contact& contact(void);
		const contacts::Contact& contact(void) const;

		walls::Plane* plane(uint32_t) const;
		const std::vector<walls::Plane*>& planes(void) const;

		particles::Particle* particle(uint32_t) const;
		const std::vector<particles::Particle*>& particles(void) const;

		//create
		void create_plane(const double*, const double*);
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
		contacts::Contact m_contact;
		std::vector<double> m_record_positions;
		std::vector<walls::Plane*> m_planes;
		std::vector<particles::Particle*> m_particles;
	};
}
