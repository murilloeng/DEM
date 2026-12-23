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

		bool silent(bool);
		bool silent(void) const;

		uint32_t record_steps(void) const;
		double record_time(uint32_t) const;
		const double* record_grid(uint32_t) const;
		const float* record_position(uint32_t, uint32_t) const;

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
		virtual void finish(void);
		virtual void update(void);
		virtual void record_state(void);
		virtual void update_walls(void);
		virtual void insert_particles(void);

	protected:
		//contacts
		void contact_grid(void);
		void contact_cells(void);
		void contact_forces(void);
		void contact_history(void);
		void contact_bounds(double*, double*) const;
		void contact_reorder(std::vector<double>&, uint32_t);

		//history: tangential spring and rolling torque of a contact (owner is the particle that computes it, walls are -1 - index)
		struct History
		{
			uint32_t m_index;
			double m_spring[3];
			double m_rolling[3];
		};
		static const uint32_t m_history_size = 12;

	protected:
		//data
		double m_time;
		double m_step;
		double m_time_max;
		double m_gravity[3];
		bool m_silent;
		uint32_t m_born;
		uint32_t m_record;
		uint32_t m_counter;
		double m_cell_size;
		double m_radius_max;
		double m_cell_min[3];
		uint32_t m_cell_axes[3];
		uint32_t m_cell_count[3];
		std::vector<uint32_t> m_cell_index;
		std::vector<uint32_t> m_cell_start;
		std::vector<uint32_t> m_cell_items;
		std::vector<uint32_t> m_index;
		std::vector<uint32_t> m_births;
		std::vector<double> m_mass;
		std::vector<double> m_force;
		std::vector<double> m_walls;
		std::vector<double> m_radius;
		std::vector<double> m_buffer;
		std::vector<double> m_position;
		std::vector<double> m_velocity;
		std::vector<double> m_omega;
		std::vector<double> m_torque;
		uint32_t m_history_overflow;
		std::vector<History> m_history_items;
		std::vector<History> m_history_block;
		std::vector<uint32_t> m_history_start;
		std::vector<uint32_t> m_history_count;
		contacts::Contact m_contact;
		std::vector<double> m_record_times;
		std::vector<double> m_record_grids;
		std::vector<float> m_record_positions;
		std::vector<walls::Plane*> m_planes;
		std::vector<particles::Particle*> m_particles;
	};
}
