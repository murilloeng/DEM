//std
#include <cmath>
#include <stdexcept>

//DEM
#include "DEM/inc/Walls/Plane.hpp"
#include "DEM/inc/Contacts/Contact.hpp"
#include "DEM/inc/Particles/Particle.hpp"

namespace dem
{
	namespace contacts
	{
		//constructor
		Contact::Contact(void) : m_rolling{0}, m_friction{0}, m_stiffness{1.00e+06}, m_restitution{1.00e+00}, m_damping_ratio{0}, m_stiffness_ratio{2.00e+00 / 7.00e+00}
		{
			return;
		}

		//destructor
		Contact::~Contact(void)
		{
			return;
		}

		//data
		double Contact::stiffness(void) const
		{
			return m_stiffness;
		}
		double Contact::stiffness(double stiffness)
		{
			return m_stiffness = stiffness;
		}

		double Contact::restitution(void) const
		{
			return m_restitution;
		}
		double Contact::restitution(double restitution)
		{
			m_restitution = restitution;
			m_damping_ratio = damping_ratio();
			return m_restitution;
		}

		double Contact::friction(void) const
		{
			return m_friction;
		}
		double Contact::friction(double friction)
		{
			return m_friction = friction;
		}

		double Contact::rolling(void) const
		{
			return m_rolling;
		}
		double Contact::rolling(double rolling)
		{
			return m_rolling = rolling;
		}

		double Contact::stiffness_ratio(void) const
		{
			return m_stiffness_ratio;
		}
		double Contact::stiffness_ratio(double stiffness_ratio)
		{
			return m_stiffness_ratio = stiffness_ratio;
		}

		//analysis
		void Contact::check(void) const
		{
			if(m_rolling < 0) throw std::runtime_error("Contact: rolling resistance must be non-negative!");
			if(m_friction < 0) throw std::runtime_error("Contact: friction must be non-negative!");
			if(m_stiffness_ratio <= 0) throw std::runtime_error("Contact: tangential stiffness ratio must be positive!");
			if(m_stiffness <= 0) throw std::runtime_error("Contact: stiffness must be positive!");
			if(m_restitution <= 0 || m_restitution > 1) throw std::runtime_error("Contact: restitution must be in (0, 1]!");
		}
		double Contact::damping_ratio(void) const
		{
			const double a = log(m_restitution);
			return -a / sqrt(M_PI * M_PI + a * a);
		}
		double Contact::damping(double mass) const
		{
			return 2 * m_damping_ratio * sqrt(mass * m_stiffness);
		}
		double Contact::duration(double mass) const
		{
			const double z = damping_ratio();
			return M_PI / (sqrt(m_stiffness / mass) * sqrt(1 - z * z));
		}

		//forces
		double Contact::force_normal(double overlap, double velocity, double mass) const
		{
			return m_stiffness * overlap - damping(mass) * velocity;
		}
		bool Contact::apply(particles::Particle* p1, particles::Particle* p2) const
		{
			//force
			double f[] = {0, 0, 0};
			if(!force(p1, p2, f)) return false;
			//apply
			p1->force_add(f, +1);
			p2->force_add(f, -1);
			//return
			return true;
		}
		bool Contact::apply(particles::Particle* particle, const walls::Plane* plane) const
		{
			//force
			double f[] = {0, 0, 0};
			if(!force(particle, plane, f)) return false;
			//apply
			particle->force_add(f);
			//return
			return true;
		}
		bool Contact::force(const particles::Particle* p1, const particles::Particle* p2, double* f) const
		{
			//data
			const double* x1 = p1->position();
			const double* x2 = p2->position();
			const double r = p1->radius() + p2->radius();
			double n[] = {x2[0] - x1[0], x2[1] - x1[1], x2[2] - x1[2]};
			//distance
			const double d2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
			if(d2 >= r * r || d2 == 0) return false;
			//normal
			const double d = sqrt(d2);
			n[0] /= d;
			n[1] /= d;
			n[2] /= d;
			//velocity
			const double* v1 = p1->velocity();
			const double* v2 = p2->velocity();
			const double vn = (v2[0] - v1[0]) * n[0] + (v2[1] - v1[1]) * n[1] + (v2[2] - v1[2]) * n[2];
			//force on p1
			const double m1 = p1->mass();
			const double m2 = p2->mass();
			const double fn = force_normal(r - d, vn, m1 * m2 / (m1 + m2));
			f[0] -= fn * n[0];
			f[1] -= fn * n[1];
			f[2] -= fn * n[2];
			//return
			return true;
		}
		bool Contact::force(const particles::Particle* particle, const walls::Plane* plane, double* f) const
		{
			//data
			const double* n = plane->normal();
			const double* v = particle->velocity();
			const double overlap = particle->radius() - plane->distance(particle->position());
			if(overlap <= 0) return false;
			//force
			const double vn = v[0] * n[0] + v[1] * n[1] + v[2] * n[2];
			const double fn = force_normal(overlap, vn, particle->mass());
			f[0] += fn * n[0];
			f[1] += fn * n[1];
			f[2] += fn * n[2];
			//return
			return true;
		}
	}
}
