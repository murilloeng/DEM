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
		Contact::Contact(void) : m_stiffness(1.00e+06), m_restitution(1.00e+00)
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
			return m_restitution = restitution;
		}

		//analysis
		void Contact::check(void) const
		{
			if(m_stiffness <= 0) throw std::runtime_error("Contact: stiffness must be positive!");
			if(m_restitution <= 0 || m_restitution > 1) throw std::runtime_error("Contact: restitution must be in (0, 1]!");
		}
		double Contact::damping_ratio(void) const
		{
			//linear spring-dashpot: e = exp(-zeta * pi / sqrt(1 - zeta^2))
			const double a = log(m_restitution);
			return -a / sqrt(M_PI * M_PI + a * a);
		}
		double Contact::damping(double mass) const
		{
			return 2 * damping_ratio() * sqrt(mass * m_stiffness);
		}
		double Contact::duration(double mass) const
		{
			const double z = damping_ratio();
			return M_PI / (sqrt(m_stiffness / mass) * sqrt(1 - z * z));
		}

		//forces
		double Contact::force(double overlap, double velocity, double mass) const
		{
			//normal force (positive pushes apart), velocity < 0 means approaching
			return m_stiffness * overlap - damping(mass) * velocity;
		}
		bool Contact::apply(particles::Particle* p1, particles::Particle* p2) const
		{
			//data
			double n[3], d = 0, vn = 0;
			const double* x1 = p1->position();
			const double* x2 = p2->position();
			const double* v1 = p1->velocity();
			const double* v2 = p2->velocity();
			//distance
			for(unsigned i = 0; i < 3; i++)
			{
				n[i] = x2[i] - x1[i];
				d += n[i] * n[i];
			}
			d = sqrt(d);
			const double overlap = p1->radius() + p2->radius() - d;
			if(overlap <= 0 || d == 0) return false;
			//normal
			for(unsigned i = 0; i < 3; i++)
			{
				n[i] /= d;
				vn += (v2[i] - v1[i]) * n[i];
			}
			//force
			const double m1 = p1->mass();
			const double m2 = p2->mass();
			const double fn = force(overlap, vn, m1 * m2 / (m1 + m2));
			p1->force_add(n, -fn);
			p2->force_add(n, +fn);
			//return
			return true;
		}
		bool Contact::apply(particles::Particle* particle, const walls::Plane* plane) const
		{
			//data
			const double* n = plane->normal();
			const double d = plane->distance(particle->position());
			const double overlap = particle->radius() - d;
			if(overlap <= 0) return false;
			//velocity
			double vn = 0;
			const double* v = particle->velocity();
			for(unsigned i = 0; i < 3; i++) vn += v[i] * n[i];
			//force
			particle->force_add(n, force(overlap, vn, particle->mass()));
			//return
			return true;
		}
	}
}
