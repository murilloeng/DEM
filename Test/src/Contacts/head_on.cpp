//std
#include <cmath>
#include <cstdio>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Engine.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Test
#include "DEM/Test/inc/Contacts.hpp"

//data
static const double R = 1.00e-01;
static const double p = 2.50e+03;
static const double e = 8.00e-01;
static const double k = 1.00e+06;
static const double v = 1.00e+00;
static const double T = 2.00e-01;
static const double h = 1.00e-05;

void test::contacts::head_on(void)
{
	//data
	dem::Model model;
	const double g[] = {0, 0, 0};
	const double x1[] = {-1.5 * R, 0, 0};
	const double x2[] = {+1.5 * R, 0, 0};
	const double v1[] = {+v, 0, 0};
	const double v2[] = {-v, 0, 0};
	//particles
	model.create_particle(x1, R, p);
	model.create_particle(x2, R, p);
	model.particle(0)->velocity(v1);
	model.particle(1)->velocity(v2);
	//setup
	model.step(h);
	model.time_max(T);
	model.record(100);
	model.gravity(g);
	model.contact().stiffness(k);
	model.contact().restitution(e);
	//solve
	model.solve();
	//compare: equal masses, relative velocity reversed and scaled by e
	const double u1 = model.particle(0)->velocity()[0];
	const double u2 = model.particle(1)->velocity()[0];
	printf("head on: contact duration = %+.6e\n", model.contact().duration(model.particle(0)->mass() / 2));
	printf("v1: numeric = %+.6e analytic = %+.6e error = %+.2e\n", u1, -e * v, fabs(u1 + e * v));
	printf("v2: numeric = %+.6e analytic = %+.6e error = %+.2e\n", u2, +e * v, fabs(u2 - e * v));
	printf("momentum: %+.2e\n", model.particle(0)->mass() * (u1 + u2));
	//draw
	dem::draw::Engine(&model).start();
}
