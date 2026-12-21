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
static const double e = 9.00e-01;
static const double k = 1.00e+06;
static const double H = 1.00e+00;
static const double T = 1.50e+00;
static const double h = 1.00e-05;

void test::contacts::bouncing_ball(void)
{
	//data
	dem::Model model;
	const double x0[] = {0, 0, R + H};
	const double xp[] = {0, 0, 0};
	const double np[] = {0, 0, 1};
	//model
	model.create_plane(xp, np);
	model.create_particle(x0, R, p);
	//setup
	model.step(h);
	model.time_max(T);
	model.record(100);
	model.contact().stiffness(k);
	model.contact().restitution(e);
	//solve
	model.solve();
	//rebound height: maximum height after the first impact
	uint32_t i = 1;
	double z_max = 0;
	const uint32_t ns = model.record_steps();
	while(i < ns && model.record_position(i, 0)[2] <= model.record_position(i - 1, 0)[2]) i++;
	for(; i < ns; i++) z_max = fmax(z_max, model.record_position(i, 0)[2] - R);
	//compare
	printf("bouncing ball: drop height = %+.6e\n", H);
	printf("rebound: numeric = %+.6e analytic = %+.6e error = %+.2e\n", z_max, e * e * H, fabs(z_max - e * e * H));
	//draw
	dem::draw::Engine(&model).start();
}
