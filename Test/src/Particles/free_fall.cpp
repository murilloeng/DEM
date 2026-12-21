//std
#include <cmath>
#include <cstdio>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Engine.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Test
#include "DEM/Test/inc/Particles.hpp"

//data
static const double R = 2.50e-01;
static const double p = 2.50e+03;
static const double T = 1.00e+00;
static const double h = 1.00e-04;
static const double x0[] = {0, 0, 10};
static const double v0[] = {5, 0, 5};

void test::particles::free_fall(void)
{
	//data
	dem::Model model;
	//particles
	model.create_particle(x0, R, p);
	model.particle(0)->velocity(v0);
	//setup
	model.step(h);
	model.time_max(T);
	model.record(100);
	//solve
	model.solve();
	//compare
	const double* g = model.gravity();
	const double* x = model.particle(0)->position();
	printf("free fall: t = %+.6e\n", model.time());
	for(unsigned i = 0; i < 3; i++)
	{
		const double xa = x0[i] + v0[i] * T + g[i] * T * T / 2;
		printf("x[%d]: numeric = %+.6e analytic = %+.6e error = %+.2e\n", i, x[i], xa, fabs(x[i] - xa));
	}
	//draw
	dem::draw::Engine(&model).start();
}