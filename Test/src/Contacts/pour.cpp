//std
#include <cmath>
#include <cstdio>
#include <cstdlib>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Engine.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Test
#include "DEM/Test/inc/Contacts.hpp"

//data
static const uint32_t n = 20;
static const double R = 1.00e-02;
static const double p = 2.50e+03;
static const double e = 5.00e-01;
static const double k = 1.00e+04;
static const double L = 3.00e-01;
static const double T = 1.00e+00;
static const double h = 1.00e-04;

void test::contacts::pour(void)
{
	//data
	dem::Model model;
	srand(0);
	//walls
	const double planes[5][6] = {
		{0, 0, 0, 0, 0, +1},
		{-L, 0, 0, +1, 0, 0}, {+L, 0, 0, -1, 0, 0},
		{0, -L, 0, 0, +1, 0}, {0, +L, 0, 0, -1, 0}
	};
	for(const double* plane : planes) model.create_plane(plane, plane + 3);
	//particles
	const double s = 2.5 * R;
	for(uint32_t i = 0; i < n; i++)
	{
		for(uint32_t j = 0; j < n; j++)
		{
			for(uint32_t q = 0; q < n; q++)
			{
				const double x[] = {(i - (n - 1) / 2.0) * s, (j - (n - 1) / 2.0) * s, R + q * s};
				const double v[] = {double(rand()) / RAND_MAX - 0.5, double(rand()) / RAND_MAX - 0.5, 0};
				model.create_particle(x, R, p);
				model.particles().back()->velocity(v);
			}
		}
	}
	//setup
	model.step(h);
	model.time_max(T);
	model.record(100);
	model.contact().stiffness(k);
	model.contact().restitution(e);
	//solve
	model.solve();
	printf("pour: %zu particles, %d recorded steps\n", model.particles().size(), model.record_steps());
	//draw
	dem::draw::Engine(&model).start();
}
