//std
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>

//OpenMP
#include <omp.h>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Engine.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Test
#include "DEM/Test/inc/Contacts.hpp"

//data
static const uint32_t n = 60;
static const double R = 1.00e-02;
static const double p = 2.50e+03;
static const double e = 3.00e-01;
static const double k = 1.00e+04;
static const double T = 3.00e+00;
static const double h = 2.00e-04;
static const double s = 2.20e+00 * R;
static const double W = n * s;
static const double L = 4 * W;

void test::contacts::collapse(void)
{
	//data
	dem::Model model;
	srand(0);
	//walls: long channel, column in the corner x = 0
	const double planes[5][6] = {
		{0, 0, 0, 0, 0, +1},
		{0, 0, 0, +1, 0, 0}, {L, 0, 0, -1, 0, 0},
		{0, 0, 0, 0, +1, 0}, {0, W, 0, 0, -1, 0}
	};
	for(const double* plane : planes) model.create_plane(plane, plane + 3);
	//particles: n x n x n column with small random velocities
	for(uint32_t i = 0; i < n; i++)
	{
		for(uint32_t j = 0; j < n; j++)
		{
			for(uint32_t q = 0; q < n; q++)
			{
				const double x[] = {(i + 0.5) * s, (j + 0.5) * s, R + q * s};
				const double v[] = {0.1 * (double(rand()) / RAND_MAX - 0.5), 0.1 * (double(rand()) / RAND_MAX - 0.5), 0};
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
	printf("collapse: %zu particles, %d threads\n", model.particles().size(), omp_get_max_threads());
	const auto t0 = std::chrono::steady_clock::now();
	model.solve();
	const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	printf("collapse: %.1f s, %.3f us/particle/step, %d recorded steps\n", ts, 1e6 * ts / (T / h) / model.particles().size(), model.record_steps());
	//draw
	dem::draw::Engine(&model).start();
}
