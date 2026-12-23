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

#include "DEM/inc/Walls/Plane.hpp"
#include "DEM/inc/Particles/Particle.hpp"

//Test
#include "DEM/Test/inc/Contacts.hpp"

//data
static const uint32_t m = 8;
static const uint32_t l = 10;
static const double R = 1.00e-02;
static const double p = 2.50e+03;
static const double e = 3.00e-01;
static const double k = 1.00e+04;
static const double h = 2.00e-04;
static const double w = 1.20e+01;
static const double W = 2.00e-01;
static const double H = 3.00e-01;
static const double T = 5.00e+00;
static const double t = 2.00e+00;
static const double s = 2.50e+00 * R;

void test::contacts::spin(void)
{
	//data
	dem::Model model;
	srand(0);
	//walls: box W x W x H spinning about the vertical axis (speed ramp t)
	const double c[] = {W / 2, W / 2, 0};
	const double o[] = {0, 0, w};
	const double planes[5][6] = {
		{0, 0, 0, 0, 0, +1},
		{0, 0, H, +1, 0, 0}, {W, 0, H, -1, 0, 0},
		{0, 0, H, 0, +1, 0}, {0, W, H, 0, -1, 0}
	};
	for(const double* plane : planes) model.create_plane(plane, plane + 3);
	for(uint32_t i = 0; i < 5; i++)
	{
		model.plane(i)->ramp(t);
		model.plane(i)->omega(o);
		model.plane(i)->center(c);
	}
	//particles: m x m x l lattice with small random velocities
	for(uint32_t i = 0; i < m; i++)
	{
		for(uint32_t j = 0; j < m; j++)
		{
			for(uint32_t q = 0; q < l; q++)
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
	printf("spin: %zu particles, %.1f rad/s, %d threads\n", model.particles().size(), w, omp_get_max_threads());
	const auto t0 = std::chrono::steady_clock::now();
	model.solve();
	const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	printf("spin: %.1f s, %d recorded steps, parabola depth at the wall center %.3f m\n", ts, model.record_steps(), w * w * W * W / 8 / 9.81);
	//draw
	dem::draw::Engine(&model).start();
}
