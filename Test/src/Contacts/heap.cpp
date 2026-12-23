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
static const uint32_t m = 5;
static const uint32_t n = 4000;
static const double R = 1.00e-02;
static const double p = 2.50e+03;
static const double e = 3.00e-01;
static const double k = 1.00e+04;
static const double h = 2.00e-04;
static const double q = 1.00e+03;
static const double u = 5.00e-01;
static const double r = 3.00e-01;
static const double H = 3.00e-01;
static const double T = n / q + 3;
static const double s = 2.50e+00 * R;

void test::contacts::heap(void)
{
	//data
	dem::Model model;
	srand(0);
	//walls: floor
	const double x0[] = {0, 0, 0};
	const double n0[] = {0, 0, 1};
	model.create_plane(x0, n0);
	//particles: poured at rate q from an m x m inlet at height H
	for(uint32_t i = 0; i < n; i++)
	{
		const uint32_t a = (7 * i) % (m * m);
		const double x[] = {(a % m - 2.0) * s, (a / m - 2.0) * s, H};
		const double v[] = {0.02 * (double(rand()) / RAND_MAX - 0.5), 0.02 * (double(rand()) / RAND_MAX - 0.5), -2};
		model.create_particle(x, R, p);
		model.particles().back()->birth(i / q);
		model.particles().back()->velocity(v);
	}
	//setup
	model.step(h);
	model.time_max(T);
	model.record(100);
	model.contact().rolling(r);
	model.contact().friction(u);
	model.contact().stiffness(k);
	model.contact().restitution(e);
	//solve
	printf("heap: %u particles, friction %.2f, rolling %.2f, %d threads\n", n, u, r, omp_get_max_threads());
	const auto t0 = std::chrono::steady_clock::now();
	model.solve();
	const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	//heap: top of the pile in radial bins, slope between 75% and 25% of the height
	const uint32_t nb = 30;
	double zt[nb] = {0};
	for(const dem::particles::Particle* particle : model.particles())
	{
		const double* x = particle->position();
		const uint32_t b = uint32_t(hypot(x[0], x[1]) / (2 * R));
		if(b < nb) zt[b] = fmax(zt[b], x[2] + R);
	}
	double r1 = 0, r2 = 0, z1 = 0, z2 = 0;
	for(uint32_t b = 0; b < nb; b++)
	{
		if(!r1 && zt[b] < 0.75 * zt[0]) { r1 = (b + 0.5) * 2 * R; z1 = zt[b]; }
		if(!r2 && zt[b] < 0.25 * zt[0]) { r2 = (b + 0.5) * 2 * R; z2 = zt[b]; break; }
	}
	printf("heap: %.1f s, height %.3f m, slope %.1f deg\n", ts, zt[0], atan((z1 - z2) / (r2 - r1)) * 180 / M_PI);
	//draw
	dem::draw::Engine(&model).start();
}
