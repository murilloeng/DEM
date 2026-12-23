//std
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

//OpenMP
#include <omp.h>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Engine.hpp"
#include "DEM/inc/Draw/Particles.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Canvas
#include "Canvas/inc/Palettes/Palette.hpp"

//Test
#include "DEM/Test/inc/Contacts.hpp"

//data
static const uint32_t m = 10;
static const uint32_t n = 60000;
static const double q = 7.50e+03;
static const double R = 1.00e-02;
static const double p = 2.50e+03;
static const double e = 3.00e-01;
static const double k = 1.00e+04;
static const double h = 2.00e-04;
static const double v = 2.50e+00;
static const double W = 8.00e-01;
static const double H = 1.20e+00;
static const double s = 2.50e+00 * R;
static const double T = n / q + 1.50e+00;

void test::contacts::jet(void)
{
	//data
	dem::Model model;
	srand(0);
	//walls: open box W x W
	const double planes[5][6] = {
		{0, 0, 0, 0, 0, +1},
		{0, 0, 0, +1, 0, 0}, {W, 0, 0, -1, 0, 0},
		{0, 0, 0, 0, +1, 0}, {0, W, 0, 0, -1, 0}
	};
	for(const double* plane : planes) model.create_plane(plane, plane + 3);
	//nozzle: m x m inlets on the wall x = W near the top, visited in random order
	std::vector<uint32_t> inlets(m * m);
	for(uint32_t i = 0; i < m * m; i++) inlets[i] = i;
	for(uint32_t i = m * m - 1; i > 0; i--) std::swap(inlets[i], inlets[rand() % (i + 1)]);
	//particles: one every 1 / q seconds, shot towards -x with speed v
	for(uint32_t i = 0; i < n; i++)
	{
		const uint32_t a = inlets[i % (m * m)];
		const double x[] = {W - 1.5 * R, W / 2 + (a % m - 0.5 * (m - 1)) * s, H - (a / m + 0.5) * s};
		const double u[] = {-v, 0.05 * v * (double(rand()) / RAND_MAX - 0.5), 0.05 * v * (double(rand()) / RAND_MAX - 0.5)};
		model.create_particle(x, R, p);
		model.particles().back()->velocity(u);
		model.particles().back()->birth(i / q);
	}
	//setup
	model.step(h);
	model.time_max(T);
	model.record(250);
	model.contact().stiffness(k);
	model.contact().restitution(e);
	//solve
	printf("jet: %zu particles at %.0f particles/s, %d threads\n", model.particles().size(), q, omp_get_max_threads());
	const auto t0 = std::chrono::steady_clock::now();
	model.solve();
	const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	double z_max = 0;
	for(const dem::particles::Particle* particle : model.particles()) z_max = fmax(z_max, particle->position()[2] + R);
	printf("jet: %.1f s, height %.3f m of %.3f m, %d recorded steps\n", ts, z_max, H, model.record_steps());
	//draw: colors by birth time
	dem::draw::Engine engine(&model);
	canvas::palettes::Palette palette(canvas::palettes::Palette::Type::Jet);
	for(uint32_t i = 0; i < n; i++)
	{
		engine.particles()->color(i, palette.color(float(model.particle(i)->birth()), 0.0f, float(n / q)));
	}
	engine.start();
}
