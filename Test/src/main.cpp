//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//Test
#include "DEM/Test/inc/Particles.hpp"

int main(void)
{
	try
	{
		//test
		test::particles::free_fall();
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	return EXIT_SUCCESS;
}