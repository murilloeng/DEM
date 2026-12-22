//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//Test
#include "DEM/Test/inc/Contacts.hpp"
#include "DEM/Test/inc/Particles.hpp"

int main(void)
{
	try
	{
		//test
		test::contacts::collapse();
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	return EXIT_SUCCESS;
}
