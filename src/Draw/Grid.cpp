//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Grid.hpp"

//Canvas
#include "Canvas/inc/API/API.hpp"

namespace dem
{
	namespace draw
	{
		//constructor
		Grid::Grid(const Model* model) : m_step{0}, m_model{model}, m_color{0.80f, 0.80f, 0.80f, 0.35f}, m_shader{"Model3D"}
		{
			//vbo setup
			m_vbo.vertex_size(sizeof(Vertex));
			//vao setup
			m_vao.attribute_enable(0);
			m_vao.attribute_enable(1);
			m_vao.attribute_binding(0, 0);
			m_vao.attribute_binding(1, 0);
			m_vao.attribute_format(0, 3, GL_FLOAT, offsetof(Vertex, m_position));
			m_vao.attribute_format(1, 4, GL_FLOAT, offsetof(Vertex, m_color));
			m_vao.vertex_buffer(0, m_vbo.id(), 0, sizeof(Vertex));
		}

		//destructor
		Grid::~Grid(void)
		{
			return;
		}

		//data
		uint32_t Grid::step(void) const
		{
			return m_step;
		}
		uint32_t Grid::step(uint32_t step)
		{
			return m_step = step;
		}

		canvas::Color Grid::color(void) const
		{
			return m_color;
		}
		canvas::Color Grid::color(const canvas::Color& color)
		{
			return m_color = color;
		}

		//draw
		void Grid::draw(void)
		{
			m_vao.bind();
			m_shader.bind();
			glDrawArrays(GL_LINES, 0, m_vbo.vertex_count());
		}
		void Grid::setup(void)
		{
			return;
		}
		void Grid::update(void)
		{
			//grid: min(3) size(1) count(3)
			const double* grid = m_model->record_grid(m_step);
			const double* x_min = grid;
			const double h = grid[3];
			const uint32_t n[] = {uint32_t(grid[4]), uint32_t(grid[5]), uint32_t(grid[6])};
			//lines: along each axis, one for each node of the other two
			uint32_t nl = 0;
			for(uint32_t a = 0; a < 3; a++)
			{
				nl += (n[(a + 1) % 3] + 1) * (n[(a + 2) % 3] + 1);
			}
			m_vbo.allocate(2 * nl);
			Vertex* vbo_ptr = (Vertex*) m_vbo.data();
			for(uint32_t a = 0; a < 3; a++)
			{
				const uint32_t b = (a + 1) % 3, c = (a + 2) % 3;
				for(uint32_t i = 0; i <= n[b]; i++)
				{
					for(uint32_t j = 0; j <= n[c]; j++)
					{
						for(uint32_t k = 0; k < 2; k++)
						{
							vbo_ptr->m_position[a] = float(x_min[a] + k * n[a] * h);
							vbo_ptr->m_position[b] = float(x_min[b] + i * h);
							vbo_ptr->m_position[c] = float(x_min[c] + j * h);
							vbo_ptr->m_color[0] = m_color[0];
							vbo_ptr->m_color[1] = m_color[1];
							vbo_ptr->m_color[2] = m_color[2];
							vbo_ptr->m_color[3] = m_color[3];
							vbo_ptr++;
						}
					}
				}
			}
			//transfer
			m_vbo.transfer();
		}
	}
}
