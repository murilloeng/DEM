//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Particles.hpp"

#include "DEM/inc/Particles/Particle.hpp"

//Canvas
#include "Canvas/inc/API/API.hpp"

namespace dem
{
	namespace draw
	{
		//constructor
		Particles::Particles(const Model* model) : m_step{0}, m_model{model}, m_color{0.20f, 0.50f, 0.90f, 1.00f}, m_shader{"Particles"}
		{
			//vbo setup
			m_vbo.vertex_size(sizeof(Vertex));
			//vao setup
			m_vao.attribute_enable(0);
			m_vao.attribute_enable(1);
			m_vao.attribute_enable(2);
			m_vao.attribute_binding(0, 0);
			m_vao.attribute_binding(1, 0);
			m_vao.attribute_binding(2, 0);
			m_vao.attribute_format(0, 3, GL_FLOAT, offsetof(Vertex, m_position));
			m_vao.attribute_format(1, 1, GL_FLOAT, offsetof(Vertex, m_radius));
			m_vao.attribute_format(2, 4, GL_FLOAT, offsetof(Vertex, m_color));
			m_vao.vertex_buffer(0, m_vbo.id(), 0, sizeof(Vertex));
		}

		//destructor
		Particles::~Particles(void)
		{
			return;
		}

		//data
		uint32_t Particles::step(void) const
		{
			return m_step;
		}
		uint32_t Particles::step(uint32_t step)
		{
			return m_step = step;
		}

		canvas::Color Particles::color(void) const
		{
			return m_color;
		}
		canvas::Color Particles::color(const canvas::Color& color)
		{
			return m_color = color;
		}

		//draw
		void Particles::draw(void)
		{
			m_vao.bind();
			m_shader.bind();
			glEnable(GL_PROGRAM_POINT_SIZE);
			glDrawArrays(GL_POINTS, 0, m_vbo.vertex_count());
		}
		void Particles::setup(void)
		{
			//data
			const uint32_t np = uint32_t(m_model->particles().size());
			//allocate
			m_vbo.allocate(np);
			Vertex* vbo_ptr = (Vertex*) m_vbo.data();
			//radius and color
			for(uint32_t i = 0; i < np; i++)
			{
				vbo_ptr[i].m_radius = float(m_model->particle(i)->radius());
				vbo_ptr[i].m_color[0] = m_color[0];
				vbo_ptr[i].m_color[1] = m_color[1];
				vbo_ptr[i].m_color[2] = m_color[2];
				vbo_ptr[i].m_color[3] = m_color[3];
			}
		}
		void Particles::update(void)
		{
			//data
			const uint32_t np = m_vbo.vertex_count();
			Vertex* vbo_ptr = (Vertex*) m_vbo.data();
			//positions
			for(uint32_t i = 0; i < np; i++)
			{
				const float* x = m_model->record_position(m_step, i);
				vbo_ptr[i].m_position[0] = float(x[0]);
				vbo_ptr[i].m_position[1] = float(x[1]);
				vbo_ptr[i].m_position[2] = float(x[2]);
			}
			//transfer
			m_vbo.transfer();
		}
	}
}
