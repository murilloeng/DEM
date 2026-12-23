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
		Particles::Particles(const Model* model) : m_step{0}, m_model{model}, m_color{0.20f, 0.50f, 0.90f, 1.00f}, m_shader{"Particles"}, m_colors(model->particles().size(), m_color)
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
		canvas::Color Particles::color(uint32_t index) const
		{
			return m_colors[index];
		}
		canvas::Color Particles::color(const canvas::Color& color)
		{
			for(canvas::Color& c : m_colors) c = color;
			return m_color = color;
		}
		canvas::Color Particles::color(uint32_t index, const canvas::Color& color)
		{
			return m_colors[index] = color;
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
			m_vbo.allocate(uint32_t(m_model->particles().size()));
		}
		void Particles::update(void)
		{
			//data
			const uint32_t np = m_vbo.vertex_count();
			Vertex* vbo_ptr = (Vertex*) m_vbo.data();
			const double t = m_model->record_time(m_step) + 0.5 * m_model->step();
			//vertices: particles not born yet have zero radius (hidden)
			for(uint32_t i = 0; i < np; i++)
			{
				const float* x = m_model->record_position(m_step, i);
				const particles::Particle* particle = m_model->particle(i);
				vbo_ptr[i].m_position[0] = x[0];
				vbo_ptr[i].m_position[1] = x[1];
				vbo_ptr[i].m_position[2] = x[2];
				vbo_ptr[i].m_color[0] = m_colors[i][0];
				vbo_ptr[i].m_color[1] = m_colors[i][1];
				vbo_ptr[i].m_color[2] = m_colors[i][2];
				vbo_ptr[i].m_color[3] = m_colors[i][3];
				vbo_ptr[i].m_radius = particle->birth() <= t ? float(particle->radius()) : 0.0f;
			}
			//transfer
			m_vbo.transfer();
		}
	}
}
