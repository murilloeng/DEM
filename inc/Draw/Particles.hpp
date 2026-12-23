#pragma once

//std
#include <vector>
#include <cstddef>
#include <cstdint>

//Canvas
#include "Canvas/inc/Buffers/VAO.hpp"
#include "Canvas/inc/Buffers/VBO.hpp"
#include "Canvas/inc/Colors/Color.hpp"
#include "Canvas/inc/Shaders/Shader.hpp"
#include "Canvas/inc/Objects/Object.hpp"

namespace dem
{
	class Model;
}

namespace dem
{
	namespace draw
	{
		class Particles : public canvas::objects::Object
		{
		public:
			//constructor
			Particles(const Model*);

			//destructor
			~Particles(void);

			//data
			uint32_t step(uint32_t);
			uint32_t step(void) const;

			canvas::Color color(void) const;
			canvas::Color color(uint32_t) const;
			canvas::Color color(const canvas::Color&);
			canvas::Color color(uint32_t, const canvas::Color&);

		protected:
			//draw
			void draw(void) override;
			void setup(void) override;
			void update(void) override;

			//vertex: position(3f) radius(1f) color(4f)
			struct Vertex
			{
				float m_position[3];
				float m_radius;
				float m_color[4];
			};

			//data
			uint32_t m_step;
			const Model* m_model;
			canvas::Color m_color;
			canvas::buffers::VAO m_vao;
			canvas::buffers::VBO m_vbo;
			canvas::shaders::Shader m_shader;
			std::vector<canvas::Color> m_colors;
		};
	}
}
