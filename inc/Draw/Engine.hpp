#pragma once

//std
#include <vector>
#include <cstdint>

//glfw
#include <GLFW/glfw3.h>

//Canvas
#include "Canvas/inc/Math/mat4.hpp"
#include "Canvas/inc/Scene/Scene.hpp"

namespace canvas
{
	namespace objects
	{
		class Square;
	}
}

namespace dem
{
	class Model;
	namespace draw
	{
		class Grid;
		class Particles;
	}
}

namespace dem
{
	namespace draw
	{
		class Engine
		{
		public:
			//constructor
			Engine(const Model*);

			//destructor
			~Engine(void);

			//start
			void start(void);

			//data
			uint32_t step(uint32_t);
			uint32_t step(void) const;

			Particles* particles(void) const;

			bool show_fps(bool);
			bool show_fps(void) const;

			bool draw_grid(bool);
			bool draw_grid(void) const;

			double framerate(double);
			double framerate(void) const;

		private:
			//setup
			void setup_glfw(void);
			void setup_scene(void);
			void setup_planes(canvas::cameras::BoundingBox&);
			void setup_callbacks(void);

			//walls
			void update_walls(void);

			//print
			void print_fps(float&, float);

			//update
			static void update_playing(GLFWwindow*);
			static void update_draw_grid(GLFWwindow*);
			static void update_recording(GLFWwindow*);
			static void update_step_last(GLFWwindow*);
			static void update_step_first(GLFWwindow*);
			static void update_step_increase(GLFWwindow*);
			static void update_step_decrease(GLFWwindow*);
			static void update_framerate_increase(GLFWwindow*);
			static void update_framerate_decrease(GLFWwindow*);

			//canvas
			static uint32_t canvas_modifiers(int32_t);
			static canvas::button canvas_button(int32_t);

			//callbacks
			static void callback_wheel(GLFWwindow*, double, double);
			static void callback_button(GLFWwindow*, int, int, int);
			static void callback_resize(GLFWwindow*, int32_t, int32_t);
			static void callback_position(GLFWwindow*, double, double);
			static void callback_keyboard(GLFWwindow*, int32_t, int32_t, int32_t, int32_t);

			//data
			Grid* m_grid;
			bool m_playing;
			bool m_show_fps;
			bool m_draw_grid;
			uint32_t m_step;
			double m_framerate;
			const Model* m_model;
			GLFWwindow* m_window;
			canvas::Scene* m_scene;
			Particles* m_particles;
			std::vector<canvas::mat4> m_walls_matrix;
			std::vector<canvas::objects::Square*> m_walls;
		};
	}
}
