//std
#include <cmath>
#include <thread>
#include <stdexcept>

//DEM
#include "DEM/inc/Model.hpp"

#include "DEM/inc/Draw/Grid.hpp"
#include "DEM/inc/Draw/Engine.hpp"
#include "DEM/inc/Draw/Particles.hpp"

#include "DEM/inc/Walls/Plane.hpp"
#include "DEM/inc/Particles/Particle.hpp"

//Canvas
#include "Canvas/inc/API/Loader.hpp"
#include "Canvas/inc/Lights/Ambient.hpp"
#include "Canvas/inc/Lights/Direction.hpp"
#include "Canvas/inc/Objects/2D/Square.hpp"

static const char command[] = "ffmpeg -y -f rawvideo -loglevel error -pixel_format rgba -video_size %dx%d -framerate 60 -i - -vf vflip -c:v libx264 -preset medium -crf 18 -pix_fmt yuv444p video.mp4";

namespace dem
{
	namespace draw
	{
		//constructor
		Engine::Engine(const Model* model) : m_grid{nullptr}, m_playing{false}, m_show_fps{false}, m_draw_grid{false}, m_step{0}, m_framerate{60}, m_model{model}, m_particles{nullptr}
		{
			if(m_model->record_steps() == 0)
			{
				throw std::runtime_error("Engine: model has no recorded steps (call solve first)!");
			}
			setup_glfw();
			setup_scene();
			setup_callbacks();
		}

		//destructor
		Engine::~Engine(void)
		{
			delete m_scene;
			glfwTerminate();
		}

		//start
		void Engine::start(void)
		{
			glfwSetTime(0);
			float t1 = 0, t2;
			m_scene->update();
			while(!glfwWindowShouldClose(m_window))
			{
				//time
				t2 = (float) glfwGetTime();
				//play
				if(m_playing)
				{
					update_step_increase(m_window);
					const uint32_t t = uint32_t(1000 / m_framerate);
					std::this_thread::sleep_for(std::chrono::milliseconds(t));
				}
				//animations
				glfwPollEvents();
				m_scene->time(t2);
				m_scene->update_animations();
				//draw
				m_scene->draw();
				glfwSwapBuffers(m_window);
				//framerate
				print_fps(t1, t2);
			}
		}

		//data
		uint32_t Engine::step(void) const
		{
			return m_step;
		}
		uint32_t Engine::step(uint32_t step)
		{
			m_step = step;
			m_grid->step(step);
			m_particles->step(step);
			update_walls();
			return m_step;
		}

		Particles* Engine::particles(void) const
		{
			return m_particles;
		}

		bool Engine::show_fps(void) const
		{
			return m_show_fps;
		}
		bool Engine::show_fps(bool show_fps)
		{
			return m_show_fps = show_fps;
		}

		bool Engine::draw_grid(void) const
		{
			return m_draw_grid;
		}
		bool Engine::draw_grid(bool draw_grid)
		{
			m_grid->visible(draw_grid);
			return m_draw_grid = draw_grid;
		}

		double Engine::framerate(void) const
		{
			return m_framerate;
		}
		double Engine::framerate(double framerate)
		{
			return m_framerate = framerate;
		}

		//setup
		void Engine::setup_glfw(void)
		{
			//library
			if(glfwInit() != GLFW_TRUE)
			{
				throw std::runtime_error("GLFW initialization failed!");
			}
			//window
			glfwWindowHint(GLFW_SAMPLES, 4);
			glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
			glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 6);
			glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
			m_window = glfwCreateWindow(900, 900, "DEM", nullptr, nullptr);
			if(!m_window)
			{
				glfwTerminate();
				throw std::runtime_error("GLFW window initialization failed!");
			}
			//context
			glfwMakeContextCurrent(m_window);
			//v-sync
			glfwSwapInterval(0);
			//functions
			canvas::load_functions();
		}
		void Engine::setup_scene(void)
		{
			//scene
			m_scene = new canvas::Scene;
			canvas::shaders::Shader::add_path("shd/");
			canvas::shaders::Shader::add_path("../Canvas/shd/");
			//particles
			m_particles = new Particles(m_model);
			m_scene->add_object(m_particles);
			//grid
			m_grid = new Grid(m_model);
			m_grid->visible(m_draw_grid);
			m_scene->add_object(m_grid);
			//bounding box
			canvas::cameras::BoundingBox bounding_box;
			bounding_box.reset();
			const uint32_t ns = m_model->record_steps();
			const uint32_t np = uint32_t(m_model->particles().size());
			for(uint32_t i = 0; i < np; i++)
			{
				const double r = m_model->particle(i)->radius();
				for(uint32_t j = 0; j < ns; j++)
				{
					const float* x = m_model->record_position(j, i);
					const double x_min[] = {x[0] - r, x[1] - r, x[2] - r};
					const double x_max[] = {x[0] + r, x[1] + r, x[2] + r};
					bounding_box.insert_vertex(x_min);
					bounding_box.insert_vertex(x_max);
				}
			}
			bounding_box.repair();
			//planes
			setup_planes(bounding_box);
			//lights
			m_scene->light().add_direction();
			m_scene->light().add_direction();
			m_scene->light().ambient()->color({0.30f, 0.30f, 0.30f});
			m_scene->light().direction(0)->color({0.60f, 0.60f, 0.60f});
			m_scene->light().direction(1)->color({0.30f, 0.30f, 0.30f});
			m_scene->light().direction(0)->direction({+1.00f, +2.00f, +3.00f});
			m_scene->light().direction(1)->direction({-1.00f, -2.00f, -3.00f});
			//camera
			m_scene->setup();
			m_scene->update();
			m_scene->camera().fixed_bounding_box(true);
			m_scene->camera().bounding_box(bounding_box);
			//screen
			int32_t width, height;
			glfwGetWindowSize(m_window, &width, &height);
			m_scene->camera().callback_reshape(width, height);
		}
		void Engine::setup_planes(canvas::cameras::BoundingBox& bounding_box)
		{
			//domain: particles and plane points
			for(const walls::Plane* plane : m_model->planes()) bounding_box.insert_vertex(plane->point());
			const uint32_t ns = m_model->record_steps();
			const uint32_t np = uint32_t(m_model->particles().size());
			//planes
			for(const walls::Plane* plane : m_model->planes())
			{
				//domain in the plane frame (rotating planes: particles brought back to t = 0)
				canvas::cameras::BoundingBox box = bounding_box;
				const double* o = plane->omega();
				if(o[0] != 0 || o[1] != 0 || o[2] != 0)
				{
					box.reset();
					double R[9];
					const double* xr = plane->center();
					for(const walls::Plane* wall : m_model->planes()) box.insert_vertex(wall->point());
					for(uint32_t j = 0; j < ns; j++)
					{
						plane->rotation(m_model->record_time(j), R);
						for(uint32_t i = 0; i < np; i++)
						{
							const float* x = m_model->record_position(j, i);
							const double r = m_model->particle(i)->radius();
							const double d[] = {x[0] - xr[0], x[1] - xr[1], x[2] - xr[2]};
							const double y[] = {
								xr[0] + R[0] * d[0] + R[3] * d[1] + R[6] * d[2],
								xr[1] + R[1] * d[0] + R[4] * d[1] + R[7] * d[2],
								xr[2] + R[2] * d[0] + R[5] * d[1] + R[8] * d[2]};
							const double y_min[] = {y[0] - r, y[1] - r, y[2] - r};
							const double y_max[] = {y[0] + r, y[1] + r, y[2] + r};
							box.insert_vertex(y_min);
							box.insert_vertex(y_max);
						}
					}
					box.repair();
				}
				const float* x_min = box.min();
				const float* x_max = box.max();
				//rotation e3 -> n (axis k, angle t)
				const double* n = plane->normal();
				const double* p = plane->point();
				const double t = acos(fmax(-1.0, fmin(1.0, n[2])));
				const double r = sqrt(n[0] * n[0] + n[1] * n[1]);
				const double k[] = {r > 1e-12 ? -n[1] / r : 1, r > 1e-12 ? n[0] / r : 0, 0};
				//tangent axes: t1 = R * e1, t2 = n x t1
				double t1[3], t2[3];
				const double c = cos(t), s = sin(t), ku = k[0];
				for(unsigned i = 0; i < 3; i++)
				{
					const double e = i == 0 ? 1 : 0;
					const double kxu[] = {0, k[2], -k[1]};
					t1[i] = e * c + kxu[i] * s + k[i] * ku * (1 - c);
				}
				t2[0] = n[1] * t1[2] - n[2] * t1[1];
				t2[1] = n[2] * t1[0] - n[0] * t1[2];
				t2[2] = n[0] * t1[1] - n[1] * t1[0];
				//extent: domain corners projected on the plane
				double a_min = +1e30, a_max = -1e30, b_min = +1e30, b_max = -1e30;
				for(unsigned j = 0; j < 8; j++)
				{
					double a = 0, b = 0;
					for(unsigned i = 0; i < 3; i++)
					{
						const double x = (j >> i) & 1 ? x_max[i] : x_min[i];
						a += (x - p[i]) * t1[i];
						b += (x - p[i]) * t2[i];
					}
					a_min = fmin(a_min, a);
					a_max = fmax(a_max, a);
					b_min = fmin(b_min, b);
					b_max = fmax(b_max, b);
				}
				//center
				const double ac = (a_min + a_max) / 2;
				const double bc = (b_min + b_max) / 2;
				const canvas::vec3 xc(
					float(p[0] + ac * t1[0] + bc * t2[0]),
					float(p[1] + ac * t1[1] + bc * t2[1]),
					float(p[2] + ac * t1[2] + bc * t2[2]));
				//square
				canvas::objects::Square* square = new canvas::objects::Square;
				square->scale({float(a_max - ac), float(b_max - bc), 1.0f});
				square->rotate({float(t * k[0]), float(t * k[1]), float(t * k[2])});
				square->shift(xc);
				square->color_fill({0.70f, 0.70f, 0.70f, 0.20f});
				square->color_stroke({1.00f, 1.00f, 1.00f, 0.60f});
				m_walls_matrix.push_back(square->model_matrix());
				m_walls.push_back(square);
				m_scene->add_object(square);
			}
		}
		void Engine::setup_callbacks(void)
		{
			glfwSetWindowUserPointer(m_window, this);
			glfwSetKeyCallback(m_window, callback_keyboard);
			glfwSetScrollCallback(m_window, callback_wheel);
			glfwSetWindowSizeCallback(m_window, callback_resize);
			glfwSetCursorPosCallback(m_window, callback_position);
			glfwSetMouseButtonCallback(m_window, callback_button);
		}

		//walls
		void Engine::update_walls(void)
		{
			const double t = m_model->record_time(m_step);
			for(uint32_t i = 0; i < m_walls.size(); i++)
			{
				const walls::Plane* plane = m_model->plane(i);
				const double* o = plane->omega();
				const double w = sqrt(o[0] * o[0] + o[1] * o[1] + o[2] * o[2]);
				if(w == 0) continue;
				const double a = plane->angle(t) / w;
				const double* c = plane->center();
				const canvas::vec3 xc = {float(c[0]), float(c[1]), float(c[2])};
				const canvas::vec3 tr = {float(a * o[0]), float(a * o[1]), float(a * o[2])};
				m_walls[i]->model_matrix(canvas::mat4::rotation(xc, tr) * m_walls_matrix[i]);
			}
		}

		//print
		void Engine::print_fps(float& t1, float t2)
		{
			if(m_show_fps) printf("FPS: %d\n", uint32_t(1 / (t2 - t1)));
			t1 = t2;
		}

		//update
		void Engine::update_playing(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//playing
			engine->m_playing = !engine->m_playing;
		}
		void Engine::update_draw_grid(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//grid
			engine->draw_grid(!engine->m_draw_grid);
		}
		void Engine::update_recording(GLFWwindow* window)
		{
			//data
			char buffer[512];
			int32_t width, height;
			glReadBuffer(GL_BACK);
			glPixelStorei(GL_PACK_ALIGNMENT, 1);
			glfwGetFramebufferSize(window, &width, &height);
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			const uint32_t ns = engine->m_model->record_steps();
			//command
			sprintf(buffer, command, width, height);
			//stream
			FILE* stream = popen(buffer, "w");
			uint8_t* pixels = new uint8_t[4 * width * height];
			//steps
			engine->m_playing = false;
			for(uint32_t i = 0; i < ns; i++)
			{
				engine->step(i);
				engine->m_scene->update();
				engine->m_scene->draw();
				glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
				fwrite(pixels, sizeof(uint8_t), 4 * width * height, stream);
				glfwSwapBuffers(window);
			}
			//close
			pclose(stream);
			delete[] pixels;
		}
		void Engine::update_step_last(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			const uint32_t ns = engine->m_model->record_steps();
			//draw
			engine->step(ns - 1);
			if(!engine->m_show_fps) printf("step: %d\n", ns - 1);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_first(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//draw
			engine->step(0);
			if(!engine->m_show_fps) printf("step: %d\n", 0);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_increase(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//step
			const uint32_t is = engine->m_step;
			const uint32_t ns = engine->m_model->record_steps();
			//draw
			engine->step((is + 1) % ns);
			if(!engine->m_show_fps) printf("step: %d\n", (is + 1) % ns);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_decrease(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//step
			const uint32_t is = engine->m_step;
			const uint32_t ns = engine->m_model->record_steps();
			//draw
			engine->step(is != 0 ? is - 1 : ns - 1);
			if(!engine->m_show_fps) printf("step: %d\n", is != 0 ? is - 1 : ns - 1);
			//update
			engine->m_scene->update();
		}
		void Engine::update_framerate_increase(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//framerate
			engine->m_framerate *= 1.10;
		}
		void Engine::update_framerate_decrease(GLFWwindow* window)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//framerate
			engine->m_framerate /= 1.10;
		}

		//canvas
		uint32_t Engine::canvas_modifiers(int32_t glfw_modifiers)
		{
			//data
			int32_t glfw_list[] = {
				GLFW_MOD_ALT, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL};
			canvas::modifier canvas_list[] = {
				canvas::modifier::alt, canvas::modifier::shift, canvas::modifier::control};
			//modifiers
			uint32_t canvas_modifiers = 0;
			for(uint32_t i = 0; i < 3; i++)
			{
				if(glfw_modifiers & glfw_list[i])
				{
					canvas_modifiers |= uint32_t(canvas_list[i]);
				}
			}
			//return
			return canvas_modifiers;
		}
		canvas::button Engine::canvas_button(int32_t glfw_button)
		{
			//data
			int32_t glfw_list[] = {
				GLFW_MOUSE_BUTTON_LEFT, GLFW_MOUSE_BUTTON_RIGHT, GLFW_MOUSE_BUTTON_MIDDLE};
			canvas::button canvas_list[] = {
				canvas::button::left, canvas::button::right, canvas::button::middle};
			//modifiers
			for(uint32_t i = 0; i < 3; i++)
			{
				if(glfw_button == glfw_list[i])
				{
					return canvas_list[i];
				}
			}
			//return
			return canvas::button::none;
		}

		//callbacks
		void Engine::callback_wheel(GLFWwindow* window, double dx1, double dx2)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//camera
			engine->m_scene->camera().callback_wheel(dx2 < 0);
			//update
			glfwSwapBuffers(window);
		}
		void Engine::callback_button(GLFWwindow* window, int32_t button, int32_t action, int32_t modifiers)
		{
			//data
			double x1, x2;
			glfwGetCursorPos(window, &x1, &x2);
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//callback
			engine->m_scene->camera().callback_mouse(canvas_button(button), action == GLFW_PRESS, int32_t(x1), int32_t(x2), canvas_modifiers(modifiers));
			//update
			glfwSwapBuffers(window);
		}
		void Engine::callback_resize(GLFWwindow* window, int32_t width, int32_t height)
		{
			//data
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//camera
			engine->m_scene->camera().callback_reshape(width, height);
		}
		void Engine::callback_position(GLFWwindow* window, double x1, double x2)
		{
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			engine->m_scene->camera().callback_motion(int32_t(x1), int32_t(x2));
			glfwSwapBuffers(window);
		}
		void Engine::callback_keyboard(GLFWwindow* window, int32_t key, int32_t scancode, int32_t action, int32_t mods)
		{
			//data
			if(action == GLFW_RELEASE) return;
			const bool shift = mods & GLFW_MOD_SHIFT;
			const bool control = mods & GLFW_MOD_CONTROL;
			const char* key_name = glfwGetKeyName(key, 0);
			Engine* engine = (Engine*) glfwGetWindowUserPointer(window);
			//play
			if(shift && key == GLFW_KEY_P) update_playing(window);
			//grid
			else if(shift && key == GLFW_KEY_G) update_draw_grid(window);
			//recording
			else if(shift && key == GLFW_KEY_R) update_recording(window);
			//step
			else if(control && shift && key == GLFW_KEY_LEFT) update_step_first(window);
			else if(control && shift && key == GLFW_KEY_RIGHT) update_step_last(window);
			else if(!control && shift && key == GLFW_KEY_LEFT) update_step_decrease(window);
			else if(!control && shift && key == GLFW_KEY_RIGHT) update_step_increase(window);
			//framerate
			else if(!control && shift && key == GLFW_KEY_UP) update_framerate_increase(window);
			else if(!control && shift && key == GLFW_KEY_DOWN) update_framerate_decrease(window);
			//camera
			else if(key_name) engine->m_scene->camera().callback_key(*key_name);
			//close
			else if(key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, true);
		}
	}
}
