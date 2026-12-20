#include "stdafx.h"
#include "rendering/common/wiperrubber.h"

#include "gl/ubo.h"
#include "model/Model3d.h"
#include "physics/vehicle.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "simulation/simulation.h"
#include "utilities/utilities.h"

#include <glm/gtc/type_ptr.hpp>

namespace gfx::wiper_rubber
{

namespace
{

// the transformation of a submodel to the space of the model, at rest
glm::dmat4 rest_transform(TSubModel const *Submodel)
{
	float4x4 matrix;
	Submodel->ParentMatrix(&matrix);
	return glm::dmat4{glm::make_mat4(matrix.readArray())};
}

} // namespace

shape of(TDynamicObject const &Vehicle, int const Wiper)
{
	if ((Wiper < 0) || (Wiper >= static_cast<int>(Vehicle.wiperRubbers.size())) || (Vehicle.wipers == nullptr) || (Vehicle.physics == nullptr) ||
	    (Wiper >= Vehicle.physics->wipers.Count()))
		return {};
	auto const *rubber{Vehicle.wiperRubbers[Wiper]};
	auto const *arm{(Vehicle.wipers[Wiper].smElement != nullptr) ? Vehicle.wipers[Wiper].smElement[0] : nullptr};
	if ((rubber == nullptr) || (arm == nullptr))
		return {};
	auto const &vertices{(rubber->m_geometry.handle != null_handle) ? GfxRenderer->Vertices(rubber->m_geometry.handle) : rubber->Vertices};
	auto const transform{rest_transform(rubber)};
	std::vector<glm::dvec3> points;
	points.reserve(vertices.size());
	for (auto const &vertex : vertices)
		points.emplace_back(transform * glm::dvec4{glm::dvec3{vertex.position}, 1.0});
	// a rubber of the blade <prefix>N_p3, which the model turns back by the turn of the arm: kept parallel, it hangs where the
	// blade does
	auto const *blade{Vehicle.wipers[Wiper].smElement[2]};
	bool onblade{false};
	for (auto const *parent{rubber->Parent}; (parent != nullptr) && (blade != nullptr); parent = parent->Parent)
	{
		if (parent == blade)
		{
			onblade = true;
			break;
		}
	}
	if (onblade)
	{
		auto const mount{glm::dvec3{rest_transform(blade) * glm::dvec4{0.0, 0.0, 0.0, 1.0}}};
		return measure(points, rest_transform(arm), Vehicle.physics->wipers.Angle(Wiper), &mount);
	}
	return measure(points, rest_transform(arm), Vehicle.physics->wipers.Angle(Wiper));
}

bool driver_eye(TDynamicObject const &Vehicle, glm::dvec3 &Eye)
{
	if (FreeFlyModeFlag || (simulation::Train == nullptr) || (simulation::Train->Dynamic() != &Vehicle))
		return false;
	Eye = simulation::Train->pMechOffset;
	return true;
}

void publish(gl::scene_ubs &Scene, TDynamicObject const *Vehicle, std::array<int, 4> const &Channels)
{
	for (auto &value : Scene.wiper_rubber)
		value = glm::vec4{0.f};
	if (Vehicle == nullptr)
		return;
	// the place of the vehicle the rubbers are given from, as the place of the camera is (gl::scene_ubs::camera_hi, camera_lo)
	auto const origin{Vehicle->GetPosition()};
	auto const high{glm::floor(origin / 64.0) * 64.0};
	Scene.wiper_origin_hi = glm::vec4{glm::vec3{high}, 0.f};
	Scene.wiper_origin_lo = glm::vec4{glm::vec3{origin - high}, 0.f};
	auto const &model{Vehicle->mMatrix};
	auto const turn{glm::dmat3{model}};
	Scene.wiper_eye = glm::vec4{0.f};
	if (glm::dvec3 eye; driver_eye(*Vehicle, eye))
		Scene.wiper_eye = glm::vec4{glm::vec3{glm::dvec3{model * glm::dvec4{eye, 1.0}}}, 1.f};
	for (std::size_t channel = 0; channel < Channels.size(); ++channel)
	{
		auto const rubber{of(*Vehicle, Channels[channel])};
		if (false == rubber.valid)
			continue;
		// the vehicle is drawn moved to its place and turned by its matrix (scene_walk::Render_cab): the rubber in the world,
		// from the place of the vehicle
		auto const pivot{glm::dvec3{model * glm::dvec4{rubber.pivot, 1.0}}};
		auto axis{glm::normalize(turn * rubber.axis)};
		auto const e1{glm::normalize(turn * rubber.e1)};
		auto const e2{glm::normalize(turn * rubber.e2)};
		auto depth{rubber.depth};
		// the shaders take e2 as axis x e1: the axis turned the other way where it isn't (the plane of the rubber stays)
		if (glm::dot(glm::cross(axis, e1), e2) < 0.0)
		{
			axis = -axis;
			depth = -depth;
		}
		auto *block{&Scene.wiper_rubber[channel * 5]};
		block[0] = glm::vec4{glm::vec3{pivot}, static_cast<float>(rubber.angle)};
		block[1] = glm::vec4{glm::vec3{axis}, static_cast<float>(depth)};
		block[2] = glm::vec4{glm::vec3{e1}, static_cast<float>(rubber.halfwidth)};
		block[3] = glm::vec4{static_cast<float>(rubber.inner.x), static_cast<float>(rubber.inner.y), static_cast<float>(rubber.outer.x), static_cast<float>(rubber.outer.y)};
		block[4] = glm::vec4{static_cast<float>(rubber.reach.x), static_cast<float>(rubber.reach.y), rubber.parallel ? 1.f : 0.f, 0.f};
	}
}

} // namespace gfx::wiper_rubber
