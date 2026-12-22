#include "stdafx.h"
#include "rendering/common/wiperrubber.h"

#include "gl/ubo.h"
#include "model/material.h"
#include "utilities/Logs.h"
#include "model/Model3d.h"
#include "physics/vehicle.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "simulation/simulation.h"
#include "utilities/utilities.h"

#include <glm/gtc/type_ptr.hpp>

#include <cmath>
#include <format>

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

namespace
{

// calls Visit for every submodel of the branch, its children and its siblings
template <typename Visit> void visit(TSubModel const *Start, Visit &&Visitor)
{
	// the model's walk asks for submodels it may change; nothing of them is changed here
	for (auto *submodel{const_cast<TSubModel *>(Start)}; submodel != nullptr; submodel = submodel->NextGet())
	{
		Visitor(static_cast<TSubModel const *>(submodel));
		visit(submodel->ChildGet(), Visitor);
	}
}

// the triangles of a submodel with Material laid into the places of the texels of a mask (Size x Size, model space)
void lay(TSubModel const *Submodel, std::size_t const Material, int const Size, std::vector<glm::vec4> &Places, std::vector<glm::vec3> &Normals)
{
	if ((Submodel->m_material != static_cast<material_handle>(Material)) || (Submodel->eType != GL_TRIANGLES))
		return;
	auto const &vertices{(Submodel->m_geometry.handle != null_handle) ? GfxRenderer->Vertices(Submodel->m_geometry.handle) : Submodel->Vertices};
	if (vertices.size() < 3)
		return;
	gfx::index_array const *indices{nullptr};
	if ((Submodel->m_geometry.handle != null_handle) && (Submodel->m_geometry.index_count > 0))
		indices = &GfxRenderer->Indices(Submodel->m_geometry.handle);
	else if (false == Submodel->Indices.empty())
		indices = &Submodel->Indices;
	auto const transform{glm::mat4{rest_transform(Submodel)}};
	auto const count{(indices != nullptr) ? indices->size() : vertices.size()};
	for (std::size_t first = 0; first + 2 < count; first += 3)
	{
		std::array<glm::vec3, 3> position;
		std::array<glm::vec2, 3> uv;
		bool valid{true};
		for (std::size_t corner = 0; corner < 3; ++corner)
		{
			auto const index{(indices != nullptr) ? static_cast<std::size_t>((*indices)[first + corner]) : first + corner};
			if (index >= vertices.size())
			{
				valid = false;
				break;
			}
			position[corner] = glm::vec3{transform * glm::vec4{vertices[index].position, 1.f}};
			uv[corner] = vertices[index].texture;
		}
		if (false == valid)
			continue;
		glm::mat2 const uvedges{uv[1] - uv[0], uv[2] - uv[0]};
		if (std::abs(glm::determinant(uvedges)) < 1e-12f)
			continue;
		auto const inverse{glm::inverse(uvedges)};
		// a triangle laid on a repeat of the texture is taken to the first one (the mask repeats with it)
		auto const shift{glm::floor((uv[0] + uv[1] + uv[2]) / 3.f)};
		for (auto &corner : uv)
			corner -= shift;
		auto const lower{glm::max(glm::ivec2{glm::floor(glm::min(glm::min(uv[0], uv[1]), uv[2]) * static_cast<float>(Size))} - 1, glm::ivec2{0})};
		auto const upper{glm::min(glm::ivec2{glm::ceil(glm::max(glm::max(uv[0], uv[1]), uv[2]) * static_cast<float>(Size))} + 1, glm::ivec2{Size - 1})};
		auto const e1{position[1] - position[0]};
		auto const e2{position[2] - position[0]};
		auto const across{glm::cross(e1, e2)};
		if (glm::length(across) < 1e-12f)
			continue;
		auto const normal{glm::normalize(across)};
		for (int y = lower.y; y <= upper.y; ++y)
		{
			for (int x = lower.x; x <= upper.x; ++x)
			{
				auto const point{(glm::vec2{static_cast<float>(x), static_cast<float>(y)} + 0.5f) / static_cast<float>(Size)};
				auto const weights{inverse * (point - uv[0])};
				// the texels a little past the edges too (a texel out), so the filtering near them takes the glass along
				auto const margin{1.5f / static_cast<float>(Size) / std::max(std::min(glm::length(uv[1] - uv[0]), glm::length(uv[2] - uv[0])), 1e-6f)};
				if ((weights.x < -margin) || (weights.y < -margin) || (weights.x + weights.y > 1.f + margin))
					continue;
				auto &place{Places[static_cast<std::size_t>(y) * Size + x]};
				auto const inside{(weights.x >= 0.f) && (weights.y >= 0.f) && (weights.x + weights.y <= 1.f)};
				// a texel inside the triangle wins over one past the edge of another
				if ((place.w >= 1.f) && (false == inside))
					continue;
				place = glm::vec4{position[0] + e1 * weights.x + e2 * weights.y, inside ? 1.f : 0.5f};
				Normals[static_cast<std::size_t>(y) * Size + x] = normal;
			}
		}
	}
}

// the encoding of the textures of the masks (sRGB): the mask read by the shaders is linear
std::uint8_t encoded(double const Value)
{
	if (Value <= 0.0)
		return 0;
	auto const value{std::clamp(Value, 0.0, 1.0)};
	auto const srgb{(value <= 0.0031308) ? value * 12.92 : 1.055 * std::pow(value, 1.0 / 2.4) - 0.055};
	return static_cast<std::uint8_t>(std::clamp(std::lround(srgb * 255.0), 1L, 255L));
}

} // namespace

masks::~masks()
{
	release();
}

void masks::show(cab &Cab)
{
	if (false == Cab.ready)
		return;
	for (auto &glass : Cab.glasses)
	{
		// the materials of the glasses as the cab has them now (a fresh copy after the weather changed): the mask goes with them
		if (auto const now{static_cast<std::size_t>(glass.submodel->m_material)}; now != glass.material)
		{
			if (auto *old{m_material(glass.material)}; (old != nullptr) && (old->textures[glass.unit] == static_cast<texture_handle>(glass.texture)))
				old->textures[glass.unit] = static_cast<texture_handle>(glass.original);
			glass.material = now;
		}
		if (auto *material{m_material(glass.material)}; (material != nullptr) && (material->textures[glass.unit] != static_cast<texture_handle>(glass.texture)))
		{
			glass.original = static_cast<std::size_t>(material->textures[glass.unit]);
			material->textures[glass.unit] = static_cast<texture_handle>(glass.texture);
		}
	}
	Cab.shown = true;
}

void masks::hide(cab &Cab)
{
	if (Cab.shown)
	{
		for (auto const &glass : Cab.glasses)
		{
			if (auto *material{m_material(glass.material)}; (material != nullptr) && (material->textures[glass.unit] == static_cast<texture_handle>(glass.texture)))
				material->textures[glass.unit] = static_cast<texture_handle>(glass.original);
		}
	}
	Cab.shown = false;
}

void masks::collect(cab &Cab)
{
	if ((false == Cab.job.valid()) || (Cab.job.wait_for(std::chrono::seconds(0)) != std::future_status::ready))
		return;
	auto const result{Cab.job.get()};
	for (std::size_t index = 0; (index < Cab.glasses.size()) && (index < result.pixels.size()); ++index)
		GfxRenderer->Texture(static_cast<texture_handle>(Cab.glasses[index].texture)).update_from_memory(size, size, result.pixels[index].data());
	Cab.ready = true;
}

void masks::forget(cab &Cab)
{
	if (Cab.job.valid())
		Cab.job.wait();
	Cab.job = {};
	if (m_material)
		hide(Cab);
	Cab.glasses.clear();
}

void masks::release()
{
	for (auto &kept : m_cabs)
		forget(*kept);
	m_cabs.clear();
	m_seen = nullptr;
}

void masks::build(cab &Cab, TDynamicObject const &Vehicle)
{
	auto *root{(Vehicle.mdKabina != nullptr) ? Vehicle.mdKabina->GetSMRoot() : nullptr};
	if ((root == nullptr) || (false == bool(m_material)))
		return;
	std::vector<std::pair<std::size_t, TSubModel const *>> materials;
	visit(root, [this, &materials](TSubModel const *Submodel) {
		auto const material{static_cast<std::size_t>(Submodel->m_material)};
		if ((Submodel->m_material == null_handle) || (Submodel->m_material <= 0) || (Submodel->eType != GL_TRIANGLES))
			return;
		if (std::ranges::any_of(materials, [material](auto const &Known) { return Known.first == material; }))
			return;
		if (auto const *opengl{m_material(material)}; (opengl != nullptr) && (opengl->shader != nullptr) && opengl->shader->texture_conf.contains("wipermask"))
			materials.emplace_back(material, Submodel);
	});
	auto const texels{static_cast<std::size_t>(size) * size};
	for (auto const &[material, submodel] : materials)
	{
		glass item;
		item.material = material;
		item.submodel = submodel;
		auto *opengl{m_material(material)};
		item.unit = static_cast<std::size_t>(opengl->shader->texture_conf.at("wipermask").id);
		item.original = static_cast<std::size_t>(opengl->textures[item.unit]);
		item.places.assign(texels, glm::vec4{0.f});
		item.normals.assign(texels, glm::vec3{0.f});
		visit(root, [&item](TSubModel const *Submodel) { lay(Submodel, item.material, size, item.places, item.normals); });
		item.texture = static_cast<std::size_t>(GfxRenderer->Fetch_Texture(std::format("internal_src:wiper_rubbers_{}_{}", reinterpret_cast<std::uintptr_t>(&Vehicle), material), true));
		if (item.texture == static_cast<std::size_t>(null_handle))
			continue;
		Cab.glasses.push_back(std::move(item));
	}
	if (false == Cab.glasses.empty())
		WriteLog(std::format("wiper masks: the masks of {} glasses of the cab from the rubbers of the blades", Cab.glasses.size()));
}

void masks::start(cab &Cab, TDynamicObject const &Vehicle)
{
	glm::dvec3 eye{0.0};
	auto const seen{driver_eye(Vehicle, eye)};
	Cab.eye = eye;
	Cab.eyeseen = seen;
	Cab.pending = false;
	// copies for the thread: the places of the glasses stay as they are while the cab is the same, the rubbers are copied
	std::vector<std::pair<std::vector<glm::vec4> const *, std::vector<glm::vec3> const *>> places;
	for (auto const &glass : Cab.glasses)
		places.emplace_back(&glass.places, &glass.normals);
	auto const rubbers{Cab.rubbers};
	Cab.job = std::async(std::launch::async, [places, rubbers, eye, seen]() {
		work result;
		for (auto const &[map, normals] : places)
		{
			// each rubber wipes the glass it falls on, not the side glasses nor the glasses of the other end
			std::array<claim, 4> claimed;
			for (std::size_t channel = 0; channel < rubbers.size(); ++channel)
				claimed[channel] = claim_of(rubbers[channel], *map, *normals);
			std::vector<std::uint8_t> pixels(map->size() * 4, 0);
			for (std::size_t texel = 0; texel < map->size(); ++texel)
			{
				auto const &place{(*map)[texel]};
				if (place.w <= 0.f)
					continue;
				glm::dvec3 const point{place};
				glm::dvec3 const normal{(*normals)[texel]};
				for (std::size_t channel = 0; channel < rubbers.size(); ++channel)
				{
					auto const &rubber{rubbers[channel]};
					if ((false == rubber.valid) || (false == claims(claimed[channel], rubber, point, normal)))
						continue;
					auto const towards{seen ? point - eye : rubber.axis};
					if (glm::length(towards) < 1e-6)
						continue;
					pixels[texel * 4 + channel] = encoded(mask(rubber, point, glm::normalize(towards), seen));
				}
			}
			result.pixels.push_back(std::move(pixels));
		}
		return result;
	});
}

void masks::update(TDynamicObject const *Vehicle)
{
	if (false == bool(m_material))
		return;
	auto const *model{(Vehicle != nullptr) ? static_cast<void const *>(Vehicle->mdKabina) : nullptr};
	// the masks worked out meanwhile go into their textures, of the cabs not seen too
	for (auto &kept : m_cabs)
		collect(*kept);
	if ((Vehicle == nullptr) || (model == nullptr))
	{
		// the cab not seen (the outside view): its masks stay worked out, the materials have their textures back
		if (m_seen != nullptr)
			hide(*m_seen);
		m_seen = nullptr;
		return;
	}
	if ((m_seen == nullptr) || (m_seen->vehicle != Vehicle) || (m_seen->model != model))
	{
		if (m_seen != nullptr)
			hide(*m_seen);
		m_seen = nullptr;
		// the masks of another vehicle forgotten
		std::erase_if(m_cabs, [this, Vehicle](std::unique_ptr<cab> &Kept) {
			if (Kept->vehicle == Vehicle)
				return false;
			forget(*Kept);
			return true;
		});
		auto const found{std::ranges::find_if(m_cabs, [Vehicle, model](auto const &Kept) { return (Kept->vehicle == Vehicle) && (Kept->model == model); })};
		if (found != m_cabs.end())
		{
			// a kept cab, the last seen at the end
			std::rotate(found, found + 1, m_cabs.end());
			m_seen = m_cabs.back().get();
			show(*m_seen);
		}
		else
		{
			while (m_cabs.size() >= kept)
			{
				forget(*m_cabs.front());
				m_cabs.erase(m_cabs.begin());
			}
			auto &added{*m_cabs.emplace_back(std::make_unique<cab>())};
			added.vehicle = Vehicle;
			added.model = model;
			m_seen = &added;
			// only when every channel which follows a wiper has the rubber of its blade
			auto const channels{Vehicle->WiperMaskChannels(Vehicle->WiperMaskCab())};
			bool any{false};
			bool all{true};
			for (std::size_t channel = 0; channel < channels.size(); ++channel)
			{
				if (channels[channel] < 0)
					continue;
				added.rubbers[channel] = of(*Vehicle, channels[channel]);
				any = any || added.rubbers[channel].valid;
				all = all && added.rubbers[channel].valid;
			}
			if ((false == any) || (false == all))
				return;
			added.channels = channels;
			build(added, *Vehicle);
			if (false == added.glasses.empty())
				start(added, *Vehicle);
			return;
		}
	}
	auto &seen{*m_seen};
	if (seen.glasses.empty())
		return;
	// the mask worked out given to the glasses, following the materials the cab has now
	show(seen);
	// the driver moved in the cab by a centimetre or more, or the channels follow other wipers: worked out again
	glm::dvec3 eye{0.0};
	auto const eyeseen{driver_eye(*Vehicle, eye)};
	auto const channels{Vehicle->WiperMaskChannels(Vehicle->WiperMaskCab())};
	if ((eyeseen != seen.eyeseen) || (eyeseen && (glm::distance(eye, seen.eye) >= 0.01)) || (channels != seen.channels))
		seen.pending = true;
	if (seen.pending && (false == seen.job.valid()))
	{
		if (channels != seen.channels)
		{
			// other wipers: their rubbers
			seen.channels = channels;
			for (std::size_t channel = 0; channel < channels.size(); ++channel)
				seen.rubbers[channel] = (channels[channel] >= 0) ? of(*Vehicle, channels[channel]) : shape{};
		}
		start(seen, *Vehicle);
	}
}

} // namespace gfx::wiper_rubber
