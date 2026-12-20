#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

// the masks of the wipers worked out from the rubbers of their blades: a model gives a wiper the submodel of the rubber of its
// blade (<prefix>N_guma beside <prefix>N_p1 of animwiperprefix:, a child of the arm, turned with it), and the glasses of the cab
// read where the rubber went from its place now, instead of the mask drawn into a texture (wipermask). The same sweep in every
// cab of the vehicle, whatever the cabs are placed at, and seen from the eye: the rubber lies on the outer glass, the glass of the
// cab is drawn inside it, so the place a pixel of the glass shows is where the ray from the eye through it meets the rubber
class TDynamicObject;
namespace gl
{
struct scene_ubs;
}

namespace gfx::wiper_rubber
{

// a rubber in the space of the model (of the vehicle, the cab is drawn in it too)
struct shape
{
	bool valid{false};
	glm::dvec3 pivot{0.0}; // the place of the axis of the arm
	glm::dvec3 axis{0.0};  // the axis of the arm, a unit vector, the way of the plane of the sweep
	glm::dvec3 e1{0.0};    // across the plane of the sweep: towards the middle of the rubber at rest
	glm::dvec3 e2{0.0};    // across the plane of the sweep: the way the blade goes out from its park
	glm::dvec2 inner{0.0}; // the end of the rubber nearer the axis at rest, in (e1, e2), metres
	glm::dvec2 outer{0.0}; // the end of the rubber further from the axis at rest
	double depth{0.0};     // how far along the axis from the pivot the rubber lies, metres
	double halfwidth{0.0}; // half the width of the band the rubber wipes, metres
	double angle{0.0};     // the sweep, radians (above 0)
};

// a rubber measured from its points (model space, at rest) and the arm which turns it: Arm the transformation of the arm to the
// model at rest (TSubModel::ParentMatrix), turned around its local y by Degrees at the far end (Wipers::Angle). Not valid for
// fewer than 2 points, a rubber on the axis or an arm which doesn't turn
inline shape measure(std::vector<glm::dvec3> const &Points, glm::dmat4 const &Arm, double const Degrees)
{
	shape rubber;
	if ((Points.size() < 2) || (std::abs(Degrees) < 1e-3))
		return rubber;
	rubber.pivot = glm::dvec3{Arm * glm::dvec4{0.0, 0.0, 0.0, 1.0}};
	auto const axis{glm::dvec3{Arm * glm::dvec4{0.0, 1.0, 0.0, 0.0}}};
	if (glm::length(axis) < 1e-9)
		return rubber;
	rubber.axis = glm::normalize(axis);
	glm::dvec3 middle{0.0};
	for (auto const &point : Points)
		middle += point;
	middle /= static_cast<double>(Points.size());
	auto const offset{middle - rubber.pivot};
	rubber.depth = glm::dot(offset, rubber.axis);
	auto const across{offset - rubber.axis * rubber.depth};
	if (glm::length(across) < 1e-4)
		return rubber;
	rubber.e1 = glm::normalize(across);
	// the way the blade goes out: the middle of the rubber turned a little the way the arm turns, as the model turns it (the arm
	// turned around its local y, in its own space, whatever handedness its transformation has)
	auto const turn{glm::rotate(glm::dmat4{1.0}, glm::radians(Degrees * 0.01), glm::dvec3{0.0, 1.0, 0.0})};
	auto const moved{glm::dvec3{Arm * turn * glm::inverse(Arm) * glm::dvec4{middle, 1.0}}};
	auto out{moved - middle};
	out -= rubber.axis * glm::dot(out, rubber.axis);
	out -= rubber.e1 * glm::dot(out, rubber.e1);
	if (glm::length(out) < 1e-12)
		return rubber;
	rubber.e2 = glm::normalize(out);
	// the rubber across the plane: the line through its points (their main direction), from the nearest to the furthest
	std::vector<glm::dvec2> flat;
	flat.reserve(Points.size());
	glm::dvec2 centre{0.0};
	for (auto const &point : Points)
	{
		auto const local{point - rubber.pivot};
		flat.emplace_back(glm::dot(local, rubber.e1), glm::dot(local, rubber.e2));
		centre += flat.back();
	}
	centre /= static_cast<double>(flat.size());
	double xx{0.0}, xy{0.0}, yy{0.0};
	for (auto const &point : flat)
	{
		auto const d{point - centre};
		xx += d.x * d.x;
		xy += d.x * d.y;
		yy += d.y * d.y;
	}
	// the eigenvector of the larger eigenvalue of [[xx xy] [xy yy]]
	auto const half{0.5 * (xx - yy)};
	auto const larger{0.5 * (xx + yy) + std::sqrt(half * half + xy * xy)};
	glm::dvec2 along{(std::abs(xy) > 1e-15) ? glm::dvec2{xy, larger - xx} : ((xx >= yy) ? glm::dvec2{1.0, 0.0} : glm::dvec2{0.0, 1.0})};
	along = glm::normalize(along);
	if (glm::dot(along, centre) < 0.0)
		along = -along;
	double first{0.0}, last{0.0}, side{0.0};
	for (auto const &point : flat)
	{
		auto const d{point - centre};
		auto const t{glm::dot(d, along)};
		first = std::min(first, t);
		last = std::max(last, t);
		side = std::max(side, std::abs(d.x * along.y - d.y * along.x));
	}
	rubber.inner = centre + along * first;
	rubber.outer = centre + along * last;
	if (glm::length(rubber.outer) - glm::length(rubber.inner) < 1e-3)
		return rubber;
	rubber.halfwidth = std::max(side, 0.002);
	rubber.angle = glm::radians(std::abs(Degrees));
	rubber.valid = true;
	return rubber;
}

// the place of the blade (0 .. 1, as dWiperPos) the model shows at the turn of the arm Turn (0 .. 1 of the sweep): the arm
// turns by smoothInterpolate of the place (TDynamicObject::UpdateWiper), this undoes it
inline double place_of_turn(double const Turn)
{
	auto const turn{std::clamp(Turn, 0.0, 1.0)};
	return 0.5 - std::sin(std::asin(1.0 - 2.0 * turn) / 3.0);
}

// the mask of the rubber at Point (model space) seen along Direction (a unit vector, from the eye through the point; the axis of
// the arm for the glass as it is, without the eye): 0 where the rubber doesn't go, else the place of the blade when it went
// over it, 0.004 .. 1 as the masks of the textures hold it (the shaders, mat_rain_windscreen, wiper_rubber.glsl, work it out the
// same way)
inline double mask(shape const &Rubber, glm::dvec3 const &Point, glm::dvec3 const &Direction)
{
	if (false == Rubber.valid)
		return 0.0;
	auto const towards{glm::dot(Direction, Rubber.axis)};
	if (std::abs(towards) < 1e-4)
		return 0.0;
	auto const plane{Rubber.pivot + Rubber.axis * Rubber.depth};
	auto const hit{Point + Direction * (glm::dot(plane - Point, Rubber.axis) / towards)};
	auto const local{hit - Rubber.pivot};
	glm::dvec2 const flat{glm::dot(local, Rubber.e1), glm::dot(local, Rubber.e2)};
	auto const radius{glm::length(flat)};
	auto const nearest{glm::length(Rubber.inner)};
	auto const furthest{glm::length(Rubber.outer)};
	if ((radius < nearest) || (radius > furthest))
		return 0.0;
	// the point of the rubber at rest as far from the axis: |inner + s (outer - inner)| = radius
	auto const run{Rubber.outer - Rubber.inner};
	auto const qa{glm::dot(run, run)};
	auto const qb{2.0 * glm::dot(Rubber.inner, run)};
	auto const qc{glm::dot(Rubber.inner, Rubber.inner) - radius * radius};
	auto const delta{std::max(qb * qb - 4.0 * qa * qc, 0.0)};
	auto const s{std::clamp((-qb + std::sqrt(delta)) / (2.0 * qa), 0.0, 1.0)};
	auto const rest{Rubber.inner + run * s};
	auto turn{std::atan2(flat.y, flat.x) - std::atan2(rest.y, rest.x)};
	constexpr double pi{3.14159265358979323846};
	turn = std::remainder(turn, 2.0 * pi);
	auto const band{Rubber.halfwidth / std::max(radius, 1e-3)};
	if ((turn < -band) || (turn > Rubber.angle + band))
		return 0.0;
	return std::max(place_of_turn(turn / Rubber.angle), 0.004);
}

// the rubber of wiper Wiper of the vehicle, as its model has it at rest (not valid without one)
shape of(TDynamicObject const &Vehicle, int Wiper);

// the rubbers of the wipers each channel of the masks follows (Channels, TDynamicObject::WiperMaskChannels()) put in the scene
// block for the glasses of the cab of Vehicle (gl::scene_ubs::wiper_rubber), none without the vehicle or the rubbers
void publish(gl::scene_ubs &Scene, TDynamicObject const *Vehicle, std::array<int, 4> const &Channels);

} // namespace gfx::wiper_rubber
