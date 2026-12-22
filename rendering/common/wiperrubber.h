#pragma once

#include <algorithm>
#include <array>
#include <functional>
#include <future>
#include <memory>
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
class TSubModel;
struct opengl_material;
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
	// a blade kept parallel by the arms (a pantograph: the blade <prefix>N_p3 turned back by the turn of the arm): the rubber goes
	// round without turning, every point of it on a circle of the arm. reach: from the axis to the place the blade hangs on, in
	// (e1, e2)
	bool parallel{false};
	glm::dvec2 reach{0.0};
};

// a rubber measured from its points (model space, at rest) and the arm which turns it: Arm the transformation of the arm to the
// model at rest (TSubModel::ParentMatrix), turned around its local y by Degrees at the far end (Wipers::Angle). Mount: for a
// blade kept parallel, the place it hangs on the arm (model space; null for a rubber turned with the arm). The rubber is taken
// as the line through its points (whatever shape they make: a strip, a triangle), from its nearest to its furthest point along
// it. Not valid for fewer than 2 points, a rubber on the axis or an arm which doesn't turn
inline shape measure(std::vector<glm::dvec3> const &Points, glm::dmat4 const &Arm, double const Degrees, glm::dvec3 const *Mount = nullptr)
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
	// the way the arm turns: a point at e1 from the axis turned a little, as the model turns the arm (around its local y, in its
	// own space, whatever handedness its transformation has)
	auto const turn{glm::rotate(glm::dmat4{1.0}, glm::radians(Degrees * 0.01), glm::dvec3{0.0, 1.0, 0.0})};
	auto const start{rubber.pivot + rubber.e1};
	auto const moved{glm::dvec3{Arm * turn * glm::inverse(Arm) * glm::dvec4{start, 1.0}}};
	auto out{moved - start};
	out -= rubber.axis * glm::dot(out, rubber.axis);
	out -= rubber.e1 * glm::dot(out, rubber.e1);
	if (glm::length(out) < 1e-12)
		return rubber;
	rubber.e2 = glm::normalize(out);
	if (Mount != nullptr)
	{
		auto const hang{*Mount - rubber.pivot};
		rubber.reach = glm::dvec2{glm::dot(hang, rubber.e1), glm::dot(hang, rubber.e2)};
		if (glm::length(rubber.reach) < 1e-3)
			return rubber;
		rubber.parallel = true;
	}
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
	if ((false == rubber.parallel) && (glm::length(rubber.outer) - glm::length(rubber.inner) < 1e-3))
		return rubber;
	if (glm::length(rubber.outer - rubber.inner) < 1e-3)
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

// the turn of the arm (radians, 0 .. the sweep) at which a rubber turned with the arm goes over the place Flat (in (e1, e2) from
// the axis); below -1e8 where it doesn't
inline double turn_turned(shape const &Rubber, glm::dvec2 const &Flat)
{
	constexpr double pi{3.14159265358979323846};
	auto const radius{glm::length(Flat)};
	auto const nearest{glm::length(Rubber.inner)};
	auto const furthest{glm::length(Rubber.outer)};
	if ((radius < nearest - Rubber.halfwidth) || (radius > furthest + Rubber.halfwidth))
		return -1e9;
	// the point of the rubber at rest as far from the axis: |inner + s (outer - inner)| = radius
	auto const run{Rubber.outer - Rubber.inner};
	auto const qa{glm::dot(run, run)};
	auto const qb{2.0 * glm::dot(Rubber.inner, run)};
	auto const qc{glm::dot(Rubber.inner, Rubber.inner) - radius * radius};
	auto const s{std::clamp((-qb + std::sqrt(std::max(qb * qb - 4.0 * qa * qc, 0.0))) / (2.0 * qa), 0.0, 1.0)};
	auto const rest{Rubber.inner + run * s};
	auto const turn{std::remainder(std::atan2(Flat.y, Flat.x) - std::atan2(rest.y, rest.x), 2.0 * pi)};
	auto const band{Rubber.halfwidth / std::max(radius, 1e-3)};
	if ((turn < -band) || (turn > Rubber.angle + band))
		return -1e9;
	return std::clamp(turn, 0.0, Rubber.angle);
}

// the same for a blade kept parallel: the rubber goes round on the circles of the arm, Flat = rest + R(turn) reach - reach, with
// rest a point of the rubber at rest; of two turns the first one the blade comes to
inline double turn_parallel(shape const &Rubber, glm::dvec2 const &Flat)
{
	auto const run{Rubber.outer - Rubber.inner};
	auto const length{glm::length(run)};
	auto const arm{glm::length(Rubber.reach)};
	// R(turn) reach = c - s run, |c - s run| = |reach|
	auto const c{Flat + Rubber.reach - Rubber.inner};
	auto const qa{glm::dot(run, run)};
	auto const qb{-2.0 * glm::dot(c, run)};
	auto const qc{glm::dot(c, c) - arm * arm};
	auto const delta{qb * qb - 4.0 * qa * qc};
	auto const margin{Rubber.halfwidth / std::max(length, 1e-3)};
	// the turns past the ends of the sweep are worked out poorly where the blade goes nearly along itself (the arm across the
	// way it parks): a place there is in the sweep when it is near enough the rubber at that end
	auto const near_end{[&](double const Turn) {
		auto const cosine{std::cos(Turn)};
		auto const sine{std::sin(Turn)};
		auto const shift{glm::dvec2{Rubber.reach.x * cosine - Rubber.reach.y * sine, Rubber.reach.x * sine + Rubber.reach.y * cosine} - Rubber.reach};
		auto const from{Flat - shift - Rubber.inner};
		auto const along{std::clamp(glm::dot(from, run) / qa, 0.0, 1.0)};
		return glm::length(from - run * along) <= Rubber.halfwidth * 1.5;
	}};
	auto best{-1e9};
	for (double const sign : {-1.0, 1.0})
	{
		if (delta < 0.0)
			break;
		auto const s{(-qb + sign * std::sqrt(delta)) / (2.0 * qa)};
		if ((s < -margin) || (s > 1.0 + margin))
			continue;
		auto const v{c - run * s};
		auto const turn{std::atan2(Rubber.reach.x * v.y - Rubber.reach.y * v.x, glm::dot(Rubber.reach, v))};
		if (((turn < 0.0) && (false == near_end(0.0))) || ((turn > Rubber.angle) && (false == near_end(Rubber.angle))))
			continue;
		auto const clamped{std::clamp(turn, 0.0, Rubber.angle)};
		if ((best < -1e8) || (clamped < best))
			best = clamped;
	}
	if (best < -1e8)
	{
		// no turn found (the end of the sweep where the blade goes along itself): the rubber at either end
		if (near_end(0.0))
			return 0.0;
		if (near_end(Rubber.angle))
			return Rubber.angle;
	}
	return best;
}

// the mask of the rubber at Point (model space) seen along Direction (a unit vector, from the eye through the point; the axis of
// the arm for the glass as it is, without the eye): 0 where the rubber doesn't go, else the place of the blade when it went
// over it, 0.004 .. 1 as the masks of the textures hold it (the shaders, mat_rain_windscreen, wiper_rubber.glsl, work it out the
// same way)
// Beyond: the rubber is there only past the point along Direction (seen from the eye: the glass between the eye and the
// blade), not behind it
inline double mask(shape const &Rubber, glm::dvec3 const &Point, glm::dvec3 const &Direction, bool const Beyond = false)
{
	if (false == Rubber.valid)
		return 0.0;
	auto const towards{glm::dot(Direction, Rubber.axis)};
	if (std::abs(towards) < 1e-4)
		return 0.0;
	auto const plane{Rubber.pivot + Rubber.axis * Rubber.depth};
	auto const along{glm::dot(plane - Point, Rubber.axis) / towards};
	// a few centimetres the other way: a glass of the cab a little outside the blade of the model
	if (Beyond && (along < -0.05))
		return 0.0;
	auto const hit{Point + Direction * along};
	auto const local{hit - Rubber.pivot};
	glm::dvec2 const flat{glm::dot(local, Rubber.e1), glm::dot(local, Rubber.e2)};
	auto const turn{Rubber.parallel ? turn_parallel(Rubber, flat) : turn_turned(Rubber, flat)};
	if (turn < -1e8)
		return 0.0;
	return std::max(place_of_turn(turn / Rubber.angle), 0.004);
}

// the glass a rubber wipes: the glass the rubber falls on first when thrown straight along the axis of its arm (the glasses
// facing that way, under 60 degrees from it; others, the side glasses, are never wiped by it). a place of the glasses belongs
// to the rubber when the glass there faces the axis and lies about as far along it as that glass (the nearest along it of the
// places the rubber covers when thrown straight; within Depth of it, for a glass curved under the blade): the glass of the
// other end of a cab with wipers at both ends lies a metre or more further
struct claim
{
	bool any{false};
	double nearest{0.0}; // how far along the axis from the plane of the sweep the glass the rubber falls on lies, metres
};
inline constexpr double claim_depth{0.15};

inline double from_sweep(shape const &Rubber, glm::dvec3 const &Point)
{
	return glm::dot(Point - (Rubber.pivot + Rubber.axis * Rubber.depth), Rubber.axis);
}

inline bool facing(shape const &Rubber, glm::dvec3 const &Normal)
{
	return std::abs(glm::dot(Normal, Rubber.axis)) >= 0.5;
}

// Places: where the texels of the glasses lie in the model (w 1 on the glass, inside a triangle), Normals: the unit normals of
// the glass there
inline claim claim_of(shape const &Rubber, std::vector<glm::vec4> const &Places, std::vector<glm::vec3> const &Normals)
{
	claim result;
	if (false == Rubber.valid)
		return result;
	for (std::size_t texel = 0; (texel < Places.size()) && (texel < Normals.size()); ++texel)
	{
		if (Places[texel].w < 1.f)
			continue;
		glm::dvec3 const point{Places[texel]};
		if ((false == facing(Rubber, glm::dvec3{Normals[texel]})) || (mask(Rubber, point, Rubber.axis) <= 0.0))
			continue;
		auto const away{from_sweep(Rubber, point)};
		if ((false == result.any) || (std::abs(away) < std::abs(result.nearest)))
			result.nearest = away;
		result.any = true;
	}
	return result;
}

inline bool claims(claim const &Claim, shape const &Rubber, glm::dvec3 const &Point, glm::dvec3 const &Normal)
{
	return Claim.any && facing(Rubber, Normal) && (std::abs(from_sweep(Rubber, Point) - Claim.nearest) <= claim_depth);
}

// the rubber of wiper Wiper of the vehicle, as its model has it at rest (not valid without one)
shape of(TDynamicObject const &Vehicle, int Wiper);

// the eye the masks of the rubbers of Vehicle are seen from: the place of the driver in its cab (TTrain::pMechOffset, model space;
// it moves only when the driver moves in the cab), false when the camera isn't in its cab
bool driver_eye(TDynamicObject const &Vehicle, glm::dvec3 &Eye);

// the rubbers of the wipers each channel of the masks follows (Channels, TDynamicObject::WiperMaskChannels()) put in the scene
// block for the glasses of the cab of Vehicle (gl::scene_ubs::wiper_rubber), none without the vehicle or the rubbers
void publish(gl::scene_ubs &Scene, TDynamicObject const *Vehicle, std::array<int, 4> const &Channels);

// the masks of the wipers of the glasses of the cab of the train worked out from the rubbers, seen from the place of the driver in
// the cab: once when the cab is taken, again when the driver moves in it (the keys moving the camera in the cab), into textures of
// their own which the materials of the glasses read in place of their textures of the mask (wipermask) while the cab is the
// train's. for every material of the cab with a mask of the wipers (the rain, the insects, the snow) whose channels which follow
// a wiper all have the rubber of its blade; the others keep their textures. worked out on a thread of its own, so moving in the
// cab doesn't stop the frames
class masks
{
  public:
	// the materials of the manager of the renderer
	using material_access = std::function<opengl_material *(std::size_t)>;
	static constexpr int size{1024}; // the texels of a mask across and down

	masks() = default;
	~masks();
	masks(masks const &) = delete;
	masks &operator=(masks const &) = delete;

	void set_host(material_access Host)
	{
		m_material = std::move(Host);
	}
	// once a frame, before the passes: Vehicle the vehicle of the train whose cab is seen from inside (null: none). The masks of
	// the last cabs seen (kept) stay worked out while the cab isn't seen (the outside view): back in the same cab of the same
	// vehicle the mask is there at once, worked out again only when the driver moved in the cab or the wipers changed
	void update(TDynamicObject const *Vehicle);
	// the textures of the masks given back to the materials, the glasses forgotten
	void release();

	static constexpr std::size_t kept{2}; // the cabs whose masks are kept (both cabs of a vehicle)

  private:
	struct glass
	{
		std::size_t material{0}; // the material of the glass as the cab has it now
		TSubModel const *submodel{nullptr}; // a piece of the glass, for the material it has (a fresh copy after the weather changed)
		std::size_t unit{0}; // the unit of the texture of the mask
		std::size_t original{0}; // the texture of the mask of the material
		std::size_t texture{0}; // the mask worked out
		std::vector<glm::vec4> places; // where each texel of the mask lies in the model (w 1 on the glass)
		std::vector<glm::vec3> normals; // the unit normal of the glass at each texel
	};
	struct work
	{
		std::vector<std::vector<std::uint8_t>> pixels; // the masks of the glasses, RGBA, the bottom row first
	};
	// the masks of one cab of a vehicle
	struct cab
	{
		TDynamicObject const *vehicle{nullptr};
		void const *model{nullptr}; // the model of the cab
		std::vector<glass> glasses;
		std::array<shape, 4> rubbers{};
		std::array<int, 4> channels{-1, -1, -1, -1};
		glm::dvec3 eye{0.0};
		bool eyeseen{false};
		bool pending{false}; // the eye or the channels changed while a mask was being worked out
		bool ready{false}; // the textures of the masks hold a mask worked out
		bool shown{false}; // the textures of the masks are given to the materials of the glasses
		std::future<work> job;
	};

	void build(cab &Cab, TDynamicObject const &Vehicle);
	void start(cab &Cab, TDynamicObject const &Vehicle);
	// the textures of the masks of the cab given to the materials of its glasses (they follow the materials the cab has now)
	void show(cab &Cab);
	// the textures the materials had given back to them
	void hide(cab &Cab);
	// a mask finished: into the textures of the cab
	void collect(cab &Cab);
	void forget(cab &Cab);

	material_access m_material;
	std::vector<std::unique_ptr<cab>> m_cabs; // the kept cabs, the one seen last at the end
	cab *m_seen{nullptr}; // the cab seen from inside now
};

} // namespace gfx::wiper_rubber
