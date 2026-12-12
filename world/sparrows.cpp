/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/sparrows.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include "world/animals.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "world/Track.h"
#include "world/worldgeometry.h"

namespace
{

// the wings of a sparrow (made by wrobel_vat.py): two clips of 33 frames at 60 a second, 0.55 s each. 0 the bounding flight (5
// beats and the wings folded, the bird rising and falling in it), 1 the beats without a break. both start with the wings up
constexpr animals::Clip Flight{"animals/wrobel_lot", 60.0, 33.0, 2};
constexpr int Bounding{0};
constexpr int Beating{1};
// the leader of a flock: its speed (out of the grass, across the track), a sudden turn every so many seconds by so many degrees, how
// fast it turns
constexpr double Flushspeed{8.0};
constexpr double Crossspeed{6.0};
constexpr double Turnevery0{1.2};
constexpr double Turnevery1{2.4};
constexpr double Turnangle0{45.0};
constexpr double Turnangle1{120.0};
constexpr double Turnrate{260.0};
// the height it flies at over the ground, metres; across the track higher, over the rails
constexpr double Altitude0{2.5};
constexpr double Altitude1{6.0};
constexpr double Crossaltitude0{5.0};
constexpr double Crossaltitude1{9.0};
// across the track it zigzags: a turn every Zigzag0-Zigzag1 seconds, to at most Zigzagangle degrees off the way across
constexpr double Zigzag0{0.5};
constexpr double Zigzag1{1.0};
constexpr double Zigzagangle{50.0};
// the take-off: up to the height steeply, the leader turning every Takeoffturn0-Takeoffturn1 seconds by up to Takeoffangle
constexpr double Takeoffclimb{4.0};
constexpr double Takeoffturn0{0.35};
constexpr double Takeoffturn1{0.7};
constexpr double Takeoffangle{70.0};
// the birds: follow the leader up to Delay late, keep Spacing apart, the speeds and the sharpest turn they fly
constexpr double Delay{0.35};
constexpr double Spacing{0.7};
constexpr double Speedmin{4.0};
constexpr double Speedmax{12.0};
constexpr double Accelerationmax{45.0};
// the place in a flock: this far from the leader across and along, this far up and down, metres
constexpr double Spread{3.0};
constexpr double Spreadup{0.8};
// each bird darts about on its own: a pull of Jitter m/s^2 (Takeoffjitter in the take-off) in a way of its own, every
// Jitterevery0-Jitterevery1 seconds another; and weaves Wobble metres about its place
constexpr double Jitter{14.0};
constexpr double Takeoffjitter{26.0};
constexpr double Jitterevery0{0.15};
constexpr double Jitterevery1{0.35};
constexpr double Wobble{1.4};
// the take-off this long, the beats without a break in it, and in a turn sharper than this (m/s^2)
constexpr double Takeofftime{2.0};
constexpr double Sharpturn{15.0};
// banking: this many degrees for a m/s^2 of the turn, at most Maxroll
constexpr double Rollrate{1.6};
constexpr double Maxroll{50.0};
// a flock keeps this far from the track to its own side, metres
constexpr double Keepaway{12.0};
// the grass a flock is flushed from: this far ahead of the train (by its speed, Flushtime seconds of it), at these distances
// from the axis of the track, metres
constexpr double Flushtime{2.5};
constexpr double Flushnear{25.0};
constexpr double Flushfar{120.0};
constexpr double Flushstep{12.0};
constexpr std::array<double, 5> Flushaside{4.0, 6.0, 8.0, 11.0, 14.0};
// a crossing flock starts this far from the axis of the track, metres, and crosses it Crossahead0-Crossahead1 metres ahead of the
// front of the train, seen from the cab
constexpr double Crossaside{35.0};
constexpr double Crossahead0{60.0};
constexpr double Crossahead1{150.0};
// where there's no plain path ahead, the next crossing is looked for this much farther, metres
constexpr double Retrydistance{200.0};
// a flock goes when the train is past it (came this close and is this much farther now), when it flew this far, or this old
constexpr double Passedclose{200.0};
constexpr double Passedmargin{150.0};
constexpr double Farthest{900.0};
constexpr double Oldest{45.0};
// the steps of the flight, seconds
constexpr double Stepmax{1.0 / 60.0};
// the sun this far below the horizon is the night, degrees; a rain heavier than this (the overcast past 1) keeps them in
constexpr double Night{-4.0};
constexpr double Heavyrain{1.5};

double degrees(double const Radians)
{
	return Radians * 180.0 / std::numbers::pi;
}

double radians(double const Degrees)
{
	return Degrees * std::numbers::pi / 180.0;
}

// the level vector Vector turned by Angle degrees about the vertical
glm::dvec3 turned(glm::dvec3 const &Vector, double const Angle)
{
	auto const c{std::cos(radians(Angle))};
	auto const s{std::sin(radians(Angle))};
	return {Vector.x * c - Vector.z * s, 0.0, Vector.x * s + Vector.z * c};
}

glm::dvec3 level(glm::dvec3 const &Vector)
{
	glm::dvec3 const flat{Vector.x, 0.0, Vector.z};
	auto const length{glm::length(flat)};
	return length > 1e-6 ? flat / length : glm::dvec3{1.0, 0.0, 0.0};
}

// the left of a level heading
glm::dvec3 leftOf(glm::dvec3 const &Heading)
{
	return {Heading.z, 0.0, -Heading.x};
}

// the sparrows fly: in the daytime, not in a heavy rain
bool flyingWeather()
{
	if (simulation::Environment.sun().getAngle() < Night)
	{
		return false;
	}
	return (Global.Weather != "rain:") || (Global.Overcast <= Heavyrain);
}

// birds in a flock: more of them in the winter
int flockSize()
{
	if (Global.Season == "winter:")
	{
		return static_cast<int>(LocalRandom(10.0, 18.99));
	}
	return static_cast<int>(LocalRandom(6.0, 12.99));
}

// the front end of the train the way it goes (the cab occupied when it stands): its track, the place on it and the way along it
struct TrainFront
{
	TTrack *track{nullptr};
	double offset{0.0};
	double direction{1.0};
};

TrainFront frontOf(TDynamicObject const &Vehicle)
{
	auto const *mover{Vehicle.physics};
	auto front{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		front = (mover->CabOccupied() >= 0);
	}
	auto const &axle{front ? Vehicle.Axle0 : Vehicle.Axle1};
	return {axle.GetTrack(), axle.GetTranslation(), front ? axle.GetDirection() : -axle.GetDirection()};
}

// the frame of the clip the bird plays now
double clipFrame(double const Frame, double const Time, double const Now)
{
	auto const frame{std::fmod(Frame + (Now - Time) * Flight.fps, Flight.frames)};
	return frame < 0.0 ? frame + Flight.frames : frame;
}

// the model of a bird moved to Position (in the world), turned by Turn and banked by Roll
void moveBird(TAnimModel &Model, glm::dvec3 const &Position, float const Turn, float const Roll)
{
	simulation::Region->erase(&Model);
	Model.location(Position);
	Model.Angles(glm::vec3{0.f, Turn, Roll});
	simulation::Region->insert(&Model);
}

// a grass beside the path ahead of the train to flush a flock from: its place on the ground, the place of the track beside it and
// the way across towards it; false where there's none
struct GrassPlace
{
	glm::dvec3 ground{0.0};
	glm::dvec3 track{0.0};
	glm::dvec3 across{1.0, 0.0, 0.0};
};

bool grassBeside(animals::Place const &Place, double const Side, GrassPlace &Found)
{
	glm::dvec3 const across{leftOf(Place.forward) * Side};
	for (auto const aside : Flushaside)
	{
		auto const point{Place.position + across * aside};
		auto const here{animals::GroundAt(point, Place.position.y + 3.0)};
		if (here.found && here.grass && (false == here.water) && (std::abs(here.height - Place.position.y) < 4.0))
		{
			Found = {glm::dvec3{point.x, here.height, point.z}, Place.position, across};
			return true;
		}
	}
	return false;
}

bool findGrass(TrainFront const &Front, double const Speed, GrassPlace &Found)
{
	auto const first{LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0};
	for (auto distance{std::clamp(Speed * Flushtime, Flushnear, Flushfar)}; distance <= Flushfar + Flushstep * 4.0; distance += Flushstep)
	{
		animals::Place place;
		if (false == animals::PathAhead(Front.track, Front.offset, Front.direction, distance, place))
		{
			return false;
		}
		if (grassBeside(place, first, Found) || grassBeside(place, -first, Found))
		{
			return true;
		}
	}
	return false;
}

} // namespace

simulation::SparrowFlocks simulation::Sparrows;

std::size_t simulation::SparrowFlocks::Count() const
{
	std::size_t count{0};
	for (auto const &group : m_flocks)
	{
		count += group.birds.size();
	}
	return count;
}

void simulation::SparrowFlocks::Clear()
{
	for (auto const &group : m_flocks)
	{
		for (auto const &member : group.birds)
		{
			animals::RemoveModel(member.model);
		}
	}
	m_flocks.clear();
	m_travelled = 0.0;
}

void simulation::SparrowFlocks::Update(double const Deltatime)
{
	if (m_region != simulation::Region)
	{
		// another scenery: the flocks went with the one they were put in
		m_flocks.clear();
		m_travelled = 0.0;
		m_region = simulation::Region;
	}
	auto const *vehicle{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	if ((false == Global.sparrows) || (vehicle == nullptr) || (simulation::Region == nullptr))
	{
		Clear();
		return;
	}
	if (false == m_preloaded)
	{
		Preload();
	}
	if (false == m_found)
	{
		return;
	}
	auto const *mover{vehicle->physics};
	auto const horn{(mover->WarningSignal() & 7) != 0};
	auto const weather{flyingWeather()};
	if (horn && (false == m_horn) && weather && (LocalRandom(0.0, 1.0) < Global.sparrows_flushchance) &&
	    std::ranges::none_of(m_flocks, [](Flock const &Group) { return Group.kind == FlockKind::flushed; }))
	{
		Flush(*vehicle);
	}
	m_horn = horn;
	m_travelled += std::abs(mover->V()) * Deltatime;
	if ((Global.sparrows_crossinterval > 0.0) && (m_travelled >= Global.sparrows_crossinterval))
	{
		m_travelled = 0.0;
		if (weather && (LocalRandom(0.0, 1.0) < Global.sparrows_crosschance) && (false == Cross(*vehicle)))
		{
			m_travelled = std::max(0.0, Global.sparrows_crossinterval - Retrydistance);
		}
	}
	auto const train{world_geometry::plan_point(vehicle->GetPosition())};
	auto const now{Timer::GetTime()};
	std::erase_if(m_flocks, [this, &train, Deltatime, now](Flock &Group) { return Tend(Group, train, Deltatime, now); });
}

void simulation::SparrowFlocks::Preload()
{
	m_preloaded = true;
	auto const name{std::string{Flight.model}};
	// without the model there are no sparrows, quietly
	m_found = (TModelsManager::GetModel(name + ".t3d", false, false) != nullptr);
	if (false == m_found)
	{
		WriteLog(std::format("Sparrows: no model of a sparrow ({}), no sparrows", name));
		return;
	}
	if (GfxRenderer != nullptr)
	{
		// the material of the model and its textures made now, kept when far away
		if (auto const material{GfxRenderer->Fetch_Material(name, true)}; material != null_handle)
		{
			for (auto const texture : GfxRenderer->Material(material)->GetAllTextures())
			{
				if (texture != null_handle)
				{
					GfxRenderer->Texture(texture).create(true);
				}
			}
		}
	}
	WriteLog("Sparrows: the model and the textures of a sparrow read");
}

bool simulation::SparrowFlocks::Flush(TDynamicObject const &Vehicle)
{
	GrassPlace grass;
	if (false == findGrass(frontOf(Vehicle), std::abs(Vehicle.physics->V()), grass))
	{
		WriteLog("Sparrows not flushed: no grass beside the track ahead");
		return false;
	}
	auto const now{Timer::GetTime()};
	Flock group;
	group.kind = FlockKind::flushed;
	group.origin = grass.track;
	group.across = grass.across;
	group.ground = grass.ground.y;
	group.born = now;
	group.leader = grass.ground;
	// up and away from the track, a little askew
	group.heading = turned(grass.across, LocalRandom(-35.0, 35.0));
	group.headingTarget = group.heading;
	group.altitude = LocalRandom(Altitude0 + 1.5, Altitude1 + 1.0);
	group.speed = Flushspeed;
	group.nextTurn = now + LocalRandom(Takeoffturn0, Takeoffturn1);
	group.leaderVelocity = group.heading * (group.speed * 0.4) + glm::dvec3{0.0, Takeoffclimb, 0.0};
	Populate(group, true, now);
	WriteLog(std::format("Sparrows flushed at {:.1f} {:.1f} {:.1f}, {} of them", grass.ground.x, grass.ground.y, grass.ground.z, group.birds.size()));
	m_flocks.emplace_back(std::move(group));
	return true;
}

bool simulation::SparrowFlocks::Cross(TDynamicObject const &Vehicle)
{
	auto const speed{std::abs(Vehicle.physics->V())};
	// over the track Crossahead0-Crossahead1 metres ahead of the train, which comes on in the time it flies there
	auto const distance{std::min(speed * Crossaside / Crossspeed + LocalRandom(Crossahead0, Crossahead1), 800.0)};
	auto const front{frontOf(Vehicle)};
	animals::Place place;
	if (false == animals::PathAhead(front.track, front.offset, front.direction, distance, place))
	{
		WriteLog("Sparrows not put: a switch, a crossing of roads or the end of the track ahead");
		return false;
	}
	auto const now{Timer::GetTime()};
	Flock group;
	group.kind = FlockKind::crossing;
	group.origin = place.position;
	group.across = leftOf(place.forward) * (LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0);
	// over the rails
	group.ground = place.position.y;
	group.born = now;
	group.altitude = LocalRandom(Crossaltitude0, Crossaltitude1);
	group.speed = Crossspeed;
	group.leader = place.position - group.across * Crossaside + glm::dvec3{0.0, group.altitude, 0.0};
	group.heading = turned(group.across, LocalRandom(-25.0, 25.0));
	group.headingTarget = group.heading;
	group.leaderVelocity = group.heading * group.speed;
	group.nextTurn = now + LocalRandom(Zigzag0, Zigzag1);
	Populate(group, false, now);
	WriteLog(std::format("Sparrows put across the track at {:.1f} {:.1f} {:.1f}, {} of them", place.position.x, place.position.y, place.position.z, group.birds.size()));
	m_flocks.emplace_back(std::move(group));
	return true;
}

void simulation::SparrowFlocks::Populate(Flock &Group, bool const Takeoff, double const Now) const
{
	auto const count{flockSize()};
	Group.history.push_back({Now, Group.leader, Group.leaderVelocity});
	for (int index = 0; index < count; ++index)
	{
		Bird member;
		member.offset = (index == 0) ? glm::dvec3{0.0} : glm::dvec3{LocalRandom(-Spread, Spread), LocalRandom(-Spreadup, Spreadup), LocalRandom(-Spread, Spread)};
		member.delay = (index == 0) ? 0.0 : LocalRandom(0.0, Delay);
		for (std::size_t axis = 0; axis < 3; ++axis)
		{
			member.wobbleRate[axis] = LocalRandom(0.3, 0.9);
			member.wobblePhase[axis] = LocalRandom(0.0, 2.0 * std::numbers::pi);
		}
		if (Takeoff)
		{
			// from the grass about the place, all at once
			member.position = Group.leader + glm::dvec3{LocalRandom(-3.0, 3.0), 0.1, LocalRandom(-3.0, 3.0)};
			member.velocity = Group.across * LocalRandom(0.5, 2.5) + glm::dvec3{LocalRandom(-1.5, 1.5), LocalRandom(2.0, 4.5), LocalRandom(-1.5, 1.5)};
			member.clip = Beating;
		}
		else
		{
			member.position = Group.leader + member.offset;
			member.velocity = Group.leaderVelocity;
			member.clip = Bounding;
		}
		member.frame = LocalRandom(0.0, Flight.frames);
		member.time = Now;
		member.model = animals::MakeModel(Flight, world_geometry::plan_world_point(member.position),
		                                  animals::VatTurn(level(member.velocity), Flight, member.clip, member.frame, member.time), 0.f, true);
		if (member.model != nullptr)
		{
			Group.birds.emplace_back(member);
		}
	}
}

bool simulation::SparrowFlocks::Tend(Flock &Group, glm::dvec3 const &Train, double const Deltatime, double const Now) const
{
	auto const distance{glm::length(Group.leader - Train)};
	Group.closest = std::min(Group.closest, distance);
	auto const age{Now - Group.born};
	if (Group.birds.empty() || ((Group.closest < Passedclose) && (distance > Group.closest + Passedmargin) && (age > 5.0)) || (distance > Farthest) || (age > Oldest))
	{
		for (auto const &member : Group.birds)
		{
			animals::RemoveModel(member.model);
		}
		return true;
	}
	// in steps of Stepmax seconds at most, the time of the frame shared out among them
	auto const steps{std::clamp(static_cast<int>(std::ceil(Deltatime / Stepmax)), 1, 10)};
	auto const step{Deltatime / static_cast<double>(steps)};
	for (int index = 0; index < steps; ++index)
	{
		Fly(Group, step, Now - Deltatime + step * static_cast<double>(index + 1));
	}
	Place(Group, Now);
	return false;
}

void simulation::SparrowFlocks::Fly(Flock &Group, double const Step, double const Now) const
{
	if ((Group.kind == FlockKind::crossing) && (false == Group.crossed) && (glm::dot(Group.leader - Group.origin, Group.across) > 15.0))
	{
		Group.crossed = true;
		Group.nextTurn = Now + LocalRandom(Turnevery0, Turnevery1);
	}
	if (Now >= Group.nextTurn)
	{
		Turn(Group, Now);
	}
	auto const angle{degrees(std::atan2(glm::dot(Group.headingTarget, leftOf(Group.heading)), glm::dot(Group.headingTarget, Group.heading)))};
	auto const most{Turnrate * Step};
	Group.heading = level(turned(Group.heading, -std::clamp(angle, -most, most)));
	auto velocity{Group.heading * Group.speed};
	auto const climb{((Group.kind == FlockKind::flushed) && (Now - Group.born < Takeofftime)) ? Takeoffclimb : 3.0};
	velocity.y = std::clamp((Group.ground + Group.altitude - Group.leader.y) * 1.2, -2.0, climb);
	Group.leaderVelocity = velocity;
	Group.leader += velocity * Step;
	Group.history.push_back({Now, Group.leader, Group.leaderVelocity});
	while ((Group.history.size() > 2) && (Group.history[1].time < Now - Delay - 0.05))
	{
		Group.history.pop_front();
	}
	for (auto &member : Group.birds)
	{
		Steer(Group, member, Step, Now);
	}
}

void simulation::SparrowFlocks::Turn(Flock &Group, double const Now)
{
	auto const side{LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0};
	glm::dvec3 target;
	if ((Group.kind == FlockKind::crossing) && (false == Group.crossed))
	{
		// across the track zigzagging, the way across kept
		Group.headingTarget = turned(Group.across, LocalRandom(-Zigzagangle, Zigzagangle));
		Group.nextTurn = Now + LocalRandom(Zigzag0, Zigzag1);
		return;
	}
	if ((Group.kind == FlockKind::flushed) && (Now - Group.born < Takeofftime))
	{
		// up from the grass this way and that
		target = turned(Group.heading, LocalRandom(0.0, Takeoffangle) * side);
		Group.nextTurn = Now + LocalRandom(Takeoffturn0, Takeoffturn1);
	}
	else
	{
		// a sudden turn, now and then
		target = turned(Group.heading, LocalRandom(Turnangle0, Turnangle1) * side);
		Group.nextTurn = Now + LocalRandom(Turnevery0, Turnevery1);
		Group.altitude = (Group.kind == FlockKind::crossing) ? LocalRandom(Crossaltitude0, Crossaltitude1) : LocalRandom(Altitude0, Altitude1);
	}
	if ((glm::dot(Group.leader - Group.origin, Group.across) < Keepaway) && (glm::dot(target, Group.across) < 0.0))
	{
		// not back to the track: the turn mirrored
		target -= Group.across * (2.0 * glm::dot(target, Group.across));
	}
	Group.headingTarget = level(target);
}

void simulation::SparrowFlocks::Steer(Flock &Group, Bird &Member, double const Step, double const Now) const
{
	// where the leader was Delay seconds ago
	auto const when{Now - Member.delay};
	auto const sample{std::ranges::find_if(Group.history, [when](Sample const &Moment) { return Moment.time >= when; })};
	auto const &lead{sample != Group.history.end() ? *sample : Group.history.back()};
	auto const t{Now - Group.born};
	glm::dvec3 const wobble{std::sin(Member.wobbleRate[0] * 2.0 * std::numbers::pi * t + Member.wobblePhase[0]),
	                        0.4 * std::sin(Member.wobbleRate[2] * 2.0 * std::numbers::pi * t + Member.wobblePhase[2]),
	                        std::sin(Member.wobbleRate[1] * 2.0 * std::numbers::pi * t + Member.wobblePhase[1])};
	auto const target{lead.position + Member.offset + wobble * Wobble};
	if (Now >= Member.nextJitter)
	{
		// darts off another way
		auto const takeoff{(Group.kind == FlockKind::flushed) && (t < Takeofftime)};
		auto const strength{takeoff ? Takeoffjitter : Jitter};
		// up rather than down in the take-off
		auto const up{takeoff ? LocalRandom(0.0, 0.9) : LocalRandom(-0.6, 0.6)};
		Member.jitter = level(glm::dvec3{LocalRandom(-1.0, 1.0), 0.0, LocalRandom(-1.0, 1.0)}) * strength + glm::dvec3{0.0, up * strength, 0.0};
		Member.nextJitter = Now + LocalRandom(Jitterevery0, Jitterevery1);
	}
	auto acceleration{(lead.velocity + (target - Member.position) * 1.8 - Member.velocity) * 6.0 + Member.jitter};
	for (auto const &other : Group.birds)
	{
		auto const apart{Member.position - other.position};
		if (auto const length{glm::length(apart)}; (&other != &Member) && (length > 1e-4) && (length < Spacing))
		{
			acceleration += apart / length * ((Spacing - length) * 25.0);
		}
	}
	if (auto const length{glm::length(acceleration)}; length > Accelerationmax)
	{
		acceleration *= Accelerationmax / length;
	}
	Member.lateral = glm::dot(acceleration, leftOf(level(Member.velocity)));
	Member.velocity += acceleration * Step;
	auto const speed{glm::length(Member.velocity)};
	if (speed > Speedmax)
	{
		Member.velocity *= Speedmax / speed;
	}
	else if ((speed > 1e-3) && (speed < Speedmin) && (t > Takeofftime * 0.5))
	{
		Member.velocity *= Speedmin / speed;
	}
	Member.position += Member.velocity * Step;
	// not into the ground it flies over
	Member.position.y = std::max(Member.position.y, Group.ground + 0.1);
}

void simulation::SparrowFlocks::Place(Flock &Group, double const Now) const
{
	auto const age{Now - Group.born};
	for (auto &member : Group.birds)
	{
		// the beats without a break in the take-off and in a sharp turn, the bounding flight otherwise; changed when the clip
		// played comes round to its start (both start with the wings up)
		auto const wanted{((age < Takeofftime) || (std::abs(member.lateral) > Sharpturn)) ? Beating : Bounding};
		if (auto const frame{clipFrame(member.frame, member.time, Now)}; (wanted != member.clip) && ((frame < 1.0) || (frame > Flight.frames - 1.0)))
		{
			member.clip = wanted;
			member.frame = 0.02; // a little after the start, never the end of the clip before
			member.time = Now;
		}
		auto const roll{std::clamp(member.lateral * Rollrate, -Maxroll, Maxroll)};
		member.roll = std::lerp(member.roll, roll, 0.2);
		auto const heading{level(member.velocity)};
		moveBird(*member.model, world_geometry::plan_world_point(member.position), animals::VatTurn(heading, Flight, member.clip, member.frame, member.time),
		          static_cast<float>(member.roll));
	}
}
