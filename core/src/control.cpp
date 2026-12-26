// From goals to a force and torque, once per tick.
//
// Everything is worked out as accelerations and only then turned into a force and torque, and
// every gain comes from what the thrusters can do along the direction in question, so a
// 1-tonne pod and a 100-km ship fly the same way at their own pace.
//
// Both halves use the same law. The speed at which to close in on the goal follows from the
// distance left and how hard the ship can brake, see approach(); the acceleration tracks that
// speed, with the slope of the curve fed forward. There is no integrator to wind up.
//
// Inside this file vectors are along body axes unless a name says otherwise.
#include <cmath>
#include <limits>

#include "attainable.h"
#include "jetselect/analysis.h"
#include "jetselect/step.h"
#include "jetselect/validate.h"
#include "layout.h"
#include "swivel.h"

namespace jetselect {
namespace detail {
namespace {

// Turning errors below about this many radians are taken out gently rather than at full
// authority, so that noise in the last digits of the state does not make the jets chatter.
constexpr double gentle_angle = 0.01;
// The slowest and fastest parts of the loop, in ticks. This leaves room for a state that is a
// tick or two old.
constexpr double approach_ticks = 10;
// How much faster the rate loop is than the approach it follows. On its own, for a goal that is
// only a rate or velocity, it has to be slower so as not to overshoot with an old state.
constexpr double rate_gain = 3;
constexpr double lone_rate_gain = 1.5;
// Engines that build up thrust slowly: allow this many times their build-up time.
constexpr double lag_allowance = 1.5;
// The same for nozzles that take time to swing round. Asking for less does not get them there
// any sooner, so the whole loop has to be slower.
constexpr double swing_allowance = 0.75;
// On/off thrusters change the speed in steps, and so do those with a minimum thrust. An error of
// less than this share of a step is best left alone: a pulse would only turn it into one the other
// way.
constexpr double worth_a_pulse = 0.55;
// Unless gentler thrusters can take out a whole step within this many ticks.
constexpr double gentle_ticks = 1000;

// A ship that takes more turns than this to stop spinning is tumbling. Stopping comes first then.
constexpr double tumbling_turns = 1;

struct Craft {
    // With the movable thrusters free to point anywhere they can, as in make_swivel_layout().
    Layout layout{};
    // What turning alone may count on. Swinging a big engine round for a bit of torque only pays
    // if the ship is much better at turning that way.
    Layout turning{};
    double dt = 0;
    double margin = 1;
    double mass = 0;
    Mat3 inertia{};
    Mat3 inverse_inertia{};
    std::array<double, max_thrusters> build_up{};    // s, from off to full thrust
    std::array<double, max_thrusters> swing_rate{};  // rad/s, of the nozzle; infinity if fixed
    std::array<Vec3, max_thrusters> nominal{};       // direction, unit
    std::array<Vec3, max_thrusters> pointing{};      // where the nozzle points now, unit
    std::array<double, max_thrusters> range{};       // rad, furthest it goes from nominal
    // The least that each thruster can do for a tick, as a share of its most: all of it if it is
    // an on/off thruster, or down to its minimum.
    std::array<double, max_thrusters> least{};
    bool any_pulses = false;
    bool any_minimum = false;
    // rad. How far off its heading the ship may rest, if that is less than the tolerance asked for.
    // Thrusters that cannot run gently leave it a little off.
    double straight = infinity;
    Quat to_body{};
    Vec3 rate{};
    Vec3 center{};      // of mass, reference frame
    Vec3 velocity{};    // of the centre of mass, reference frame
    Vec3 gyroscopic{};  // torque that keeps the turn rate steady
    // Set once a torque turns out to be impossible; see limit_to_reach().
    bool limited = false;
    Rest force_with_torque = Rest::Zero;
    Reach reach{};

    Vec3 body(Vec3 reference) const { return rotate(to_body, reference); }
};

Mat3 inverse_of(const Mat3& a) {
    // Divide by the size first; the determinant of a big ship's inertia is astronomical.
    double size = 0;
    for (const double entry : a.m) size = larger(size, std::abs(entry));
    Mat3 b = a;
    for (double& entry : b.m) entry /= size;
    const Vec3 r0{b.m[0], b.m[1], b.m[2]}, r1{b.m[3], b.m[4], b.m[5]}, r2{b.m[6], b.m[7], b.m[8]};
    const Vec3 c0 = cross(r1, r2), c1 = cross(r2, r0), c2 = cross(r0, r1);
    const double scale = 1 / (dot(r0, c0) * size);
    return {{c0.x * scale, c1.x * scale, c2.x * scale, c0.y * scale, c1.y * scale, c2.y * scale,
             c0.z * scale, c1.z * scale, c2.z * scale}};
}

Vec3 turned(Vec3 rotation, Vec3 v) { return rotate(Quat::from_rotation_vector(rotation), v); }

// `v`, but no longer than `most`.
Vec3 no_longer_than(Vec3 v, double most) {
    const double size = length(v);
    return size > most ? v * (most / size) : v;
}

double angle_from_to(Vec3 a, Vec3 b) { return std::atan2(length(cross(a, b)), dot(a, b)); }

Vec3 rotation_between(Vec3 a, Vec3 b) {
    const Vec3 across = cross(a, b);
    return normalized(across == Vec3{} ? square_to(a) : across) * angle_from_to(a, b);
}

// Two rotations made into one, the shorter way round.
Vec3 one_after_other(Vec3 first, Vec3 second) {
    const Quat q = Quat::from_rotation_vector(second) * Quat::from_rotation_vector(first);
    const Vec3 v = Vec3{q.x, q.y, q.z} * (q.w < 0 ? -1 : 1);
    return normalized(v) * (2 * std::atan2(length(v), std::abs(q.w)));
}

// ---- Closing in on a goal, along a line ----------------------------------------------

// Fastest settling time of the loop, s, and how long the thrusters take to go from nothing to
// all that is available.
struct Response {
    double settling = 0;
    double build_up = 0;
};

// The speed from which `distance` is just enough to stop, if braking builds up over
// `reaction` seconds: distance = speed^2 / (2 brake) + speed * reaction. Close to the goal
// this is distance / reaction, so the ship settles instead of stopping dead.
struct Approach {
    double speed = 0;
    double slope = 0;     // how fast `speed` changes with distance
    double reaction = 0;  // s
};

// `wait` is time that has to pass before braking can start.
Approach approach(double distance, double brake, const Response& response, double wait = 0) {
    // Where thrust builds up slowly, take the full build-up time into account from afar. Close
    // by less thrust is needed, which is there sooner: the time over which thrust can be
    // built up steadily and cover the distance goes with its cube root.
    Approach a;
    a.reaction = response.settling;
    double growth = 0;
    const double longest = lag_allowance * response.build_up;
    if (longest > response.settling && brake > 0) {
        const double enough = std::cbrt(distance * response.build_up / brake);
        if (enough < longest) growth = 1.0 / 3;
        a.reaction = smaller(enough, longest);
        if (a.reaction < response.settling) {
            a.reaction = response.settling;
            growth = 0;
        }
    }
    if (!(brake > 0) || !(distance > 0)) return a;
    const double delay = a.reaction + wait;
    const double root = std::sqrt(delay * delay + 2 * distance / brake);
    a.speed = 2 * distance / (root + delay);
    a.slope = (1 - growth * a.speed * a.reaction / distance) / root;
    return a;
}

// The acceleration with which to take out a speed error: proportional to it, but where thrust
// changes slowly never more than can be wound down again by the time the error is gone.
double correction(double error, double authority, const Response& response, double reaction) {
    const double pace = reaction / rate_gain;
    double extra = 0;
    if (response.build_up > pace && authority > 0) {
        extra = 2 * std::abs(error) * response.build_up / (0.5 * authority);
    }
    return 2 * error / (std::sqrt(pace * pace + extra) + pace);
}

// What a trip takes besides pushing: time to turn round between speeding up and slowing down, and
// the approach() at the end, which gets gentler with this settling time until the ship is down to
// the speed at which it counts as stopped.
struct Ending {
    double turning = 0;   // s
    double settling = 0;  // s
    double stopped = 0;   // m/s
};

// Fastest time to cover `distance` and stop, starting at `speed` towards the goal.
double travel_time(double distance, double speed, double push, double brake, double top_speed,
                   const Ending& ending = {}) {
    if (!(push > 0) || !(brake > 0)) return distance > 0 || speed != 0 ? infinity : 0;
    double time = 0;
    if (speed < 0) {
        time = -speed / push;
        distance += speed * speed / (2 * push);
        speed = 0;
    }
    const double stopping = speed * ending.turning + speed * speed / (2 * brake);
    if (stopping > distance) {  // or it is behind already
        // It shoots past and has to come back, with the two roles exchanged.
        time += ending.turning + speed / brake;
        distance = stopping - distance;
        speed = 0;
        const double other = push;
        push = brake;
        brake = other;
    }
    // The speed to go up to: there has to be room left to turn, settle and stop.
    const double each_way = 0.5 / push + 0.5 / brake;
    const double coasting = ending.turning + ending.settling;
    const double room = distance + speed * speed / (2 * push);
    if (!(room > 0)) return time;
    double peak =
        2 * room / (coasting + std::sqrt(coasting * coasting + 4 * each_way * room));
    if (!(peak <= top_speed)) {
        peak = top_speed;
        const double covered = std::abs(peak * peak - speed * speed) / (2 * push) +
                               peak * peak / (2 * brake) + peak * coasting;
        time += larger(0, distance - covered) / peak;
    }
    if (ending.settling > 0 && peak > ending.stopped) {
        time += ending.settling * std::log(peak / ending.stopped);
    }
    return time + std::abs(peak - speed) / push + ending.turning + peak / brake;
}

// The same for a turn, where any speed `across` the way to the goal has to stop as well and be made
// up for. Both go on at once, but share the torque.
double turn_time(double angle, double closing, double across, double push, double brake,
                 double top_speed, const Ending& ending = {}) {
    const double turning = travel_time(angle, closing, push, brake, top_speed, ending);
    if (!(across > 0)) return turning;
    const double stopping = across / brake;
    return std::hypot(turning, stopping + travel_time(0.5 * across * stopping, 0, push, brake,
                                                      top_speed, ending));
}

// ---- What the thrusters can do ---------------------------------------------------------

// What thrusters that cannot run gently do in one tick at their lowest thrust.
struct Pulse {
    double size = 0;   // change of speed
    double share = 0;  // of what they do at full thrust: 1 for on/off thrusters
};

struct Push {
    double scale = 0;     // times the direction asked about
    double build_up = 0;  // s, until it is there in full
    double swing = 0;     // s, until the nozzles point the right way, coming from the wrong one
    double ready = 0;     // s, the same from where they are now
    double unready = 0;   // s, the same from the far end of their range
    Pulse pulse{};        // the smallest that pays; see smallest_pulse()
};

// attainable_scale(), but a thruster that would have to run below its minimum does not count: it
// would stay off. Unless there is no other way, and then it has to go on and off.
double usable_scale(const Craft& craft, const Layout& layout, const Wrench& committed,
                    const Wrench& direction, Rest rest = Rest::Zero, Caps* use = nullptr) {
    if (!craft.any_minimum) return attainable_scale(layout, committed, direction, rest, use);
    Caps share{};
    double scale = attainable_scale(layout, committed, direction, rest, &share);
    Layout usable = layout;
    const Vec6 way = layout.to_scaled(direction);
    for (int round = 0; round < 4 && scale > 0; ++round) {
        bool any = false;
        double total = 0, dropped = 0;  // along the direction
        for (std::size_t i = 0; i < layout.count; i += layout.ways[i]) {
            double all = 0, part = 0;
            for (std::size_t k = i; k < i + layout.ways[i]; ++k) {
                all += share[k];
                part += share[k] * layout.cap[k] * dot6(way, layout.column[k]);
            }
            total += part;
            const double least = craft.least[layout.thruster[i]];
            if (layout.stuck[i] || least >= 1 || !(all > 0) || all > (1 - 1e-6) * least) continue;
            any = true;
            dropped += part;
            for (std::size_t k = i; k < i + layout.ways[i]; ++k) usable.cap[k] = 0;
        }
        if (!any) break;
        Caps other{};
        const double without = attainable_scale(usable, committed, direction, rest, &other);
        // Some only cancel a small side effect of the others. If it takes much more than they
        // give to do without them, it is better to put up with that.
        const double left = total > 0 ? clamp_to(1 - dropped / total, 0, 1) : 1;
        if (!(without > 0.5 * left * scale) || !(without > 0)) break;
        scale = without;
        share = other;
    }
    if (use) *use = share;
    return scale;
}

// How large an error of the speed along `direction` has to be so that one tick at the lowest thrust
// takes out twice as much of it as it adds elsewhere. Without thrusters that cannot run gently, or
// if gentler ones can do without them, zero. `scale` and `use` are what usable_scale() says.
//
// Jets come in pairs, or the one would undo with a torque what it does with its force, so this
// looks for the best pair. A pair may push at an angle to the way; that takes a larger error.
Pulse smallest_pulse(const Craft& craft, Layout layout, const Wrench& committed,
                     const Wrench& direction, Rest rest, double scale, Caps use) {
    if (!craft.any_pulses) return {};
    const bool turning = direction.force == Vec3{};
    const Vec3 way = normalized(turning ? craft.inverse_inertia * direction.torque
                                        : direction.force);
    struct Kick {
        Vec3 change{};  // of speed
        Vec3 stray{};   // force along with a torque, or the other way round
        double force = 0;
        double along = 0;  // the way
        double part = 0;   // of what all of them do that way
    };
    Pulse pulse;
    while (true) {
        constexpr std::size_t enough = 32;
        std::array<Kick, enough> kicks{};
        std::size_t count = 0;
        double largest = 0, pulsed = 0, steady = 0, sum = 0, share_of_most = 0;
        bool any_on_off = false;
        for (std::size_t i = 0; i < layout.count; i += layout.ways[i]) {
            Vec6 net{};
            double share = 0;
            for (std::size_t k = i; k < i + layout.ways[i]; ++k) {
                share += use[k];
                for (std::size_t r = 0; r < 6; ++r) net[r] += use[k] * layout.column[k][r];
            }
            if (layout.stuck[i] || !(share > 0) || !(layout.cap[i] > 0)) continue;
            const double least = craft.least[layout.thruster[i]];
            const double unit = layout.force_scale * layout.cap[i] / share;
            const Vec3 force = Vec3{net[0], net[1], net[2]} * unit;
            const Vec3 torque = Vec3{net[3], net[4], net[5]} * (unit * layout.length_scale);
            Kick p{.change = turning ? craft.inverse_inertia * torque : force * (1 / craft.mass),
                   .stray = turning ? force : torque * (1 / layout.length_scale),
                   .force = length(force)};
            p.along = dot(p.change, way);
            if (!(p.along > 0)) continue;
            if (!(least > 0)) {
                steady += share * p.along;
                continue;
            }
            p.part = share * p.along;
            pulsed += p.part;
            share_of_most += p.part * least;
            sum += share * p.along * p.along * least;
            largest = larger(largest, least * layout.cap[i]);
            any_on_off = any_on_off || least >= 1;
            p.change = p.change * least;
            p.stray = p.stray * least;
            p.force *= least;
            p.along *= least;
            if (count < enough) kicks[count++] = p;
        }
        // Those that only steady the push of others, across the way, do not count.
        if (!(pulsed > 0.01 * steady)) return {};

        // Each with its best partner, counting for as much as it contributes.
        double total = 0, parts = 0;
        for (std::size_t i = 0; i < count; ++i) {
            const Kick& a = kicks[i];
            double best = infinity;
            for (std::size_t j = 0; j < count; ++j) {
                const Kick b = j == i ? Kick{} : kicks[j];
                if (length(a.stray + b.stray) > 0.3 * (a.force + b.force)) continue;
                const Vec3 change = a.change + b.change;
                best = smaller(best, dot(change, change) / (a.along + b.along));
            }
            if (!(best < infinity)) continue;
            total += a.part * best;
            parts += a.part;
        }
        double present = parts > 0 ? total / parts : 2 * sum / pulsed;  // or it takes more of them
        present = smaller(present, scale) * craft.dt;
        if (pulse.size > 0 && present >= pulse.size) return pulse;
        pulse = {.size = present, .share = share_of_most / pulsed};

        // Thrusters that are gentler can put it right too, if they are not far too weak. If any of
        // them are on/off, however, the rest of those fire along with them.
        for (std::size_t i = 0; i < layout.count; ++i) {
            const double least = craft.least[layout.thruster[i]];
            const bool coarse = any_on_off ? least >= 1 : least * layout.cap[i] > 0.5 * largest;
            if (coarse && !layout.stuck[i]) layout.cap[i] = 0;
        }
        scale = usable_scale(craft, layout, committed, direction, rest, &use);
        if (!(scale * gentle_ticks * craft.dt > pulse.size)) return pulse;
    }
}

Push push_along(const Craft& craft, const Wrench& committed, const Wrench& direction) {
    const bool turning = direction.force == Vec3{};
    const Layout& layout = turning ? craft.turning : craft.layout;
    const Rest rest = turning ? craft.force_with_torque : Rest::Zero;
    Caps use{};
    Push push;
    push.scale = usable_scale(craft, layout, committed, direction, rest, &use);
    if (!(push.scale > 0)) return push;
    // Each thruster counts for as much as it contributes.
    const Vec6 way = layout.to_scaled(direction);
    double total = 0, weighted = 0, swinging = 0, ready = 0, unready = 0;
    for (std::size_t i = 0; i < layout.count;) {
        // The columns of one thruster together.
        const std::size_t end = i + layout.ways[i], thruster = layout.thruster[i];
        double part = 0;
        Vec3 net{};
        for (; i < end; ++i) {
            const Vec6& column = layout.column[i];
            part += use[i] * layout.cap[i] * dot6(way, column);
            net = net + Vec3{column[0], column[1], column[2]} * (use[i] * layout.cap[i]);
        }
        const double worth = std::abs(part);
        total += worth;
        weighted += worth * craft.build_up[thruster];
        if (craft.swing_rate[thruster] < infinity && worth > 0) {
            const double lean = angle_from_to(craft.nominal[thruster], net);
            const double share = worth / craft.swing_rate[thruster];
            swinging += share * 2 * lean;
            ready += share * angle_from_to(craft.pointing[thruster], net);
            unready += share * (lean + craft.range[thruster]);
        }
    }
    if (total > 0) {
        push.build_up = weighted / total;
        push.swing = swinging / total;
        push.ready = ready / total;
        push.unready = unready / total;
    }
    push.pulse = smallest_pulse(craft, layout, committed, direction, rest, push.scale, use);
    return push;
}

// Called when the ship turns out not to be able to make some torque: finds out which it can
// make, and whether that takes a push along with it.
void limit_to_reach(Craft& craft) {
    if (craft.limited) return;
    craft.limited = true;
    craft.reach = torque_reach(craft.turning, Rest::Zero);
    if (craft.reach.rank == 3) return;
    craft.turning = craft.layout;
    craft.reach = torque_reach(craft.turning, Rest::Zero);
    const Reach pushed = torque_reach(craft.turning, Rest::Free);
    if (pushed.rank > craft.reach.rank) {
        craft.reach = pushed;
        craft.force_with_torque = Rest::Free;
    }
}

// With thrusters that cannot run gently: whether to do nothing about it for now, because the speed
// is wrong by less than a pulse, and the acceleration that would be needed anyway is too little for
// them to deliver without a break. On/off ones add up what they are asked for by themselves, so for
// them that means a negligible one. Well within the tolerance the ship may drift from one end to
// the other before it takes another pulse to turn back. But it has to before it drifts out.
enum class Drifting { No, AtRest, Out };
bool leave_it(const Craft& craft, const Pulse& pulse, Vec3 speed_error, Vec3 steady,
              Drifting drifting) {
    const double ticks = pulse.share < 1 ? 1 : approach_ticks;
    return pulse.size > 0 && drifting != Drifting::Out &&
           length(speed_error) <= (drifting == Drifting::AtRest ? 1 : worth_a_pulse) * pulse.size &&
           length(steady) * ticks * craft.dt <= (pulse.share < 1 ? 1 : worth_a_pulse) * pulse.size;
}

// With such thrusters the ship is left alone in the middle of the tolerance. The gentler they are,
// the less room that takes.
double resting_zone(const Push& a, const Push& b, double tolerance) {
    return 0.5 * tolerance * larger(a.pulse.share, b.pulse.share);
}

Drifting how_it_drifts(double distance, double closing, double rest, double tolerance) {
    if (distance <= rest) return Drifting::AtRest;
    return closing < 0 && distance > 0.75 * tolerance ? Drifting::Out : Drifting::No;
}

// Close to the goal and moving in already, up to a pulse too fast is good enough. Braking would
// only leave the ship at the edge of the tolerance.
bool just_drift_in(double wanted, double closing, const Pulse& pulse) {
    return closing > wanted && closing <= wanted + pulse.size;
}

// Leaves out of an angular acceleration, rate or rotation what no torque can bring about.
Vec3 within_reach(const Craft& craft, Vec3 v) {
    if (!craft.limited) return v;
    return craft.inverse_inertia * (craft.reach.keep * (craft.inertia * v));
}

// The share of the torque that keeping up a spin always leaves for changing it.
constexpr double least_left = 0.8;

// Angular acceleration available about a unit axis, one way and the other.
struct TurnGrip {
    Push speed_up{};
    Push slow_down{};
};

TurnGrip grip_about(const Craft& craft, Vec3 axis, bool spinning = true) {
    const Wrench steady{.force = {}, .torque = spinning ? craft.gyroscopic : Vec3{}};
    const Vec3 momentum = craft.inertia * axis;
    TurnGrip grip{push_along(craft, steady, {.force = {}, .torque = momentum}),
                  push_along(craft, steady, {.force = {}, .torque = -momentum})};
    const double least = smaller(grip.speed_up.scale, grip.slow_down.scale);
    if (spinning && length(craft.gyroscopic) > 1e-3 * least * length(momentum)) {
        // In a fast tumble keeping the spin steady would take most of the torque, or more than
        // there is. Then it does not get all that, see torque_to_keep_steady().
        TurnGrip free = grip_about(craft, axis, false);
        free.speed_up.scale *= least_left;
        free.slow_down.scale *= least_left;
        if (grip.speed_up.scale < free.speed_up.scale) grip.speed_up = free.speed_up;
        if (grip.slow_down.scale < free.slow_down.scale) grip.slow_down = free.slow_down;
    }
    grip.speed_up.scale = larger(0, grip.speed_up.scale);
    grip.slow_down.scale = larger(0, grip.slow_down.scale);
    return grip;
}

// The part of the torque that keeps the turn rate steady that can be had while leaving most of what
// there is along `more`. The rest is not needed to stop a tumble: it does not change the energy,
// only the axis.
Vec3 torque_to_keep_steady(const Craft& craft, Vec3 steady, Vec3 more) {
    if (steady == Vec3{} || more == Vec3{}) return steady;
    const auto scale = [&](Vec3 base, Vec3 direction) {
        return usable_scale(craft, craft.turning, {.force = {}, .torque = base},
                            {.force = {}, .torque = direction}, craft.force_with_torque);
    };
    const double left = scale(steady, more);
    if (left >= 1) return steady;
    const double free = scale({}, more);
    if (!(free > 0) || left >= least_left * free) return steady;
    // What is possible is convex, so in between there is at least this much in proportion.
    if (left > 0) return steady * ((1 - least_left) * free / (free - left));
    return steady * ((1 - least_left) * clamp_to(scale({}, steady), 0, 1));
}

// The same for braking all the way to rest. What the spin adds to the torque needed fades as the
// ship slows down. In between there is always at least the lesser of the two.
TurnGrip grip_to_rest(const Craft& craft, Vec3 axis) {
    TurnGrip grip = grip_about(craft, axis);
    if (length(craft.gyroscopic) > 1e-3 * grip.slow_down.scale * length(craft.inertia * axis)) {
        const Push at_rest = grip_about(craft, axis, false).slow_down;
        if (at_rest.scale < grip.slow_down.scale) grip.slow_down = at_rest;
    }
    return grip;
}

// The fastest turn about a unit axis that leaves half of the torque for speeding up and slowing
// down. A ship that is not symmetric about the axis needs torque just to keep turning about it,
// more so the faster it goes.
double spin_limit(const Craft& craft, Vec3 axis, double share) {
    const Vec3 momentum = craft.inertia * axis;
    const Vec3 needed = cross(axis, momentum);
    if (!(length(needed) > 1e-6 * length(momentum))) return infinity;
    const double most = attainable_scale(craft.turning, {}, {.force = {}, .torque = needed},
                                         craft.force_with_torque);
    // If there is none of it at all, going slowly does not help either.
    return most > 0 ? std::sqrt(0.5 * share * most) : infinity;
}

Response turning_response(const Craft& craft, const Push& push, double authority) {
    double settling = approach_ticks * craft.dt;
    if (authority > 0) settling = larger(settling, std::sqrt(gentle_angle / authority));
    settling = larger(settling, swing_allowance * push.swing);
    return {.settling = settling, .build_up = push.build_up};
}

// ---- Rotation ----------------------------------------------------------------------------

struct Turn {
    Vec3 axis{};          // unit, or zero if there is nothing to turn
    double angle = 0;     // rad, the way the ship will go, up to 360 degrees
    double shortest = 0;  // rad, the shorter way
    Vec3 all{};           // the same as a rotation vector, that does end at the goal; see end_at()
};

// A turn about an axis that suits the ship better than the shortest arc ends a few degrees beside
// the goal. The ship corrects that on the way. What will be where in the end depends on it, on a
// hull of kilometres by kilometres.
void end_at(Vec3 from, Vec3 to, Turn& turn) {
    turn.all = turn.axis * turn.angle;
    const Vec3 miss = rotation_between(turned(turn.all, from), to);
    if (length(miss) > 1e-9) turn.all = one_after_other(turn.all, miss);
}

// Seconds, roughly, to turn from rest to rest.
double turning_time(const Craft& craft, Vec3 axis, double angle) {
    const TurnGrip grip = grip_about(craft, axis, false);
    return travel_time(angle, 0, grip.speed_up.scale, grip.slow_down.scale,
                       spin_limit(craft, axis, 1));
}

// Which axis to turn about to swing a direction (nearly) right round. Any axis square to it will
// do. The one of the shortest arc, if there is one, is best unless another is a lot faster.
Vec3 flip_axis(const Craft& craft, Vec3 direction, Vec3 shortest, Vec3 remembered) {
    const bool any = shortest == Vec3{};
    double best_time = any ? infinity : 0.8 * turning_time(craft, shortest, pi);
    const Vec3 across = remembered - dot(remembered, direction) * direction;
    if (length(across) > 0.5) {
        const Vec3 kept = normalized(across);
        if (any || turning_time(craft, kept, pi) < best_time) return kept;
    }
    // Always try the same few, so that a turn that is only planned yet will be the one made.
    const Vec3 first = square_to(direction), other = cross(direction, first);
    Vec3 best = any ? first : shortest;
    for (int i = 0; i < 4; ++i) {
        const double angle = i * pi / 4;
        const Vec3 axis = first * std::cos(angle) + other * std::sin(angle);
        const double time = turning_time(craft, axis, pi);
        if (time < best_time * (1 - 1e-6)) {
            best = axis;
            best_time = time;
        }
    }
    // Carry on the way it is turning already.
    return dot(craft.rate, best) < 0 ? -best : best;
}

// Close to 180 degrees either way round is about as good. Go on the way the ship is turning
// or has started, or it might dither for ever.
void choose_way_round(const Craft& craft, Vec3 rate, Vec3 remembered, Turn& turn) {
    turn.shortest = turn.angle;
    if (turn.angle < 0.7 * pi) return;
    const TurnGrip grip = grip_about(craft, turn.axis);
    const double speed = dot(rate, turn.axis);
    const double brake = speed > 0 ? grip.slow_down.scale : grip.speed_up.scale;
    double drift = brake > 0 ? 0.5 * speed * speed / brake : speed != 0 ? infinity : 0;
    drift = (speed > 0 ? 1 : -1) * smaller(drift, pi);
    const double started = dot(remembered, turn.axis);
    const double favour = started > 0.5 ? 0.2 : started < -0.5 ? -0.2 : 0;
    const double onward = turn.angle - drift;
    const double back = 2 * pi - turn.angle + drift;
    if (back < onward - favour) {
        turn.axis = -turn.axis;
        turn.angle = 2 * pi - turn.angle;
    }
}

Turn turn_to_orientation(const Craft& craft, const Attitude& goal, Vec3 remembered) {
    Quat q = craft.to_body * goal.target_orientation;
    if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
    const Vec3 v{q.x, q.y, q.z};
    Turn turn{.axis = normalized(v), .angle = 2 * std::atan2(length(v), q.w)};
    choose_way_round(craft, craft.rate - craft.body(goal.target_rate), remembered, turn);
    turn.all = turn.axis * turn.angle;
    return turn;
}

Turn turn_to_point(const Craft& craft, Vec3 body_axis, Vec3 toward, Vec3 remembered) {
    const Vec3 from = normalized(body_axis), to = normalized(craft.body(toward));
    Turn turn{.axis = normalized(cross(from, to)), .angle = angle_from_to(from, to)};
    if (turn.angle > 178_deg) {
        turn.axis = flip_axis(craft, from, {}, remembered);
        turn.shortest = turn.angle;
        end_at(from, to, turn);
        return turn;
    }
    if (turn.angle > 150_deg) {
        // The shortest arc is hardly shorter than the others, but may be a lot slower.
        const Vec3 axis = flip_axis(craft, from, turn.axis, remembered);
        turn.axis = dot(axis, turn.axis) < 0 ? -axis : axis;
    }
    choose_way_round(craft, craft.rate, remembered, turn);
    end_at(from, to, turn);
    return turn;
}

Turn turn_to_goal(const Craft& craft, const Attitude& goal, Vec3 remembered) {
    if (goal.mode == AttitudeMode::Orientation) return turn_to_orientation(craft, goal, remembered);
    if (goal.mode == AttitudeMode::Point) {
        return turn_to_point(craft, goal.body_axis, goal.toward, remembered);
    }
    return {};
}

// How fast the direction to point in is turning, from one tick to the next, smoothed over the
// time the loop takes to react. A change faster than the ship could follow is a new goal.
Vec3 aim_rate(const Craft& craft, Vec3 toward, double fastest, double settling,
              const Memory& before, Memory& memory) {
    memory.aim = normalized(toward);
    memory.aim_rate = {};
    if (before.aim == Vec3{}) return {};
    const Vec3 seen = cross(before.aim, memory.aim) * (1 / craft.dt);
    if (!(length(seen) <= fastest) || dot(before.aim, memory.aim) < 0) return {};
    const double weight = smaller(1, craft.dt / settling);
    memory.aim_rate = before.aim_rate + (seen - before.aim_rate) * weight;
    return craft.body(memory.aim_rate);
}

// Scales two demands until the thrusters can deliver them. The first goes first, and the
// second gets what is left; with `together` they shrink in step.
struct Demand {
    Vec3 first{};
    Vec3 second{};
    bool together = true;
};

// Thrusters with a minimum stay off if asked for much less than that. When it is worth firing them
// at all, this asks for the least they can do in a tick, together with the `steady` push that comes
// on top of the demand. On/off ones add up what they are asked for until it is worth a pulse, so
// they need no help.
void ask_for_a_pulse(const Craft& craft, const Pulse& pulse, Vec3 steady, Demand& demand) {
    const Vec3 change = demand.first + demand.second, all = steady + change;
    const double more = pulse.size / (length(all) * craft.dt);
    if (pulse.share >= 1 || !(more > 1 && more < infinity) || !(dot(all, change) > 0)) return;
    demand.first = demand.first * more;
    demand.second = demand.second * more + steady * (more - 1);
}

// Whether the ship is still busy with a turn, 1, or as good as at rest, 0. `excess` is the turn rate
// it is to lose. An outside push may keep it from ever taking up its attitude exactly, but not
// moving.
double busy_turning(const Craft& craft, Vec3 excess, double brake, const Pulse& pulse) {
    const double rest = larger(0.0002 * std::sqrt(brake), 2 * pulse.size);
    return rest > 0 ? clamp_to(length(within_reach(craft, excess)) / rest - 1, 0, 1) : 0;
}

struct AttitudePlan {
    Vec3 torque{};
    Vec3 acceleration{};  // what the ship will do
    Vec3 rotation{};      // still to come, as a rotation vector
    Vec3 target_rate{};
    Vec3 spin{};            // rad/s, that will go on once the turn is done
    double time_to_go = 0;  // s, of the turn
    double left_over = 0;   // rad, by then. It fades with response.settling
    // How the turn is planned to go on, for estimate_stop().
    double closing = 0;         // rad/s, towards the goal
    Vec3 across{};              // rad/s, any other way
    bool tumbling = false;      // too fast to stop there within a few turns
    double under_way = 0;       // 0 to 1: at rest, or still busy turning
    double push = 0;            // rad/s², to speed up with
    double brake = 0;           // rad/s², to slow down with, leaving the margin
    double fastest = infinity;  // rad/s
    Response response{};
    GoalProgress progress{};
    Status status = Status::Ok;
};

// The torque for an angular acceleration, as much of it as there is. Never quite all: if every jet
// ran flat out, nothing would be left to balance an engine that is a hair out of line, and it would
// have to stay off.
Vec3 deliver_torque(Craft& craft, const Demand& demand, double share) {
    constexpr double most = 0.999;
    share = smaller(share, most);
    const auto torque_for = [&](Vec3 acceleration) {
        return craft.inertia * within_reach(craft, acceleration);
    };
    const auto scale = [&](Vec3 base, Vec3 more) {
        return usable_scale(craft, craft.turning, {.force = {}, .torque = base},
                            {.force = {}, .torque = more}, craft.force_with_torque);
    };
    for (int attempt = 0; attempt < 2; ++attempt) {
        const Vec3 spin = craft.limited ? craft.reach.keep * craft.gyroscopic : craft.gyroscopic;
        const Vec3 all = torque_for(demand.first + demand.second);
        if (all == Vec3{} && spin == Vec3{}) return {};
        const bool together = demand.together || demand.second == Vec3{};
        const Vec3 first = together ? all : torque_for(demand.first);
        const Vec3 steady = torque_to_keep_steady(craft, spin, first);
        if (together) {
            const double s = scale(steady, all);
            if (s > 0) return steady + all * smaller(1, share * s);
        } else {
            const Vec3 second = torque_for(demand.second);
            const double s = scale(steady, first);
            if (s > 0) {
                const Vec3 torque = steady + first * smaller(1, share * s);
                const double left = scale(torque, second);
                return torque + second * clamp_to(most * left, 0, 1);
            }
        }
        // Holding the spin steady may be the part that is out of the question.
        const double s = scale({}, spin + all);
        if (s > 0) return (spin + all) * smaller(1, share * s);
        limit_to_reach(craft);
    }
    // Still not along that direction. Hand it over as it is, within reason, and the allocator
    // will get as close as it can.
    const Vec3 wish = torque_for(demand.first + demand.second);
    return no_longer_than(wish, craft.layout.force_scale * craft.layout.length_scale);
}

// The direction that the ship is to point in, if any. It may swing, as that of a turning station
// does. How fast is worth knowing even while the ship turns some other way to burn.
struct Bearing {
    Vec3 toward{};
    bool followed = true;  // by the present goal
};

AttitudePlan plan_attitude(Craft& craft, const Attitude& goal, const Bearing& bearing, double share,
                           const Memory& before, Memory& memory) {
    AttitudePlan plan;
    const bool had_arrived = before.attitude_arrived;
    memory.turn_axis = memory.aim = memory.aim_rate = {};
    memory.attitude_arrived = false;
    if (goal.mode == AttitudeMode::Free || goal.mode == AttitudeMode::Torque) {
        plan.torque = goal.mode == AttitudeMode::Torque ? goal.raw_torque : Vec3{};
        plan.acceleration = craft.inverse_inertia * (plan.torque - craft.gyroscopic);
        plan.spin = craft.rate;
        return plan;
    }

    const bool has_heading =
        goal.mode == AttitudeMode::Orientation || goal.mode == AttitudeMode::Point;
    if (goal.mode != AttitudeMode::Hold) plan.target_rate = craft.body(goal.target_rate);
    plan.spin = plan.target_rate;
    Vec3 excess = craft.rate - plan.target_rate;
    Demand demand;

    if (!has_heading) {
        const Vec3 way = normalized(-excess);
        plan.progress.rate_error = length(excess);
        if (way == Vec3{}) {
            plan.torque = deliver_torque(craft, demand, share);
            plan.progress.arrived = memory.attitude_arrived = true;
            plan.progress.time_to_go = 0;
        } else {
            TurnGrip grip = grip_about(craft, way);
            if (!(grip.speed_up.scale > 0)) {
                limit_to_reach(craft);
                const Vec3 possible = within_reach(craft, way);
                grip = grip_about(craft, normalized(possible));
            }
            const double authority = share * grip.speed_up.scale;
            const Response response =
                turning_response(craft, grip.speed_up, craft.margin * authority);
            const Pulse pulse = grip.speed_up.pulse;
            if (!leave_it(craft, pulse, excess, craft.inverse_inertia * craft.gyroscopic,
                          Drifting::No)) {
                demand.first = way * correction(length(excess), authority, response,
                                                response.settling * rate_gain / lone_rate_gain);
                ask_for_a_pulse(craft, pulse, craft.inverse_inertia * craft.gyroscopic, demand);
                plan.torque = deliver_torque(craft, demand, share);
            }
            plan.progress.time_to_go = authority > 0 ? length(excess) / authority : infinity;
            if (plan.target_rate == Vec3{} && authority > 0) {
                // A heavy ship turns on for a while before it stops.
                plan.time_to_go = plan.progress.time_to_go;
                plan.rotation = excess * (0.5 * plan.time_to_go);
                plan.closing = length(excess);
                plan.push = plan.brake = authority;
                plan.response = response;
                plan.left_over = authority * response.settling * response.settling;
                plan.under_way = busy_turning(craft, excess, authority, pulse);
            }
            // No tolerance is given for these, so go by what is slow for this ship. The second
            // part only serves to ignore rounding error about an axis it cannot turn about.
            const double nominal =
                craft.layout.force_scale * craft.layout.length_scale / length(craft.inertia * way);
            const double slow =
                0.002 * std::sqrt(larger(authority, 1e-6 * nominal)) * (had_arrived ? 1 : 0.5);
            // A pulse may come late or take the ship past the mark, which is no reason to say that
            // it has left again.
            const double pulses = (had_arrived ? 2 : 1.01) * worth_a_pulse * pulse.size;
            plan.progress.arrived = memory.attitude_arrived =
                length(excess) <= larger(slow, pulses);
            if (!plan.progress.arrived &&
                length(within_reach(craft, excess)) < 0.5 * length(excess)) {
                plan.status = Status::Underactuated;
            }
        }
        plan.acceleration = craft.inverse_inertia * (plan.torque - craft.gyroscopic);
        return plan;
    }

    Turn turn = turn_to_goal(craft, goal, before.turn_axis);
    if (turn.angle > pi / 2) memory.turn_axis = turn.axis;
    plan.rotation = turn.all;
    TurnGrip grip;
    double impossible = 0;  // rad, of the error
    if (!(turn.axis == Vec3{})) {
        grip = grip_to_rest(craft, turn.axis);
        if (!(grip.speed_up.scale > 0 && grip.slow_down.scale > 0)) {
            limit_to_reach(craft);
            const Vec3 possible = within_reach(craft, turn.axis * turn.angle);
            impossible = length(turn.axis * turn.angle - possible);
            turn.axis = normalized(possible);
            turn.angle = turn.axis == Vec3{} ? 0 : length(possible);
            if (turn.angle <= 1e-9 * impossible) turn = {};
            grip = grip_to_rest(craft, turn.axis);
            if (!(grip.speed_up.scale > 0 && grip.slow_down.scale > 0)) {
                impossible = larger(impossible, turn.angle);
            }
        }
    }
    const double brake = craft.margin * share * grip.slow_down.scale;
    const double push = share * grip.speed_up.scale;
    Push slowest = grip.slow_down;
    slowest.build_up = larger(slowest.build_up, grip.speed_up.build_up);
    slowest.swing = larger(slowest.swing, grip.speed_up.swing);
    const Response response = turning_response(craft, slowest, brake);
    double max_rate = goal.max_rate;
    const bool any_bearing = !(bearing.toward == Vec3{});
    const Vec3 swinging = any_bearing ? aim_rate(craft, bearing.toward, std::sqrt(brake),
                                                 response.settling, before, memory)
                                      : Vec3{};
    if (any_bearing && bearing.followed) {
        plan.target_rate = within_reach(craft, swinging);
        if (max_rate < infinity) {
            // Following the direction and catching up with it share the turn rate allowed.
            plan.target_rate = no_longer_than(plan.target_rate, max_rate);
            const double along = dot(plan.target_rate, turn.axis);
            const double left =
                max_rate * max_rate - dot(plan.target_rate, plan.target_rate) + along * along;
            max_rate = larger(0, std::sqrt(larger(0, left)) - along);
        }
        excess = excess - plan.target_rate;
        plan.spin = plan.target_rate;
    }

    // Towards the goal along the turn, and no turning across it.
    const double closing = dot(excess, turn.axis);
    const Vec3 across = excess - turn.axis * closing;
    const double tolerance = smaller(goal.tolerance, craft.straight);
    const double rest = resting_zone(grip.speed_up, grip.slow_down, tolerance);
    Approach wanted = approach(larger(0, turn.angle - rest), brake, response);
    const double fastest = smaller(max_rate, spin_limit(craft, turn.axis, share));
    if (wanted.speed > fastest) {
        wanted.speed = fastest;
        wanted.slope = 0;
    }
    const double along = correction(wanted.speed - closing, brake, response, wanted.reaction) -
                         wanted.slope * closing;
    demand.first = turn.axis * along;
    demand.second =
        normalized(across) * -correction(length(across), brake, response, wanted.reaction);
    demand.together = !(along < 0 && closing > 0);
    if (0.5 * dot(excess, excess) > tumbling_turns * 2 * pi * brake && brake > 0) {
        // It will go round and round before it stops, so where the goal is now does not matter yet.
        plan.tumbling = true;
        demand = {.first = normalized(excess) *
                           -correction(length(excess), brake, response, wanted.reaction),
                  .second = {}};
    }
    const bool drift_in = turn.angle < tolerance &&
                          just_drift_in(wanted.speed, closing, grip.slow_down.pulse);
    const Vec3 speed_error = turn.axis * (drift_in ? 0 : wanted.speed - closing) - across;
    const Vec3 wrong_way = speed_error == Vec3{} ? turn.axis : normalized(speed_error);
    const Pulse pulse = craft.any_pulses ? grip_about(craft, wrong_way).speed_up.pulse : Pulse{};
    const Vec3 steady = craft.inverse_inertia * craft.gyroscopic -
                        turn.axis * (drift_in ? 0 : wanted.slope * closing);
    if (!leave_it(craft, pulse, speed_error, steady,
                  how_it_drifts(turn.angle, closing, rest, tolerance))) {
        ask_for_a_pulse(craft, pulse, craft.inverse_inertia * craft.gyroscopic, demand);
        plan.torque = deliver_torque(craft, demand, share);
    }
    plan.acceleration = craft.inverse_inertia * (plan.torque - craft.gyroscopic);
    plan.closing = closing;
    plan.across = across;
    plan.under_way = busy_turning(craft, excess, brake, grip.slow_down.pulse);
    plan.push = push;
    plan.brake = brake;
    plan.fastest = fastest;
    plan.response = response;

    Vec3 rate_error = excess;
    if (goal.mode == AttitudeMode::Point) {
        const Vec3 axis = normalized(goal.body_axis);
        rate_error = rate_error - dot(rate_error, axis) * axis;
    }
    GoalProgress& p = plan.progress;
    p.error = turn.shortest;
    if (impossible > 0) p.error = larger(p.error, impossible);
    p.rate_error = length(rate_error);
    plan.time_to_go =
        turn_time(turn.angle, closing, length(across), push, brake, fastest,
                  {.settling = response.settling, .stopped = goal.tolerance / response.settling});
    plan.left_over = goal.tolerance;
    p.time_to_go = impossible > goal.tolerance ? infinity : plan.time_to_go;
    // Arrived once it would come to rest inside the tolerance.
    const double drift =
        brake > 0 ? 0.5 * p.rate_error * p.rate_error / brake : p.rate_error * response.settling;
    p.arrived =
        p.error + (had_arrived ? 0.5 : 1) * drift <= (had_arrived ? 1 : 0.9) * goal.tolerance;
    memory.attitude_arrived = p.arrived;
    if (p.arrived) {
        p.time_to_go = 0;
    } else if (impossible > goal.tolerance) {
        plan.status = Status::Underactuated;
    }
    return plan;
}

// ---- Translation ----------------------------------------------------------------------------

// Where the controlled point is relative to its goal. While the ship is turning towards a known
// attitude this is about where the point will be once it gets there: chasing the end of a long
// hull through a turn would be a waste of thrust.
struct Trip {
    Vec3 distance{};      // to the goal
    Vec3 excess{};        // velocity relative to the goal
    Vec3 acceleration{};  // that keeps `excess` as it is
    double true_distance = 0;
    double true_excess = 0;
    double arm = 0;               // m, from the centre of mass to the controlled point
    bool counts_on_turn = false;  // to bring the point there
};

// How much of the turn to look ahead over: all of it, to the very end. Whatever the ship does about
// the speed its hull points have from turning, it has to undo when the turn is over, and it may have
// no thrusters for that. Once it rests, where the point is counts.
double share_ahead(const AttitudePlan& attitude) {
    return larger(attitude.under_way, clamp_to((length(attitude.rotation) - 0.01) / 0.04, 0, 1));
}

Trip trip_to(const Craft& craft, const Translation& goal, const Ship& ship,
             const AttitudePlan& attitude, double ahead) {
    Trip trip;
    const Vec3 arm = goal.control_point ? *goal.control_point - ship.body.center_of_mass : Vec3{};
    const Vec3 distance = craft.body(goal.target.position - craft.center);
    const Vec3 excess = craft.body(craft.velocity - goal.target.velocity);
    trip.true_distance = length(distance - arm);
    trip.true_excess = length(excess + cross(craft.rate, arm));

    const Vec3 then = arm == Vec3{} ? arm : turned(attitude.rotation * ahead, arm);
    const Vec3 rate = craft.rate + (attitude.target_rate - craft.rate) * ahead;
    trip.arm = length(arm);
    trip.counts_on_turn = ahead > 0 && trip.arm > 0;
    trip.distance = distance - then;
    trip.excess = excess + cross(rate, then);
    trip.acceleration = craft.body(goal.target.acceleration) -
                        cross(attitude.acceleration * (1 - ahead), then) -
                        cross(rate, cross(rate, then));
    return trip;
}

// Arriving is remembered so that it does not flicker, but that is no use for a new order that calls
// for something else.
bool still_there(const Craft& craft, const Translation& goal, const Ship& ship) {
    const Trip trip = trip_to(craft, goal, ship, {}, 0);
    if (trip.true_excess > 2 * goal.velocity_tolerance) return false;
    const double moved = goal.velocity_tolerance * craft.dt;  // since the last tick
    return goal.mode != TranslationMode::GoTo ||
           trip.true_distance <= 2 * (goal.position_tolerance + moved);
}

// Seconds until a turn has brought a point on the hull to where it belongs, within the tolerances.
double time_to_hold_still(const AttitudePlan& attitude, const Translation& goal,
                          const Trip& trip) {
    const double settling = attitude.response.settling;
    const double left = trip.arm * smaller(length(attitude.rotation), attitude.left_over);
    double too_much = left / (settling * goal.velocity_tolerance);
    if (goal.mode == TranslationMode::GoTo) {
        too_much = larger(too_much, left / goal.position_tolerance);
    } else if (!(attitude.time_to_go < infinity)) {
        return 0;  // it does not turn
    }
    return attitude.time_to_go + (too_much > 1 ? settling * std::log(too_much) : 0);
}

// For Attitude::automatic(). The ship may turn its strongest push, usually a main engine, to
// where thrust is needed. A trip then takes four parts: turn, speed up, turn round, slow down.
// Meanwhile the attitude goal is replaced by one that aims the engine.
struct Burn {
    bool on = false;
    bool waiting = false;  // coasting. It is too early to turn round, so `attitude` is not used
    Attitude attitude{};  // aims the engine
    Vec3 nose{};          // which way the engine pushes
    Demand demand{};      // the engine first, then what the other thrusters can add
    double torque_share = 1;
    double time_to_go = 0;
    double time_to_turn_back = 0;  // to the attitude it prefers, after that
};

// The force for a burn along `nose`: the engine first, then whatever the rest can add.
Vec3 deliver_burn(const Craft& craft, Vec3 torque, Vec3 nose, const Demand& demand) {
    Vec3 force{};
    const double wanted = length(demand.first) * craft.mass;
    if (wanted > 0) {
        // The small thrusters may be busy turning the ship, so do not insist on the direction. Stay
        // just within reach: at the very edge, rounding decides what the rest can add.
        const Vec3 most = strongest_push(craft.layout, nose, torque);
        const double along = dot(most, nose);
        if (along > 0) force = most * smaller(0.999, wanted / along);
    }
    Vec3 rest = demand.second * craft.mass;
    const auto scale = [&] {
        return usable_scale(craft, craft.layout, {.force = force, .torque = torque},
                            {.force = rest, .torque = {}});
    };
    double s = scale();
    if (!(s > 0)) {
        // Perhaps only the engine can push along the nose. Do without that part.
        rest = rest - nose * dot(rest, nose);
        s = scale();
    }
    return force + rest * clamp_to(s, 0, 1);
}

// The force for an acceleration on top of what the turning takes, as much of it as there is.
// `excess` is the velocity as seen from the goal.
Vec3 deliver_force(const Craft& craft, const AttitudePlan& attitude, Vec3 steady,
                   const Demand& demand, bool arrived, Vec3 excess) {
    const auto scale = [&](Vec3 base, Vec3 more) {
        return usable_scale(craft, craft.layout, {.force = base, .torque = attitude.torque},
                            {.force = more, .torque = {}});
    };
    const Vec3 base = steady * craft.mass;
    const Vec3 first = demand.first * craft.mass, second = demand.second * craft.mass;
    const Vec3 all = first + second, wish = base + all;
    // How long the ship would take over a change, once it has turned.
    const auto work_left = [&](Vec3 change) {
        const Vec3 then = turned(-attitude.rotation, change);
        const double able = usable_scale(craft, craft.layout, {}, {.force = then, .torque = {}});
        return able > 0 ? 1 / able : infinity;
    };
    // Where weak thrusters limit how much there is in just the direction asked for, strong ones may
    // brake harder than that, or a bit of drift for small jets to take out would hold up engines
    // that point forward. That does no harm if it leaves the ship no more to do. But if there is
    // little to gain by it, change speed along a straight line.
    const auto and_more = [&](Vec3 force) {
        const Vec3 rest = wish - force;
        if (!(length(rest) > 1e-3 * length(wish))) return force;
        const Vec3 way = strongest_push(craft.layout, normalized(rest), attitude.torque) - force;
        const Vec3 more = way * clamp_to(dot(rest, way) / dot(way, way), 0, 1);
        if (!(length(more) > 2 * length(force)) || !(dot(more, excess) < 0)) return force;
        return work_left(rest - more) <= 1.0001 * work_left(rest) ? force + more : force;
    };
    if (demand.together || first == Vec3{} || second == Vec3{}) {
        const double s = all == Vec3{} ? scale(base, base) : scale(base, all);
        if (s > 0) return and_more(base + all * smaller(1, s));
    } else {
        const double s = scale(base, first);
        if (s > 0) {
            const Vec3 force = base + first * smaller(1, s);
            return and_more(force + second * clamp_to(scale(force, second), 0, 1));
        }
    }
    // Whether to push some other way than asked for: only if it leaves less to do once the ship has
    // turned.
    const double before = work_left(wish);
    const auto helps = [&](Vec3 push) {
        return work_left(wish - push * (0.01 * length(wish) / length(push))) < before;
    };
    double s = scale({}, wish);
    Vec3 force = wish;
    if (s < 1) {
        // Perhaps only the engine can push along the nose, or hardly anything can push square to
        // it. Do without either part if it is small.
        const Vec3 nose = normalized(strongest_push(craft.layout));
        const Vec3 along = nose * dot(wish, nose);
        for (const Vec3 part : {along, wish - along}) {
            if (!(length(part) > 0.998 * length(wish))) continue;
            const double other = scale({}, part);
            if (other > s && (helps(part) || !(before < infinity))) {
                s = other;
                force = part;
            }
        }
    }
    if (s > 0) return and_more(force * smaller(1, s));
    // Not along that direction, at least not while turning. The closest there is may be a main
    // engine that points the wrong way, and what that does can take the small thrusters ages to
    // undo.
    const Vec3 closest = strongest_push(craft.layout, normalized(wish), attitude.torque);
    if (before < infinity && !helps(closest)) {
        return base * clamp_to(scale({}, base), 0, 1);
    }
    // The allocator will get as close as it can.
    if (!arrived) return no_longer_than(wish, craft.layout.force_scale);
    // But once the ship is there, only stop as far as possible. Moving closer to the target
    // could leave it with a speed it cannot get rid of.
    if (base == Vec3{} && !(excess == Vec3{})) {
        const Vec3 push = strongest_push(craft.layout, -normalized(excess), attitude.torque);
        const double worth = -dot(push, excess) * craft.mass / (approach_ticks * craft.dt);
        if (worth > 0) return push * smaller(1, worth / dot(push, push));
    }
    return no_longer_than(base, craft.layout.force_scale);
}

// There is no need to close in on a point faster than the tolerances call for: this gentle, the
// last of the braking is within reach of the point already. But a wide tolerance for the place must
// not make the ship take ages over the last of its speed.
double gentlest_settling(const Translation& goal, double brake) {
    if (!(brake > 0)) return 0;
    return smaller(std::sqrt(goal.position_tolerance / brake),
                   20 * goal.velocity_tolerance / brake);
}

struct TranslationPlan {
    Vec3 force{};
    GoalProgress progress{};
    Status status = Status::Ok;
};

// The least that the ship can brake with along `way`, m/s², from now until it has stopped from the
// speed `closing`, or until the end of its turn if that comes first.
double braking_while_turning(const Craft& craft, const AttitudePlan& attitude, Vec3 steady,
                             Vec3 way, double closing) {
    if (!(attitude.brake > 0)) return 0;
    const double turn = attitude.time_to_go;
    const double stray = length(attitude.across) / attitude.brake;  // s, until that has stopped
    const auto braking = [&](double part, Vec3 torque) {
        const double time = smaller(part * turn, stray);
        const double drifted = stray > 0 ? time - 0.5 * time * time / stray : 0;
        const Vec3 astray = attitude.across * drifted;
        const Vec3 direction = turned(-astray - attitude.rotation * part, -way);
        return usable_scale(craft, craft.layout, {.force = steady * craft.mass, .torque = torque},
                            {.force = direction * craft.mass, .torque = {}});
    };
    double least = braking(0, attitude.torque);
    if (!(least > 0)) return 0;
    const double stopping = smaller(1, closing / (craft.margin * least * turn));  // of the turn
    for (const double part : {0.3, 0.6, 1.0}) {
        least = smaller(least, braking(part * stopping, attitude.torque));
    }
    // Towards its end the turn has to slow down, which takes thrusters too.
    const double angle = length(attitude.rotation), rate = attitude.closing;
    const double peak =
        smaller(attitude.fastest, std::sqrt(0.5 * rate * rate + angle * attitude.brake));
    if (stopping * turn > turn - peak / attitude.brake) {
        const Vec3 axis = normalized(attitude.rotation);
        const Vec3 slowing = craft.inertia * axis * (-attitude.brake / craft.margin);
        least = smaller(least, braking(stopping, slowing));
    }
    return larger(0, least);
}

TranslationPlan plan_translation(const Craft& craft, const Translation& goal, const Ship& ship,
                                 const AttitudePlan& attitude, bool had_arrived, const Burn* burn,
                                 Memory& memory) {
    TranslationPlan plan;
    memory.translation_arrived = false;
    if (goal.mode == TranslationMode::Free) return plan;
    if (goal.mode == TranslationMode::Force) {
        plan.force = goal.raw_force;
        return plan;
    }
    Trip trip = trip_to(craft, goal, ship, attitude, share_ahead(attitude));
    const Wrench steady{.force = trip.acceleration * craft.mass, .torque = attitude.torque};
    const auto push_towards = [&](Vec3 way) {
        Push push = push_along(craft, steady, {.force = way * craft.mass, .torque = {}});
        if (push.scale < 0) push = push_along(craft, {}, {.force = way * craft.mass, .torque = {}});
        push.scale = larger(0, push.scale);
        return push;
    };
    // The same once turning no longer takes its part. For looking ahead.
    const Vec3 chase = turned(-attitude.rotation, craft.body(goal.target.acceleration));
    const auto push_later = [&](Vec3 way) {
        const Wrench along{.force = way * craft.mass, .torque = {}};
        const Push push = push_along(craft, {.force = chase * craft.mass, .torque = {}}, along);
        return push.scale < 0 ? push_along(craft, {}, along) : push;
    };

    const auto after_turning = [&](Vec3 way) {
        return push_later(turned(-attitude.rotation, way));
    };
    // How long the ship has to wait for that. If it can push some of it already, less.
    const auto wait_for = [&](Vec3 way, const Push& later) {
        if (!(later.scale > 0) || !(attitude.time_to_go < infinity)) return 0.0;
        return attitude.time_to_go * clamp_to(1 - push_towards(way).scale / later.scale, 0, 1);
    };

    GoalProgress& p = plan.progress;
    p.rate_error = trip.true_excess;
    Demand demand;
    Vec3 to_change = -trip.excess, extra = trip.acceleration;
    Vec3 ahead{};
    double able = 0;
    double impossible = 0;  // m, of the distance
    Drifting drifting = Drifting::No;
    if (goal.mode != TranslationMode::GoTo) {
        const Vec3 way = normalized(-trip.excess);
        const Push push = way == Vec3{} ? Push{} : after_turning(way);
        able = push.scale;
        const double speed_error = length(trip.excess);
        Response response{
            .settling = larger(approach_ticks * craft.dt, swing_allowance * push.swing),
            .build_up = push.build_up};
        // No need to be more eager than the tolerance calls for.
        if (able > 0) response.settling = larger(response.settling, goal.velocity_tolerance / able);
        demand.first = way * correction(speed_error, able, response,
                                        response.settling * rate_gain / lone_rate_gain);
        p.time_to_go = speed_error > 0 ? wait_for(way, push) + speed_error / able : 0;
    } else {
        p.error = trip.true_distance;
        double distance = length(trip.distance);
        // In the right place there may still be some speed to lose.
        Vec3 way = normalized(trip.distance == Vec3{} ? -trip.excess : trip.distance);
        Push brake, push;
        double wait = 0;
        for (int attempt = 0; attempt < 2 && !(way == Vec3{}); ++attempt) {
            // The ship will be braking in the attitude it is turning to, if any, and perhaps not
            // able to brake properly before.
            const bool turning = !(attitude.rotation == Vec3{});
            const auto push_there = [&](Vec3 direction) {
                return turning ? after_turning(direction) : push_towards(direction);
            };
            push = after_turning(way);
            brake = push_there(-way);
            const auto consider = [&](Vec3 direction) {
                const Push other = push_there(direction);
                if (other.scale < brake.scale) brake = other;
            };
            // Drifting sideways, the thrust to stop points another way too.
            const double closing = dot(trip.excess, way);
            const double speed = length(trip.excess);
            if (closing > 0 && speed > goal.velocity_tolerance && closing < 0.9998 * speed) {
                consider(trip.excess * (-1 / speed));
            }
            // If the ship goes on turning while it brakes, count on the weakest direction it will
            // have to brake in.
            const double sweep =
                closing > 0 && brake.scale > 0 ? length(attitude.spin) * closing / brake.scale : 0;
            for (int i = 1; i <= 4 && sweep > 0.1; ++i) {
                const double angle = smaller(sweep, 1.75 * pi) * i / 4;
                consider(-turned(normalized(attitude.spin) * -angle, way));
            }
            if (attempt > 0 || (brake.scale > 0 && push.scale > 0)) break;
            // It cannot go there and stop. Do the part of the trip that it can.
            const Mat3 keep = force_reach(craft.layout).keep;
            const auto possible = [&](Vec3 v) {
                return turned(attitude.rotation, keep * turned(-attitude.rotation, v));
            };
            const Vec3 nearest = possible(trip.distance);
            impossible = length(trip.distance - nearest);
            if (length(nearest) <= 1e-9 * impossible) break;
            trip.distance = nearest;
            trip.excess = possible(trip.excess);
            distance = length(nearest);
            way = normalized(nearest);
        }
        able = way == Vec3{} ? infinity : smaller(brake.scale, push.scale);
        const double authority = craft.margin * brake.scale;
        Response response{.settling = larger(approach_ticks * craft.dt,
                                             swing_allowance * larger(brake.swing, push.swing)),
                          .build_up = larger(brake.build_up, push.build_up)};
        response.settling = larger(response.settling, gentlest_settling(goal, authority));

        ahead = way;
        const double closing = dot(trip.excess, way);
        const Vec3 sideways = trip.excess - way * closing;
        const double rest = resting_zone(push, brake, goal.position_tolerance);
        // While it turns it may not be able to brake as well, or not at all.
        double meanwhile = brake.scale;
        if (!(attitude.rotation == Vec3{}) && attitude.time_to_go < infinity && brake.scale > 0) {
            meanwhile = smaller(brake.scale, braking_while_turning(
                                                 craft, attitude, trip.acceleration, way, closing));
            wait = attitude.time_to_go * (1 - meanwhile / brake.scale);
        }
        // Braking starts once the nozzles have come round.
        Approach wanted =
            approach(larger(0, distance - rest), authority, response, wait + brake.ready);
        if (wait > 0 && closing > wanted.speed) {
            // That may be weaker but enough. Then there is no need to wait, though no reason to
            // speed up either.
            const Approach at_once = approach(larger(0, distance - rest), craft.margin * meanwhile,
                                              response, brake.ready);
            if (at_once.speed > closing) {
                wanted = {.speed = closing, .reaction = at_once.reaction};
            } else if (at_once.speed > wanted.speed) {
                wanted = at_once;
            }
        }
        // Once there, moving back to the middle is not worth leaving the tolerance for, and with
        // pulses the last one may add as much again.
        const double calm = (brake.pulse.size > 0 ? 0.5 : 0.9) * goal.velocity_tolerance;
        const double fastest = had_arrived ? smaller(goal.max_speed, calm) : goal.max_speed;
        if (wanted.speed > fastest) {
            wanted.speed = fastest;
            wanted.slope = 0;
        }
        // Asking for more than there is would drown the sideways part.
        const double along =
            smaller(correction(wanted.speed - closing, authority, response, wanted.reaction) -
                        wanted.slope * closing,
                    push.scale);
        demand.first = way * along;
        demand.second = normalized(sideways) *
                        -correction(length(sideways), authority, response, wanted.reaction);
        // The direction to the goal swings as the ship drifts sideways; swing the speed with it.
        if (distance > 0) demand.second = demand.second - sideways * (wanted.speed / distance);
        demand.together = !(along < 0 && closing > 0);
        drifting = how_it_drifts(distance, closing, rest, goal.position_tolerance);
        const bool drift_in = distance < goal.position_tolerance &&
                              just_drift_in(wanted.speed, closing, brake.pulse);
        to_change = way * (drift_in ? 0 : wanted.speed - closing) - sideways;
        extra = extra - way * (drift_in ? 0 : wanted.slope * closing);
        // Sideways speed takes time to stop, and the way back gets longer meanwhile.
        const double drift = length(sideways);
        const double stopping = drift > 0 ? drift / authority : 0;
        // It covers part of the distance while it waits.
        const double left = clamp_to(distance - closing * wait,
                                     smaller(distance, 0.5 * closing * closing / authority),
                                     larger(distance, distance - closing * wait));
        p.time_to_go =
            wait + stopping +
            travel_time(std::hypot(left, 0.5 * drift * stopping), closing, push.scale,
                        authority, goal.max_speed,
                        {.settling = response.settling, .stopped = goal.velocity_tolerance});
    }
    if (trip.counts_on_turn) {
        p.time_to_go = larger(p.time_to_go, time_to_hold_still(attitude, goal, trip));
    }
    // Turning to burn again takes long, so when burning do not stop at the very edge.
    const double strictness = had_arrived ? 1 : (burn ? 0.5 : 0.9);
    p.arrived = p.rate_error <= strictness * goal.velocity_tolerance &&
                p.error <= strictness * goal.position_tolerance;
    const Vec3 wrong_way = to_change == Vec3{} ? ahead : normalized(to_change);
    const Pulse pulse = craft.any_pulses ? push_later(wrong_way).pulse : Pulse{};
    if (burn) {
        plan.force = deliver_burn(craft, attitude.torque, burn->nose, burn->demand);
    } else if (!leave_it(craft, pulse, to_change, extra, drifting)) {
        ask_for_a_pulse(craft, pulse, trip.acceleration, demand);
        plan.force =
            deliver_force(craft, attitude, trip.acceleration, demand, p.arrived, trip.excess);
    }
    memory.translation_arrived = p.arrived;
    if (p.arrived) {
        p.time_to_go = 0;
    } else if (!(able > 0) || impossible > goal.position_tolerance) {
        p.time_to_go = infinity;
        plan.status = Status::Underactuated;
    } else if (!(chase == Vec3{})) {
        // Faster than the ship can: it will be left behind sooner or later.
        const double kept_up =
            usable_scale(craft, craft.layout, {}, {.force = chase * craft.mass, .torque = {}});
        if (kept_up < 1 - 1e-6) {
            p.time_to_go = infinity;
            plan.status = Status::Saturated;
        }
    }
    return plan;
}

// ---- Turning to burn ------------------------------------------------------------------------

struct Swing {
    double time = 0;      // s
    double settling = 0;  // s, how quickly the ship follows small changes in the direction
    double brake = 0;     // rad/s², at the end

    // Seconds until no more than `angle` is left of it. The rest takes long, as it is gentle.
    double time_until(double angle) const {
        if (!(time < infinity)) return time;
        const double rest = 2 * settling + std::sqrt(2 * angle / brake);
        return rest < time ? time - rest : 0;
    }
};

// Turning by `angle` about `axis`, starting at the turn rate `rate` and turning no faster than
// `max_rate`.
Swing swing_about(Craft& craft, Vec3 axis, double angle, Vec3 rate, double max_rate) {
    TurnGrip grip = grip_about(craft, axis, false);
    if (!(grip.speed_up.scale > 0 && grip.slow_down.scale > 0)) {
        limit_to_reach(craft);
        axis = normalized(within_reach(craft, axis));
        grip = grip_about(craft, axis, false);
    }
    const double brake = craft.margin * grip.slow_down.scale;
    const Response response = turning_response(craft, grip.slow_down, brake);
    Swing swing{.time = 0,
                .settling = response.settling + lag_allowance * response.build_up,
                .brake = brake};
    const double closing = dot(rate, axis), across = length(rate - axis * closing);
    if (angle > 0.02 || 0.5 * across * across > 0.02 * brake) {
        swing.time = turn_time(angle, closing, across, grip.speed_up.scale, brake,
                               smaller(max_rate, spin_limit(craft, axis, 1))) +
                     2 * swing.settling;
    }
    return swing;
}

// Swinging the unit vector `from` round to `to`.
Swing swing_between(Craft& craft, Vec3 from, Vec3 to, Vec3 remembered, double max_rate) {
    const Vec3 toward = rotate(conjugate(craft.to_body), to);
    const Turn turn = turn_to_point(craft, from, toward, remembered);
    // Rolling about the vector itself does not matter.
    return swing_about(craft, turn.axis == Vec3{} ? square_to(from) : turn.axis, turn.angle,
                       craft.rate - from * dot(craft.rate, from), max_rate);
}

// Main engines often cannot be throttled down all the way. The gentlest burn along `nose` as a
// share of the strongest one.
double gentlest_burn(const Craft& craft, const Ship& ship, Vec3 nose) {
    double least = 0, most = 0;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        if (dot(craft.nominal[i], nose) < 0.5) continue;
        if (t.throttling != Throttling::OnOff) least += t.min_thrust;
        most += t.max_thrust;
    }
    return least > 0 ? least / most : 0;
}

bool names_a_heading(const Attitude& a) {
    return a.mode == AttitudeMode::Orientation || a.mode == AttitudeMode::Point;
}

Vec3 points_toward(const Attitude& a) {
    return a.mode == AttitudeMode::Point ? a.toward : Vec3{};
}

// Whether the ship has to keep its strongest push turned to where the target accelerates, because
// it could not keep up in the attitude it prefers, or, if it has none, in just any.
bool must_lean_on_engine(const Craft& craft, const Attitude& preferred, const Memory& before,
                         Vec3 strongest, Vec3 chase) {
    if (!(length(chase) * craft.mass > 1e-3 * length(strongest))) return false;
    // Do not change sides for every little change in what the target does.
    const bool leaning = dot(craft.body(before.burn_direction), normalized(chase)) > 0.9;
    const auto keeps_up = [&](Vec3 way) {
        const Wrench needed{.force = way * (length(chase) * craft.mass), .torque = {}};
        return usable_scale(craft, craft.layout, {}, needed) > (leaning ? 1.4 : 1.2);
    };
    if (names_a_heading(preferred)) {
        const Turn turn = turn_to_goal(craft, preferred, before.turn_axis);
        return !keeps_up(turned(-turn.all, normalized(chase)));
    }
    const Vec3 nose = normalized(strongest), side = square_to(nose), other = cross(nose, side);
    for (const Vec3 way : {side, other, -side, -other, -nose}) {
        if (!keeps_up(way)) return true;
    }
    return false;
}

// How far the ship is from the attitude it was asked for, while it flies in another one.
GoalProgress progress_to(const Craft& craft, const Attitude& asked, const Memory& before) {
    GoalProgress p;
    p.error = turn_to_goal(craft, asked, before.turn_axis).shortest;
    const Vec3 rate = names_a_heading(asked) ? craft.body(asked.target_rate) : Vec3{};
    if (asked.mode != AttitudeMode::Free) p.rate_error = length(craft.rate - rate);
    return p;
}

// A trip as seen from its goal.
struct Route {
    Vec3 way{};
    double distance = 0;
    double closing = 0;  // speed along the way
    Vec3 sideways{};     // and across it
};

Route route_of(const Trip& trip, bool go) {
    Route r{.way = normalized(go ? trip.distance : -trip.excess),
            .distance = length(trip.distance)};
    if (go) {
        r.closing = dot(trip.excess, r.way);
        r.sideways = trip.excess - r.way * r.closing;
    }
    return r;
}

// Thrusters that steer the ship cannot all push as well. This is what is left of the `most` that
// the ship can accelerate along `nose` while it steers a little, m/s².
double push_while_steering(const Craft& craft, Vec3 nose, double most) {
    const Vec3 across = square_to(nose);
    for (const Vec3 axis : {across, cross(nose, across)}) {
        const TurnGrip grip = grip_about(craft, axis, false);
        for (const double turn : {grip.speed_up.scale, -grip.slow_down.scale}) {
            const Vec3 torque = craft.inertia * axis * (0.3 * turn);
            const double left = dot(strongest_push(craft.layout, nose, torque), nose) / craft.mass;
            if (left > 0) most = smaller(most, left);
        }
    }
    return most;
}

// How far off its direction an engine may still burn, rad. The shorter the burn, the less time
// there is to put a crooked start right.
double most_crooked(double burning, double settling) {
    return clamp_to(0.02 * burning / settling, 0.01, 0.3);
}

// How far to open it up.
double opening(double off, double crooked) { return clamp_to(2 - 2 * off / crooked, 0, 1); }

// `strongest` is the strongest push there is, N. `share` of the torque is what a turn to the
// attitude it prefers may take. If that attitude is `optional`, there is no hurry to take it up.
Burn plan_burn(Craft& craft, const Command& command, const Ship& ship, Vec3 strongest,
               double share, bool optional, const Memory& before, Memory& memory) {
    Burn burn;
    memory.turning_to_burn = false;
    const double push = length(strongest) / craft.mass;
    if (!(push > 0)) return burn;
    const Vec3 nose = normalized(strongest);
    const Translation& goal = command.translation;
    const bool go = goal.mode == TranslationMode::GoTo;
    const double max_rate = command.attitude.max_rate;
    const bool was_on = before.turning_to_burn;
    const Vec3 last_aim = was_on ? craft.body(before.burn_direction) : Vec3{};

    // The trip as it looks if the ship goes to the attitude it prefers and stays there.
    const Turn preferred = turn_to_goal(craft, command.attitude, before.turn_axis);
    const bool has_heading = names_a_heading(command.attitude);
    AttitudePlan later;
    later.rotation = preferred.all;
    later.target_rate = has_heading ? craft.body(command.attitude.target_rate) : craft.rate;
    if (!has_heading && (was_on || command.attitude.mode == AttitudeMode::Hold)) {
        // It will stop turning first, see control().
        const double stop = grip_about(craft, normalized(-craft.rate)).speed_up.scale;
        if (stop > 0) later.time_to_go = length(craft.rate) / stop;
        later.rotation = craft.rate * (0.5 * later.time_to_go);
        later.target_rate = {};
    }
    const Trip stay = trip_to(craft, goal, ship, later, 1);
    const Route direct = route_of(stay, go);
    const double strictness = was_on ? 0.5 : 1;  // turning to burn again takes long
    const Push strong = push_along(craft, {}, {.force = nose * craft.mass, .torque = {}});
    // An engine that cannot run gently leaves some speed. It is no use to wait for that to go.
    const double gentlest = push * gentlest_burn(craft, ship, nose);
    const double finest = larger(gentlest * craft.dt, worth_a_pulse * strong.pulse.size);
    const double close_enough = larger(strictness * goal.velocity_tolerance, finest);
    const bool there = (before.translation_arrived && !has_heading) ||
                       (length(stay.excess) <= close_enough &&
                        (!go || length(stay.distance) <= strictness * goal.position_tolerance));
    const auto [way, distance, closing, sideways] = direct;
    if (way == Vec3{}) return burn;
    // A target that speeds up takes part of the thrust just to keep up with. This is what `thrust`
    // leaves for pushing along `direction`, seen from the target.
    // So does going round with it, to keep a point on the hull in its place.
    const Vec3 chase = has_heading ? stay.acceleration : craft.body(goal.target.acceleration);
    // Whenever the engine points elsewhere:
    const bool gets_away = !(goal.target.acceleration == Vec3{});
    const auto left_for = [&](Vec3 direction, double thrust) {
        const double along = dot(chase, direction);
        const double square = thrust * thrust - dot(chase, chase) + along * along;
        return std::sqrt(larger(0, square)) - along;
    };
    const double onward = left_for(way, push);
    const double brake = left_for(-way, craft.margin * push_while_steering(craft, nose, push));
    if (!(onward > 0 && brake > 0)) return burn;

    // Turns to the preferred attitude are slower by this much than those with all of the torque.
    const double slower = 1 / std::sqrt(share);

    // How long would it take without turning to burn?
    const auto push_later = [&](Vec3 direction, Vec3 steady = {}) {
        const Vec3 force = turned(-later.rotation, direction) * craft.mass;
        const Vec3 base = turned(-later.rotation, steady) * craft.mass;
        return larger(0, usable_scale(craft, craft.layout, {.force = base, .torque = {}},
                                      {.force = force, .torque = {}}));
    };
    double without = later.time_to_go;
    const bool to_stop = go && direct.closing > 0;
    if (has_heading && (was_on || to_stop)) {
        const Swing back =
            swing_between(craft, nose, turned(later.rotation, nose), before.turn_axis, max_rate);
        without = back.time * slower;
    }
    if (!was_on && to_stop) {
        // It may brake as well while it turns, or be done before that.
        const double then = push_later(-direct.way);
        const double now = usable_scale(craft, craft.layout, {},
                                        {.force = direct.way * -craft.mass, .torque = {}});
        const bool done = direct.closing < craft.margin * now * without;
        if (then > 0) without *= done ? 0 : 1 - clamp_to(now / then, 0, 1);
    }
    // A ship that is up to speed first coasts, with or without. That is no part of the comparison.
    const bool up_to_speed =
        go && closing >= 0.97 * goal.max_speed && closing <= 1.03 * goal.max_speed;
    double coasting_either_way = 0;
    bool flies_past = false;
    if (direct.way == Vec3{}) {
        // Nothing left to do.
    } else if (go) {
        const double brake_alone = craft.margin * push_later(-direct.way, chase);
        flies_past = direct.closing > 0 &&
                     !(direct.closing * (without + 0.5 * direct.closing / brake_alone) <
                       direct.distance);
        without += travel_time(direct.distance - direct.closing * without, direct.closing,
                               push_later(direct.way, chase), brake_alone, goal.max_speed);
        if (up_to_speed && brake_alone > 0) {
            coasting_either_way = larger(0, distance / closing - 0.5 * closing / brake_alone);
        }
        if (length(direct.sideways) > 0.5 * goal.velocity_tolerance) {
            without += length(direct.sideways) / push_later(-normalized(direct.sideways));
        }
    } else {
        // Whatever little speed is left along the nose may stay. On a ship that has only its engine
        // for that, it would look as if the rest could not be done.
        const Vec3 then = turned(later.rotation, nose);
        const double along = dot(stay.excess, then);
        const bool little = std::abs(along) < 0.5 * goal.velocity_tolerance;
        const Vec3 rest = little ? stay.excess - then * along : stay.excess;
        without += length(rest) / push_later(-normalized(rest), chase);
    }

    const auto takes_less = [&](double time, double part) {
        return time - coasting_either_way < part * (without - coasting_either_way);
    };

    // Turning to burn has to be well worth it, unless it is the way to stop in time.
    double worth_it = flies_past ? 1 : 0.7;

    // Do not look further if it would not even help without any turning.
    if (!was_on && !takes_less(go ? travel_time(distance, closing, onward, brake, goal.max_speed)
                                  : length(stay.excess) / onward,
                               worth_it)) {
        return burn;
    }

    // And with? Each turn counts.
    const double build_up = strong.build_up;
    Response response{.settling = larger(approach_ticks * craft.dt, swing_allowance * strong.swing),
                      .build_up = build_up};
    double half_turn = -1;  // s, worked out only if needed
    const auto turning_round = [&] {
        if (half_turn < 0) {
            half_turn = swing_between(craft, nose, -nose, before.turn_axis, max_rate).time;
        }
        return half_turn;
    };
    const Swing to_way = swing_between(craft, nose, way, before.turn_axis, max_rate);
    double with = to_way.time;
    Vec3 aim = way, wanted{}, change = -stay.excess;  // change: of velocity, still to come
    bool finishing = false;                           // too late to change where the engine points
    bool braking = false;
    bool late = false;                                // no time left to line up carefully
    double open = 0;                                  // the engine, 0 to 1
    double surplus = length(stay.excess);  // m/s, what the engine should take off right now
    double enough = infinity;              // m/s², all that the engine should give

    if (go) {
        response.settling = larger(response.settling, gentlest_settling(goal, brake));
        const Swing to_brake = swing_between(craft, nose, -way, before.turn_axis, max_rate);
        // It coasts on during its turns, but not if the target speeds up and gets away meanwhile.
        const auto again = [&] {
            if (gets_away) {
                return to_way.time + turning_round() +
                       travel_time(distance, closing, onward, brake, goal.max_speed);
            }
            return to_way.time +
                   travel_time(distance - closing * to_way.time, closing, onward, brake,
                               goal.max_speed, {.turning = turning_round()});
        };
        const double stopping = closing / brake;  // s
        // It is not if that flies past as well, even if all goes better than planned.
        if (0.75 * closing * (to_brake.time + 0.5 * stopping) > distance) worth_it = 0.7;
        const double coasting = larger(0, distance / closing - 0.5 * stopping) + stopping;
        // By the end of a turn the nozzles may have been steering the ship and point anywhere.
        // Allow a little more time than it should take: turning round early costs next to nothing,
        // but a ship that is late flies past.
        const auto turn_round_at = [&](double left) {
            return approach(larger(0, left), brake, response,
                            1.1 * to_brake.time + build_up + strong.unready);
        };
        const Approach turn_round = turn_round_at(distance);
        const bool time_to_turn = closing >= 0.97 * turn_round.speed;
        // If the ship is going to miss by much, the engine has to put that right on the way, and
        // once it has turned aside for that, all of it.
        const double aimed = dot(last_aim, way);
        const bool turned_round = aimed < 0;
        const bool turned_aside = was_on && !turned_round && aimed < 0.99;
        const double braking_distance = 0.5 * closing * stopping;
        const double miss = closing > 0 ? length(sideways) * distance / closing : 0;
        const bool misses = miss > (turned_aside ? 0.005 : 0.05) * braking_distance;
        braking =
            closing > 0 && (time_to_turn || (closing >= 0.97 * goal.max_speed && !misses) ||
                            (turned_round && coasting < 1.4 * again()));
        burn.waiting = up_to_speed && !time_to_turn && !turned_round && !misses;
        const double slowing_down = gets_away ? to_brake.time + coasting
                                              : larger(coasting, to_brake.time + stopping);
        with = braking ? slowing_down : again();
        if (braking) {
            const bool aligned = angle_from_to(nose, -way) < 0.3;
            // A ship that is going to pass the target has less far to go than to the target: only
            // to where it passes. It may as well stop there and make another trip of the rest.
            const double drift = length(sideways);
            const double speed = std::hypot(closing, drift);
            const Approach slow = approach(distance * closing / speed, brake, response,
                                           strong.ready + (aligned ? 0 : to_brake.time));
            const double slow_down =
                larger(0, slow.slope * speed -
                              correction(slow.speed - speed, brake, response, slow.reaction));
            // Lean a little to stop the sideways drift too. The direction to the goal swings
            // faster the closer it gets, so the correction has to keep ahead of that. A ship that
            // turns slowly cannot lean and come back in time, and would swing to and fro ever
            // more. It brakes straight against its motion, which takes no turning on the way.
            const double pace = smaller(4 * closing / distance, 1 / (3 * to_brake.settling));
            double lean = smaller(pace * drift / brake, 0.5);
            const double swinging = turning_round() * std::sqrt(lean / pi);
            if (pace * swinging > 0.3) lean *= 0.3 / (pace * swinging);
            lean = larger(lean, drift / closing);
            aim = normalized(normalized(sideways) * -lean - way);
            // Without the time to line up any better it burns as it is. That leaves the part of the
            // speed that is square to the nose, for the small thrusters. Once the ship cannot turn
            // before it is there, that is the best there is, however large.
            const double crooked = angle_from_to(nose, -stay.excess);
            const double lining_up =
                to_brake.time_until(most_crooked(closing / push, to_way.settling));
            const double left = distance * closing / speed;
            late = speed > approach(left, brake, response, strong.ready + lining_up).speed;
            if (late) open = opening(crooked, lining_up * speed > left ? 1.5 : 0.3);
            surplus = speed - slow.speed;
            finishing = distance < 2 * closing * to_brake.settling;
            // The engine is of no use until it points the right way, so turning comes first.
            // But leave something to put a miss right on the way: once the engine burns there may
            // be too little time.
            if (miss > 0.005 * braking_distance) burn.torque_share = 0.8;
            // The engine only brakes. Leaning, it takes out some of the drift as well, but burning
            // for the sake of the drift would stop the ship long before it gets there.
            const Vec3 slowing = (way * closing + sideways) * (-slow_down / speed) + chase;
            const double facing = dot(slowing, nose);
            enough = facing > 0 ? dot(slowing, slowing) / facing : 0;
            wanted = way * (-slow_down * closing / speed) -
                     sideways * (rate_gain / response.settling);
        } else {
            // On/off jets leave some drift. Do not turn the ship to and fro for that.
            const double drift = length(sideways);
            const Wrench against{.force = normalized(sideways) * -craft.mass, .torque = {}};
            const double jitter =
                craft.any_pulses && drift > 0 ? 2 * push_along(craft, {}, against).pulse.size : 0;
            // Taking out the drift takes time as well, and has to be over before it turns round.
            const double top = turn_round_at(distance - closing * drift / onward).speed;
            change = way * larger(0, smaller(top, goal.max_speed) - closing) -
                     normalized(sideways) * larger(0, drift - jitter);
            aim = normalized(change);
            surplus = length(change);
            wanted = aim * correction(length(change), onward, response, response.settling);
        }
    } else {
        response.settling = larger(response.settling, goal.velocity_tolerance / push);
        with += length(stay.excess) / onward;
        finishing = length(cross(stay.excess, last_aim)) < 0.25 * goal.velocity_tolerance;
        wanted = way * correction(length(stay.excess), onward, response,
                                  response.settling * rate_gain / lone_rate_gain);
    }
    if (aim == Vec3{}) aim = way;
    if (has_heading) {
        // From the attitude in which the burn ends, roll included.
        const Vec3 round = rotation_between(nose, aim);
        const Vec3 axis = normalized(command.attitude.body_axis);
        const Vec3 back = command.attitude.mode == AttitudeMode::Point
                              ? rotation_between(turned(round, axis), turned(later.rotation, axis))
                              : one_after_other(-round, later.rotation);
        const Vec3 about = turned(-round, normalized(back));
        const Swing home = swing_about(craft, about, length(back), {}, max_rate);
        burn.time_to_turn_back = home.time * slower;
    }
    aim = normalized(aim * left_for(aim, push) + chase);
    if ((finishing || there) && dot(last_aim, aim) > 0.5) aim = last_aim;

    const double off = angle_from_to(nose, aim);
    if (there) {
        // There. Stop properly while the engine still points the right way, as the ship may not
        // be able to correct any drift later. But do not turn for it.
        burn.on = was_on && off < 0.3 &&
                  dot(-stay.excess, nose) > larger(0.01 * goal.velocity_tolerance, finest);
        wanted = stay.excess * (-lone_rate_gain / response.settling);
    } else {
        // Once turned, turning back early only pays if there is a heading to go back to.
        const double patience = optional ? 0.5 : 0.8;
        // But a burn some other way, after this one, is a new decision.
        const bool same = was_on && (braking || dot(last_aim, aim) > 0.7);
        // Getting there is what matters, so turning back afterwards does not count, unless the
        // ship has to do that to keep up.
        const double cost = with + (gets_away ? burn.time_to_turn_back : 0);
        burn.on = cost < infinity && takes_less(cost, same ? 1 / patience : worth_it);
    }
    if (!burn.on) return burn;

    memory.turning_to_burn = true;
    burn.time_to_go = with;
    if (burn.waiting) {
        memory.burn_direction = rotate(conjugate(craft.to_body), way);
        // The small thrusters take out any sideways drift.
        burn.nose = nose;
        burn.demand.second = sideways * (-rate_gain / response.settling) + chase;
        return burn;
    }
    memory.burn_direction = rotate(conjugate(craft.to_body), aim);
    burn.attitude = Attitude::point({.body_axis = nose, .toward = memory.burn_direction});
    burn.attitude.max_rate = max_rate;
    // The engine stays off until it points the right way.
    const double burning = go ? larger(closing, length(change)) / push : length(change) / push;
    if (!late) open = opening(off, most_crooked(burning, to_way.settling));
    const double along_nose = dot(wanted + chase, nose);
    double along = open * clamp_to(along_nose, 0, enough);
    // Less than it can do? Fire in short bursts instead.
    if (open > 0 && along < gentlest) along = gentlest;
    if (surplus < finest) along = 0;
    burn.nose = nose;
    burn.demand.first = nose * along;
    // Small thrusters take out the sideways drift meanwhile. They must not be spent on the way
    // itself before the engine is lined up: pushing at an angle would add to the drift. Unless the
    // ship is late. What the engine is too strong for, they can do as well.
    const double spared = late ? 0 : (1 - open) * dot(wanted, way);
    burn.demand.second = wanted + chase - way * spared - burn.demand.first;
    if (along > 0 && gentlest > 0) {
        burn.demand.second = burn.demand.second - nose * dot(burn.demand.second, nose);
    }
    return burn;
}

// ---- The attitude that a trip ends in -------------------------------------------------------

// With a point on the hull to bring to its place, the attitude in the end says where the centre of
// mass has to go. Unless the order names it in full, roll included, that depends on how the ship
// turns on the way. But if every turn moved the place to go to, and so the direction to turn to,
// the ship could go on turning for ever. So it settles for one attitude when it first turns to
// burn, and flies as if that were the order until it is there.

constexpr Quat unsettled{0, 0, 0, 0};

// Memory has it in two fields for passing through a point, while they are not in use: the time says
// whether there is one, and the velocity which, as a rotation vector.
bool has_room_for_end(Passing passing) {
    return passing == Passing::No || passing == Passing::Matching;
}
Quat remembered_end(const Memory& memory) {
    if (!has_room_for_end(memory.passing) || !(memory.pass_time > 0)) return unsettled;
    return Quat::from_rotation_vector(memory.pass_velocity);
}
void remember_end(const Quat& end, Memory& memory) {
    const Vec3 v{end.x, end.y, end.z};
    memory.pass_time = end == unsettled ? 0 : 1;
    memory.pass_velocity = normalized(v) * (2 * std::atan2(length(v), end.w));
}

// Turned the short way until `axis`, fixed to the hull, points along `toward`.
Quat brought_to_point(const Quat& orientation, Vec3 axis, Vec3 toward) {
    const Quat q = Quat::from_rotation_vector(rotation_between(
                       normalized(rotate(orientation, axis)), normalized(toward))) *
                   orientation;
    const double scale = 1 / std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w * scale, q.x * scale, q.y * scale, q.z * scale};
}

// Whether the order says too little about the attitude to tell where the centre of mass will be. A
// ship that cannot turn about every axis does not get to choose.
bool leaves_end_open(const Craft& craft, const Attitude& wish, const Translation& goal, Vec3 arm) {
    if (goal.mode != TranslationMode::GoTo || wish.mode == AttitudeMode::Orientation) return false;
    const bool rolls = wish.mode == AttitudeMode::Point;
    const double off_axis = length(rolls ? cross(normalized(wish.body_axis), arm) : arm);
    if (4 * off_axis <= goal.position_tolerance) return false;
    for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
        for (const double way : {1.0, -1.0}) {
            const Wrench torque{.force = {}, .torque = craft.inertia * axis * way};
            if (!(usable_scale(craft, craft.turning, {}, torque) > 0)) return false;
        }
    }
    return true;
}

// The one it has settled for, if any. The direction to point in may have changed since.
Quat kept_end(const Attitude& wish, const Memory& before) {
    const Quat end = remembered_end(before);
    if (end == unsettled) return end;
    if (!names_a_heading(wish)) return before.translation_arrived ? unsettled : end;
    const bool done =
        before.translation_arrived && before.attitude_arrived && !before.turning_to_burn;
    return done ? unsettled : brought_to_point(end, wish.body_axis, wish.toward);
}

// After a trip that is long next to the hull, the attitude in which it brakes is best: that takes
// no turning in the end, or less. `end` is the one settled for, if any, and the engine at the
// `nose` is being turned to push along `aim`.
Quat choose_end(const Craft& craft, const Attitude& wish, const Translation& goal, Vec3 arm,
                Vec3 nose, Vec3 aim, Quat end) {
    const Quat now = conjugate(craft.to_body);
    const auto back_from = [&](const Quat& there) {
        return craft.center + rotate(there, arm) - goal.target.position;
    };
    const bool first = end == unsettled, points = wish.mode == AttitudeMode::Point;
    const Vec3 back = back_from(first ? now : end);
    const bool far = length(back) > 3 * length(arm);
    // From when it turns round to brake, it is clear how much it will have rolled.
    const bool turns_round = angle_from_to(aim, back) < 0.5;
    if (!first && (!far || (points && !turns_round))) return end;
    if (first || turns_round) end = now;
    for (int i = 0; i < 4 && far; ++i) end = brought_to_point(end, nose, back_from(end));
    return points ? brought_to_point(end, wish.body_axis, wish.toward) : end;
}

// ---- Going through a point without stopping -------------------------------------------------

// Worked out as a trip of a given duration during which the acceleration changes steadily from
// one value to another. There is just one such trip that ends at the point with the velocity
// asked for, and one with no acceleration at the end if any velocity will do.
struct Passage {
    bool on = false;
    Vec3 way{};       // m, to the point
    Vec3 velocity{};  // m/s, now
    Vec3 wanted{};    // m/s, at the point
    double speed_limit = infinity;
    Vec3 acceleration{};       // to start with
    Vec3 last_acceleration{};  // at the point
};

void solve_passage(Passage& p, double time, bool any_velocity) {
    const Vec3 mean = p.way * (1 / time);
    if (any_velocity) {
        p.acceleration = (mean - p.velocity) * (3 / time);
        p.last_acceleration = {};
    } else {
        p.acceleration = (3 * mean - 2 * p.velocity - p.wanted) * (2 / time);
        p.last_acceleration = (p.velocity + 2 * p.wanted - 3 * mean) * (2 / time);
    }
}

bool can_pass(Passage p, double time, bool any_velocity, double push) {
    solve_passage(p, time, any_velocity);
    const Vec3 a = p.acceleration, b = p.last_acceleration;
    if (length(a) > push || length(b) > push) return false;
    if (!is_finite(p.speed_limit)) return true;
    const double limit = larger(1.0001 * p.speed_limit, length(p.velocity));
    for (int i = 1; i <= 8; ++i) {
        const double part = i / 8.0;
        const Vec3 change = (a + (b - a) * (part / 2)) * (time * part);
        if (length(p.velocity + change) > limit) return false;
    }
    return true;
}

// How long it has to take at the least. Infinity if there is no telling.
double soonest_passage(const Passage& p, bool any_velocity, double push) {
    // At a steady acceleration, which at high speed may well be about the only way.
    const Vec3 ends = p.velocity + (any_velocity ? p.velocity : p.wanted);
    const double steady = 2 * dot(p.way, ends) / dot(ends, ends);
    double time = steady, too_short = 0;
    if (!(steady > 0 && is_finite(steady) && can_pass(p, steady, any_velocity, push))) {
        time = 0.1 * std::sqrt(length(p.way) / push);
        if (steady > 0) time = smaller(time, 0.5 * steady);
        for (int i = 0; !can_pass(p, time, any_velocity, push); ++i) {
            if (i == 300 || !(time > 0)) return infinity;
            too_short = time;
            time *= 1.05;
        }
    }
    for (int i = 0; i < 25; ++i) {
        const double middle = 0.5 * (too_short + time);
        (can_pass(p, middle, any_velocity, push) ? time : too_short) = middle;
    }
    return time;
}

// The highest speed along the unit vector `way`, relative to something that moves at `velocity`,
// for which the speed as a whole stays within `most`.
double speed_left(Vec3 velocity, Vec3 way, double most) {
    if (!is_finite(most)) return most;
    const double along = dot(velocity, way);
    const double room = most * most - dot(velocity, velocity) + along * along;
    return larger(0.02 * most, std::sqrt(larger(0, room)) - along);
}

// The least acceleration there is, without turning, either way along two directions.
double push_both_ways(const Craft& craft, Vec3 a, Vec3 b) {
    double weakest = infinity;
    for (const Vec3 direction : {a, -a, b, -b}) {
        if (direction == Vec3{}) continue;
        const Wrench force{.force = direction * craft.mass, .torque = {}};
        weakest = smaller(weakest, usable_scale(craft, craft.layout, {}, force));
    }
    return weakest < infinity ? larger(0, weakest) : 0;
}

// Decides when to be at the point, and whether to turn a main engine to get there.
void schedule_passage(Craft& craft, const Attitude& attitude, const Passage& passage,
                      Memory& memory) {
    memory.passing = Passing::Missed;  // unless there is a way
    memory.pass_time = infinity;
    const Vec3 way = normalized(passage.way);
    const Vec3 change = normalized(passage.wanted - passage.velocity);
    const double weakest = push_both_ways(craft, way, change);
    if (weakest > 0) {
        const double push = 0.95 * weakest;
        const double with = soonest_passage(passage, false, push);
        const double any = soonest_passage(passage, true, push);
        // Do not back up for a long run just to have the right velocity.
        const bool steer = with <= 2 * any;
        memory.pass_time = steer ? with : any;
        if (memory.pass_time < infinity) {
            memory.passing = steer ? Passing::Steering : Passing::Hitting;
        }
    }

    const Vec3 strongest = strongest_push(craft.layout) * (1 / craft.mass);
    const Vec3 nose = normalized(strongest);
    if (!attitude.serve_translation || nose == Vec3{} || way == Vec3{}) return;
    // Turn, burn, turn round, burn. Or else straight through at the speed asked for.
    const double turning =
        swing_between(craft, nose, way, memory.turn_axis, attitude.max_rate).time;
    const double half_turn =
        swing_between(craft, nose, -nose, memory.turn_axis, attitude.max_rate).time;
    if (!(turning + half_turn < infinity)) return;
    Passage burn = passage;
    burn.way = burn.way - burn.velocity * turning;
    burn.wanted = no_longer_than(burn.wanted, 0.95 * passage.speed_limit);
    Passage straight = burn;
    straight.wanted = normalized(burn.way) * length(burn.wanted);
    const double push = 0.8 * craft.margin * length(strongest);
    // What the engine leaves over is up to the small thrusters.
    const double trimming = 2 * std::sqrt(0.05 * length(passage.way) / weakest);
    const double extra = turning + half_turn + smaller(half_turn, trimming);
    double time = extra + soonest_passage(burn, false, push);
    const double direct = extra + soonest_passage(straight, false, push);
    if (!(time <= 1.5 * direct)) {
        time = direct;
        burn = straight;
    }
    if (time < memory.pass_time) {
        memory.pass_time = time;
        memory.passing = Passing::Following;
        memory.pass_velocity = rotate(conjugate(craft.to_body), burn.wanted);
    }
}

bool on_the_way(const Memory& memory) {
    return memory.passing == Passing::Steering || memory.passing == Passing::Hitting ||
           memory.passing == Passing::Following;
}

// Keeps up with a goal to pass through a point. Except while steering, which only takes a push,
// it is replaced by a goal of another kind.
Passage plan_passage(Craft& craft, const Attitude& attitude, const Ship& ship, Translation& goal,
                     const Memory& before, Memory& memory) {
    Passage passage;
    memory.passing = Passing::No;
    memory.pass_point = memory.pass_velocity = {};
    memory.pass_time = 0;
    const Vec3 point = goal.target.position, velocity = goal.target.velocity;
    if (goal.mode != TranslationMode::GoTo || !goal.pass_through || velocity == Vec3{}) {
        return passage;
    }
    memory.pass_point = point;

    const double step = length(velocity) * craft.dt;
    const Vec3 moved = point - before.pass_point;
    const bool known = before.passing != Passing::No;
    const bool same = known && length(moved) <= 0.5 * step;
    if (known && !same && length(moved - velocity * craft.dt) <= 0.5 * step) {
        memory.passing = Passing::Matching;
        return passage;
    }

    // As it looks once the ship has turned the way it is meant to.
    const Turn turn = turn_to_goal(craft, attitude, before.turn_axis);
    AttitudePlan later;
    later.rotation = turn.all;
    later.target_rate = craft.rate;
    const Trip trip = trip_to(craft, goal, ship, later, share_ahead(later));
    passage.way = trip.distance;
    passage.wanted = craft.body(velocity);
    passage.velocity = trip.excess + passage.wanted;
    passage.speed_limit = goal.max_speed;

    const Push push = push_along(craft, {}, {.force = trip.distance, .torque = {}});
    const double reaction = larger(approach_ticks * craft.dt, 2 * (push.build_up + push.swing));
    if (same && before.passing != Passing::Matching) {
        memory.passing = before.passing;
        memory.pass_velocity = before.pass_velocity;
        memory.pass_time = before.pass_time - craft.dt;
    } else {
        schedule_passage(craft, attitude, passage, memory);
    }

    const Vec3 arm = goal.control_point ? *goal.control_point - ship.body.center_of_mass : Vec3{};
    const Vec3 left = craft.body(point - craft.center) - arm;
    if (memory.passing != Passing::Done) {
        // Somewhere between half a tick ago and half a tick from now.
        const Vec3 now = craft.body(craft.velocity) + cross(craft.rate, arm);
        const double speed = length(now), half = 0.5 * craft.dt;
        const double when = speed > 0 ? clamp_to(dot(left, now) / speed / speed, -half, half) : 0;
        if (length(left - now * when) <= goal.position_tolerance) {
            memory.passing = Passing::Done;
        } else if (on_the_way(memory) && memory.pass_time <= 0) {
            const bool past = dot(left, now) <= 0;
            if (memory.passing == Passing::Following) memory.pass_time = 0;
            if (past || memory.pass_time < -reaction) memory.passing = Passing::Missed;
        }
    }

    if (memory.passing == Passing::Following) {
        // Once the speed is about right the small thrusters can see to the rest.
        const Vec3 marker = craft.body(memory.pass_velocity);
        const double speed = length(passage.velocity);
        const double due = dot(passage.way, passage.velocity) / speed / speed;
        if (due > 0 && due < memory.pass_time + reaction &&
            length(passage.velocity - marker) < 0.2 * length(marker)) {
            const Vec3 miss = normalized(passage.way - passage.velocity * due);
            const double able = 0.8 * push_both_ways(craft, miss, {});
            if (miss == Vec3{} || can_pass(passage, due, true, able)) {
                memory.passing = Passing::Hitting;
                memory.pass_time = due;
            }
        }
    }
    if (memory.passing == Passing::Steering || memory.passing == Passing::Hitting) {
        const auto solve = [&] {
            // Near the end, aim for a point further on, or the smallest error would call for a
            // jolt.
            const bool any_velocity = memory.passing == Passing::Hitting;
            const double time = larger(memory.pass_time, reaction);
            Passage p = passage;
            p.way = p.way + (any_velocity ? p.velocity : p.wanted) * (time - memory.pass_time);
            solve_passage(p, time, any_velocity);
            return p.acceleration;
        };
        passage.acceleration = solve();
        const Wrench needed{.force = passage.acceleration * craft.mass, .torque = {}};
        const Vec3 miss = passage.way - passage.velocity * memory.pass_time;
        if (memory.pass_time > reaction && length(miss) > 0.5 * goal.position_tolerance &&
            attainable_scale(craft.layout, {}, needed) < 1) {
            // It takes more than there is. Allow more time.
            schedule_passage(craft, attitude, passage, memory);
            passage.acceleration = solve();
        }
    }
    switch (memory.passing) {
        case Passing::Steering:
        case Passing::Hitting: passage.on = true; break;
        case Passing::Following: {
            // The marker is at the point when it is due there.
            const Vec3 marker = memory.pass_velocity;
            goal.target.velocity = marker;
            goal.target.position = point - marker * memory.pass_time;
            const Vec3 behind = left - craft.body(marker) * memory.pass_time;
            goal.max_speed = speed_left(craft.body(marker), normalized(behind), goal.max_speed);
            goal.position_tolerance *= 0.5;
            break;
        }
        case Passing::Missed: goal.target.velocity = {}; break;
        case Passing::Done: goal.mode = TranslationMode::Velocity; break;
        case Passing::No:
        case Passing::Matching: break;
    }
    return passage;
}

TranslationPlan steer_passage(const Craft& craft, const Passage& passage,
                              const AttitudePlan& attitude, Memory& memory) {
    TranslationPlan plan;
    memory.translation_arrived = false;
    plan.force = deliver_force(craft, attitude, {}, {.first = passage.acceleration}, false, {});
    return plan;
}

// Reports on the point itself.
void report_passage(const Passage& passage, const Memory& memory, GoalProgress& progress) {
    if (memory.passing == Passing::No || memory.passing == Passing::Matching) return;
    progress.arrived = memory.passing == Passing::Done;
    if (progress.arrived) {
        progress.time_to_go = 0;
        return;
    }
    progress.error = length(passage.way);
    progress.rate_error = length(passage.velocity - passage.wanted);
    if (on_the_way(memory)) progress.time_to_go = larger(0, memory.pass_time);
}

// Whether the ship turns much better, about any of its axes, with its movable thrusters swung
// round than with all of them at their nominal direction.
bool steers_by_swivelling(const Craft& craft) {
    for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
        for (const double way : {1.0, -1.0}) {
            const Wrench torque{.force = {}, .torque = axis * (way * craft.layout.length_scale)};
            if (attainable_scale(craft.layout, {}, torque) >
                1.5 * attainable_scale(craft.turning, {}, torque)) {
                return true;
            }
        }
    }
    return false;
}

// The share of the torque that turning may take while the ship is pushing as well.
double share_of_torque(Priority priority) {
    if (priority == Priority::Balanced) return 0.5;
    return priority == Priority::ForceFirst ? 0.25 : 1;
}

void make_craft(const Ship& ship, const BodyState& state, const Memory& memory, double dt,
                Craft& craft) {
    bool swivels = false;
    craft.turning = make_layout(ship);
    craft.layout = craft.turning;
    craft.dt = dt;
    craft.margin = ship.settings.authority_margin;
    craft.mass = ship.body.mass;
    craft.inertia = ship.body.inertia;
    craft.inverse_inertia = inverse_of(ship.body.inertia);
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        const bool on_off = t.throttling == Throttling::OnOff;
        craft.least[i] = on_off ? 1 : t.max_thrust > 0 ? t.min_thrust / t.max_thrust : 0;
        craft.any_pulses = craft.any_pulses || craft.least[i] > 0;
        craft.any_minimum = craft.any_minimum || (!on_off && craft.least[i] > 0);
        craft.build_up[i] = on_off ? 0 : 1 / t.max_throttle_rate;
        craft.nominal[i] = normalized(t.direction);
        craft.pointing[i] = craft.nominal[i];
        craft.swing_rate[i] = infinity;
        if (can_swivel(t)) {
            craft.swing_rate[i] = t.gimbal.max_rate;
            craft.range[i] = larger(t.gimbal.max_angle, -t.gimbal.min_angle);
            if (memory.thruster_count == ship.thrusters.size()) {
                craft.pointing[i] = thrust_direction(t, usable_gimbal(t, memory.gimbal[i]));
            }
        }
        swivels = swivels || can_swivel(t);
    }
    if (swivels) {
        craft.layout = make_swivel_layout(ship);
        if (steers_by_swivelling(craft)) craft.turning = craft.layout;
    }
    craft.to_body = conjugate(state.orientation);
    craft.rate = craft.body(state.angular_velocity);
    const Vec3 offset = rotate(state.orientation, ship.body.center_of_mass);
    craft.center = state.position + offset;
    craft.velocity = state.velocity + cross(state.angular_velocity, offset);
    craft.gyroscopic = cross(craft.rate, craft.inertia * craft.rate);
}

// Memory comes back by way of the host, perhaps from a saved game or over a network. Anything in
// it that makes no sense is forgotten, or it might stay there for good.
Memory usable_memory(const Memory& saved, double dt) {
    Memory memory = saved;
    const auto is_direction = [](Vec3 v) { return is_finite(v) && length(v) < 2; };
    if (!is_direction(memory.turn_axis)) memory.turn_axis = {};
    if (!is_direction(memory.burn_direction)) {
        memory.burn_direction = {};
        memory.turning_to_burn = false;
    }
    if (!is_direction(memory.aim) || !is_finite(memory.aim_rate) ||
        length(memory.aim_rate) * dt > pi) {
        memory.aim = memory.aim_rate = {};
    }
    // The time is infinite if there is no telling, but never NaN.
    if (!is_finite(memory.pass_point) || !is_finite(memory.pass_velocity) ||
        !(memory.pass_time <= infinity) || memory.passing > Passing::Done) {
        memory.passing = Passing::No;
        memory.pass_point = memory.pass_velocity = {};
        memory.pass_time = 0;
    }
    if (has_room_for_end(memory.passing) && length(memory.pass_velocity) > 7) {
        remember_end(unsettled, memory);
    }
    return memory;
}

// ---- How far it takes to stop --------------------------------------------------------------

// A ship is likely to be turning some other way too when the order comes, which it stops first.
struct TurnAhead {
    AttitudePlan plan{};
    double delay = 0;  // s, until that is stopped
    Vec3 torque{};     // N·m, what that takes
};

// Leaves the craft as it will be by then.
TurnAhead plan_turn_ahead(Craft& craft, const Attitude& goal, double share) {
    const Memory none;
    Memory memory;
    TurnAhead turn{.plan = plan_attitude(craft, goal, {}, share, none, memory)};
    const AttitudePlan& plan = turn.plan;
    const double brake = plan.brake / craft.margin;
    if (!names_a_heading(goal) || !(brake > 0)) return turn;
    // If it swings past the goal, or away from it, all of the turning has to stop first.
    const bool misses = plan.tumbling || plan.closing < 0 ||
                        0.5 * plan.closing * plan.closing > brake * length(plan.rotation);
    const Vec3 spin = misses ? craft.rate - plan.spin : plan.across;
    const double slowing = larger(brake, -dot(plan.acceleration, normalized(spin)));
    const double angle = 0.5 * dot(spin, spin) / slowing;
    if (!(angle > 1e-4)) return turn;
    turn.delay = length(spin) / slowing;
    turn.torque = plan.torque;
    craft.rate = craft.rate - spin;
    craft.to_body = conjugate(Quat::from_rotation_vector(normalized(spin) * angle)) * craft.to_body;
    craft.gyroscopic = cross(craft.rate, craft.inertia * craft.rate);
    turn.plan = plan_attitude(craft, goal, {}, share, none, memory);
    return turn;
}

struct Glide {
    double distance = 0;  // m
    double time = 0;      // s
};

// Flies the turn ahead, about its one axis, and stops the ship from `speed` as soon as and as hard
// as that allows. `available(left, torque)` is the braking acceleration to be had with `left` rad
// still to turn and that torque, `wait` how long it takes to come about. `at_once` is what there is
// in the present attitude while the ship stops turning some other way.
template <class Available>
Glide fly_ahead(const Craft& craft, const TurnAhead& turn, double speed, double wait,
                double at_once, const Available& available) {
    const AttitudePlan& plan = turn.plan;
    Glide glide;
    const auto pass = [&](double braking, double time) {
        if (braking > 0) time = smaller(time, speed / braking);
        glide.distance += (speed - 0.5 * braking * time) * time;
        glide.time += time;
        speed = braking * time < speed ? speed - braking * time : 0;
    };
    double left = length(plan.rotation), rate = plan.closing;
    if (left > 0 && !(plan.time_to_go < infinity)) return {infinity, infinity};
    if (turn.delay > 0) pass(smaller(at_once, available(left, turn.torque)), turn.delay);
    const Vec3 axis = normalized(plan.rotation), momentum = craft.inertia * axis;
    const Vec3 to_keep_steady = cross(axis, momentum);
    const double step = plan.time_to_go / 100;
    double braking = 0;
    for (int i = 0; i < 400 && speed > 0 && step > 0 && std::abs(left) > 1e-3; ++i) {
        const double pace = approach(std::abs(left), plan.brake, plan.response).speed;
        const double wanted = std::copysign(smaller(pace, plan.fastest), left);
        const double change =
            clamp_to(wanted - rate, -plan.brake / craft.margin * step, plan.push * step);
        const Vec3 torque = momentum * (change / step) + to_keep_steady * (rate * rate);
        const double able = available(std::abs(left), torque);
        rate += change;
        left -= rate * step;
        braking += (able - braking) * step / (step + wait);
        pass(braking, step);
    }
    if (!(speed > 0)) return glide;

    double lasting = available(0, {});
    if (lasting > 0) pass(0, wait * larger(0, 1 - braking / lasting));
    const double spin = length(plan.spin);
    if (spin * speed > 0.1 * lasting) {
        // It goes on turning while it brakes. After one turn, count on the mean.
        constexpr int parts = 8;
        double sum = 0;
        for (int i = 0; i < parts && speed > 0; ++i) {
            const double now = available((i + 0.5) * -2 * pi / parts, {});
            pass(now, 2 * pi / parts / spin);
            sum += now;
        }
        lasting = sum / parts;
    }
    if (speed > 0 && !(lasting > 0)) return {infinity, infinity};
    pass(lasting, infinity);
    return glide;
}

// The main engine is turned round to brake. It fires once it points nearly the right way.
Glide stop_with_engine(Craft craft, const Attitude& attitude, Vec3 course, double speed,
                       Vec3 strongest) {
    const Vec3 nose = normalized(strongest);
    const Attitude round = Attitude::point(
        {.body_axis = nose, .toward = -course, .max_rate = attitude.max_rate});
    const double off = angle_from_to(nose, -craft.body(course));
    const TurnAhead turn = plan_turn_ahead(craft, round, 1);
    const Push push = push_along(craft, {}, {.force = nose * craft.mass, .torque = {}});
    const double wait = push.ready + 0.5 * push.build_up;
    const double most = push_while_steering(craft, nose, length(strongest) / craft.mass);
    const double settling =
        turn.plan.response.settling + lag_allowance * turn.plan.response.build_up;
    const double crooked = most_crooked(speed / most, settling);
    const auto engine = [&](double left, Vec3) { return most * opening(left, crooked); };
    return fly_ahead(craft, turn, speed, wait, engine(off, {}), engine);
}

struct JetStop {
    Glide glide{};
    Vec3 back{};  // the direction to brake in, along body axes, once the ship has turned
};

// All thrusters brake as well as they can in the attitude asked for, and on the way there.
JetStop stop_as_it_is(Craft craft, const Attitude& attitude, double share, Vec3 course,
                      double speed) {
    const auto braking = [&](Vec3 way, Vec3 torque) {
        return larger(0, usable_scale(craft, craft.layout, {.force = {}, .torque = torque},
                                      {.force = way * craft.mass, .torque = {}}));
    };
    const Vec3 back_now = -craft.body(course);
    const TurnAhead turn = plan_turn_ahead(craft, attitude, share);
    const double at_once = turn.delay > 0 ? braking(back_now, turn.torque) : 0;
    const Vec3 axis = normalized(turn.plan.rotation), spin = normalized(turn.plan.spin);
    const Vec3 back = turned(-turn.plan.rotation, -craft.body(course));
    const Push push = push_along(craft, {}, {.force = back * craft.mass, .torque = {}});
    // Looking up what there is takes longest by far, so do that only when it has changed.
    double able = 0, looked_at = infinity;
    Vec3 torque{};
    const double small_change = 0.5 * turn.plan.push * length(craft.inertia * axis);
    const auto jets = [&](double left, Vec3 now) {
        if (left > 0 && std::abs(left - looked_at) < 0.25 * left + 0.03 &&
            length(now - torque) <= small_change) {
            return able;
        }
        looked_at = left;
        torque = now;
        able = braking(turned(left < 0 ? spin * left : axis * left, back), torque);
        return able;
    };
    const double wait = push.ready + 0.5 * push.build_up;
    return {fly_ahead(craft, turn, speed, wait, at_once, jets), back};
}

}  // namespace
}  // namespace detail

ControlResult control(const Ship& ship, const BodyState& state, const Command& command,
                      const Memory& saved, double dt) {
    using namespace detail;

    ControlResult result;
    result.memory = saved;
    if (!is_finite(dt) || dt <= 0 || !validate(ship).ok() || !validate(state).ok() ||
        !validate(command).ok()) {
        result.status = Status::InvalidInput;
        result.memory.thrust = {};  // everything is off
        return result;
    }
    Memory memory = usable_memory(saved, dt);
    Craft craft;
    make_craft(ship, state, memory, dt, craft);

    const bool moving = command.translation.mode != TranslationMode::Free;
    double share = moving ? share_of_torque(ship.settings.priority) : 1;

    // The ship may have to turn to get where it should go.
    Attitude heading = command.attitude;
    Bearing bearing{.toward = points_toward(heading)};
    Command now = command;  // differs only while passing through a point
    const Passage passage =
        plan_passage(craft, command.attitude, ship, now.translation, memory, result.memory);
    const TranslationMode mode = now.translation.mode;
    memory.translation_arrived =
        memory.translation_arrived && still_there(craft, now.translation, ship);
    const bool automatic = command.attitude.serve_translation &&
                           (mode == TranslationMode::Velocity || mode == TranslationMode::Match ||
                            mode == TranslationMode::GoTo);
    Burn burn;
    bool leaning = false, settled = false;
    result.memory.turning_to_burn = false;
    if (automatic) {
        if (!passage.on) {
            const Vec3 strongest = strongest_push(craft.layout);
            const Vec3 chase = now.translation.target.acceleration;
            leaning = must_lean_on_engine(craft, heading, memory, strongest, craft.body(chase));
            if (leaning) {
                // Turned that way it can keep up, and fall back by easing off.
                heading = now.attitude = Attitude::point({.body_axis = normalized(strongest),
                                                          .toward = chase,
                                                          .max_rate = heading.max_rate});
                result.memory.burn_direction = normalized(chase);
                bearing.toward = chase;
            }
            const Vec3 middle = ship.body.center_of_mass;
            const Vec3 arm = now.translation.control_point.value_or(middle) - middle;
            const Attitude wish = heading;
            const bool open = has_room_for_end(result.memory.passing) &&
                              leaves_end_open(craft, wish, now.translation, arm);
            Quat end = open ? kept_end(wish, memory) : unsettled;
            settled = !(end == unsettled);
            if (settled) {
                heading = now.attitude = Attitude::orientation({.orientation = end,
                                                                .max_rate = wish.max_rate,
                                                                .tolerance = wish.tolerance});
            }
            // Turning along with a station moves the points on the hull. That is no drift. After a
            // new order what is remembered may be about another direction.
            if (dot(memory.aim, normalized(bearing.toward)) > 0.9) {
                now.attitude.target_rate = memory.aim_rate;
            }
            burn = plan_burn(craft, now, ship, strongest, share, !names_a_heading(wish), memory,
                             result.memory);
            if (open && burn.on) {
                end = choose_end(craft, wish, now.translation, arm, normalized(strongest),
                                 result.memory.burn_direction, end);
            }
            if (open) remember_end(end, result.memory);
        }
        if (burn.on && !burn.waiting) {
            heading = burn.attitude;
            // How fast it will be turning in the end only matters with a point on the hull to bring in.
            bearing.followed = bearing.toward == Vec3{} || !now.translation.control_point;
            if (bearing.followed) bearing.toward = heading.toward;
            share = burn.torque_share;
        } else if (heading.mode == AttitudeMode::Free && !(memory.burn_direction == Vec3{})) {
            // Do not leave the ship spinning from a turn it made on its own account.
            if (memory.turning_to_burn || !memory.attitude_arrived) heading = Attitude::hold();
        }
    }
    if (heading.mode == AttitudeMode::Free || !automatic) result.memory.burn_direction = {};

    // On the way somewhere, small jets have to make up for an engine that points aside.
    if (moving && !memory.translation_arrived) craft.straight = 0.005;
    AttitudePlan attitude = plan_attitude(craft, heading, bearing, share, memory, result.memory);
    TranslationPlan translation =
        passage.on
            ? steer_passage(craft, passage, attitude, result.memory)
            : plan_translation(craft, now.translation, ship, attitude, memory.translation_arrived,
                               burn.on ? &burn : nullptr, result.memory);
    // Report on the attitude that was asked for, not the one that the trip calls for.
    if (burn.on || (leaning && names_a_heading(command.attitude))) {
        attitude.progress = progress_to(craft, command.attitude, memory);
        attitude.progress.time_to_go =
            leaning ? infinity : burn.time_to_go + burn.time_to_turn_back;
    } else if (settled) {
        const GoalProgress asked = progress_to(craft, command.attitude, memory);
        attitude.progress.error = asked.error;
        attitude.progress.rate_error = asked.rate_error;
    }
    if (burn.on) {
        translation.status = Status::Ok;
        // A point on the hull is only where it should be once the ship has turned back.
        const double turn_back = now.translation.control_point ? burn.time_to_turn_back : 0;
        if (!translation.progress.arrived) {
            translation.progress.time_to_go = burn.time_to_go + turn_back;
        }
    }

    report_passage(passage, result.memory, translation.progress);

    result.desired = {.force = translation.force, .torque = attitude.torque};
    result.attitude = attitude.progress;
    result.translation = translation.progress;
    result.status = attitude.status != Status::Ok ? attitude.status : translation.status;
    return result;
}

StoppingEstimate estimate_stop(const Ship& ship, const BodyState& state, const Attitude& attitude,
                               Vec3 target_velocity) {
    using namespace detail;

    Command order{.attitude = attitude,
                  .translation = Translation::go_to({.target = {.velocity = target_velocity}})};
    if (!validate(ship).ok() || !validate(state).ok() || !validate(order).ok()) {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        return {.status = Status::InvalidInput, .distance = nan, .time = nan};
    }
    const Memory none;
    Craft craft;
    make_craft(ship, state, none, 1.0 / 60, craft);
    const Vec3 velocity = craft.velocity - target_velocity;
    const double speed = length(velocity);
    if (!(speed > 0)) return {};
    const Vec3 course = normalized(velocity);
    const double share = share_of_torque(ship.settings.priority);

    const JetStop jets = stop_as_it_is(craft, attitude, share, course, speed);
    Glide best = jets.glide;
    const Vec3 strongest = strongest_push(craft.layout);
    if (attitude.serve_translation && !(strongest == Vec3{})) {
        const Glide engine = stop_with_engine(craft, attitude, course, speed, strongest);
        const double least = smaller(best.distance, engine.distance);
        if (engine.distance < infinity) {
            // Would it turn the engine round if it came late? If the attitude asked for has the
            // engine point that way, it uses it anyway.
            const bool there = engine.distance <= least &&
                               angle_from_to(jets.back, normalized(strongest)) < 0.3;
            Memory memory;
            order.translation.max_speed = speed;
            order.translation.target.position = craft.center + course * (0.7 * least);
            const bool turns = plan_burn(craft, order, ship, strongest, share,
                                         !names_a_heading(attitude), none, memory)
                                   .on;
            if (there || turns) best = engine;
        }
    }
    if (!(best.distance < infinity)) {
        return {.status = Status::Underactuated, .distance = infinity, .time = infinity};
    }
    // No flight goes quite as well as planned, and to be late is worse than to be early.
    constexpr double in_hand = 0.88;
    return {.status = Status::Ok, .distance = best.distance / in_hand, .time = best.time / in_hand};
}

}  // namespace jetselect
