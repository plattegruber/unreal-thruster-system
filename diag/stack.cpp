// Fills the unused stack with a pattern, calls the library, and sees how much was overwritten.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <jetselect/jetselect.h>
#ifdef _MSC_VER
#include <malloc.h>
#define NOINLINE __declspec(noinline)
#define alloca _alloca
#else
#include <alloca.h>
#define NOINLINE __attribute__((noinline))
#endif
using namespace jetselect;
constexpr std::size_t room = 700 * 1024;
static std::uintptr_t low, high;
NOINLINE void paint() {
    volatile unsigned char* p = static_cast<unsigned char*>(alloca(room));
    // From the top down, so that the guard page moves along.
    for (std::size_t i = room; i-- > 0;) p[i] = 0xA5;
    low = reinterpret_cast<std::uintptr_t>(p);
    high = low + room;
}
NOINLINE std::size_t used() {
    std::uintptr_t a = low;
    while (a < high && *reinterpret_cast<volatile unsigned char*>(a) == 0xA5) ++a;
    return high - a;
}
static Ship ship;
static Memory memory;
static StepResult result;
static LayoutReport report;
static BodyState state;
static Command command;
NOINLINE void do_step() { result = step(ship, state, command, memory, 0.02); }
NOINLINE void do_analyze() { report = analyze(ship); }
NOINLINE std::size_t measure(void (*f)()) { paint(); f(); return used(); }
int main() {
    const std::size_t count = std::min<std::size_t>(max_thrusters, 128);
    for (int kind = 0; kind < 4; ++kind) {
        ship = Ship{.body = {.mass = 1e4, .inertia = Mat3::diagonal(3e5, 2e5, 2e4)}};
        for (std::size_t i = 0; i < count; ++i) {
            const double a = 2.399963 * double(i), z = 1 - 2 * (double(i) + 0.5) / double(count);
            const double r = std::sqrt(1 - z * z);
            const Vec3 out{r * std::cos(a), r * std::sin(a), z};
            Thruster t{.position = out * 5, .direction = normalized(Vec3{out.y, -out.z, out.x} - out), .max_thrust = 500};
            if (kind == 1 && i < count / 4) t.gimbal = Gimbal::cone(0.3, 1);
            if (kind == 2) t.throttling = Throttling::OnOff;
            if (kind == 3) t.min_thrust = 150;
            ship.thrusters.push_back(t);
        }
        std::size_t most = 0;
        for (int goal = 0; goal < 2; ++goal) {
            memory = {};
            command = Command{.attitude = goal ? Attitude::automatic() : Attitude::orientation({.orientation = Quat::from_axis_angle({0, 0, 1}, 2)}),
                              .translation = Translation::go_to({.target = {.position = {500, 300, 2000}}})};
            for (int tick = 0; tick < 100; ++tick) {
                state = {};
                state.velocity = {double(tick), 0, 0};
                state.angular_velocity = {0.01 * tick, 0.02, 0};
                most = std::max(most, measure(do_step));
                memory = result.memory;
            }
        }
        const char* names[] = {"fixed", "some gimbals", "on/off", "min thrust"};
        std::printf("%-13s step %4zu KB, analyze %4zu KB, status %d\n", names[kind], most / 1024, measure(do_analyze) / 1024, int(result.report.status));
    }
}
