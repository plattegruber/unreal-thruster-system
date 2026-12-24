// No jetselect library code. Is an aggregate built wrongly when it is passed by value straight
// from a conditional expression?
#include <cstdio>
#include <cstddef>
#ifdef WITH_HEADERS
#include <jetselect/jetselect.h>
using namespace jetselect;
using Big = Ship;
__declspec(noinline) Big make(int n) { Big s{.body = {.mass = 1.0 * n}}; for (int i = 0; i < n; ++i) s.thrusters.push_back({.position = {1.0 * i, 0, 0}, .max_thrust = 5}); return s; }
static std::size_t count(const Big& b) { return b.thrusters.size(); }
#else
#ifndef N
#define N 128
#endif
struct Item { double a[4]{}; };
struct Big { double mass = 0; Item items[N]{}; std::size_t size = 0; };
__declspec(noinline) Big make(int n) { Big s{}; s.mass = n; for (int i = 0; i < n; ++i) { s.items[i].a[0] = i; ++s.size; } return s; }
static std::size_t count(const Big& b) { return b.size; }
#endif
__declspec(noinline) Big by_value(Big b, std::size_t first = 0) { if (first > 99) b = Big{}; return b; }
struct Holder { explicit Holder(Big b) : big(b) {} Big big; };
static Big first() { return make(3); }
static Big second() { return make(5); }
static void check(const char* what, std::size_t got) { std::printf("  %-34s %s (%zu)\n", what, got == 3 ? "ok" : "WRONG", got); }
int main(int argc, char**) {
    const bool other = argc > 1;
    { const Big b = by_value(other ? second() : first()); check("argument, conditional", count(b)); }
    { const Big b = by_value(first()); check("argument, plain call", count(b)); }
    { const Big t = other ? second() : first(); check("variable, conditional", count(t)); const Big b = by_value(t); check("argument, variable", count(b)); }
    { const Holder h(other ? second() : first()); check("constructor argument, conditional", count(h.big)); }
}
