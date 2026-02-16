#include "control.hpp"
using namespace track;
static Controller controller;
extern "C" void advance(const Input *s,Output *out) {
    if (!s->tick) controller=Controller{};
    *out=controller.step(*s);
}
