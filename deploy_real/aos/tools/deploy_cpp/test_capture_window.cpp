#include "capture_window.hpp"
#include <stdexcept>
#include <iostream>
static void check(bool ok) { if (!ok) throw std::runtime_error("capture window regression"); }
int main() {
    m20capture::Window delayed{100.,30.,-1.,true};
    check(delayed.active(400.) && !delayed.observe(400.,false));
    check(delayed.observe(401.,true) && delayed.trigger==401.);
    check(!delayed.observe(410.,true) && delayed.trigger==401.);
    check(delayed.active(430.999) && !delayed.active(431.));
    m20capture::Window absent{100.,30.,-1.,true};
    check(absent.active(699.999) && !absent.active(700.));
    check(!absent.observe(700.,true));
    m20capture::Window legacy{100.,30.,-1.,false};
    check(legacy.active(129.) && !legacy.active(130.) && !legacy.observe(110.,true));
    std::cout << "CAPTURE_WINDOW_TEST=PASS delayed/no_motion/bounded/nonextendable/legacy\n";
}
