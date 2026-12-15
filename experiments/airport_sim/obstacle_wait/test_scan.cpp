#include "scan.hpp"
#include <stdexcept>

static void expect(View actual, View expected) {
  if (actual != expected) throw std::runtime_error("unexpected scan classification");
}

int main() {
  std::vector<float> scan(360, INFINITY);
  const double step = 2 * M_PI / scan.size();
  auto view = [&](bool rear) { return sector(scan, 0, step, .01, 20, rear); };
  expect(view(true), View::clear);
  expect(view(false), View::clear);
  scan[180] = .4;
  expect(view(true), View::blocked);
  expect(view(false), View::clear);
  scan[180] = NAN;
  expect(view(true), View::unknown);
  scan[340] = .8;
  expect(view(false), View::blocked);
  scan[340] = .001;
  expect(view(false), View::unknown);
  scan.resize(120);
  expect(view(true), View::unknown);
  scan.clear();
  expect(view(false), View::unknown);
}
