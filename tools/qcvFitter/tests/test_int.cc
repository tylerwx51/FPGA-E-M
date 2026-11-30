// Work package INT tests (docs/flow.md).
//
//   test_int                      unit checks that need no design (board pins, pad ports)
//   test_int ports <x> <y>        lists the GPIO block's ports and routing nodes (development)
#include "check.h"
#include "asm/periph.h"
#include "device/device.h"
#include "flow/drc_gate.h"

#include <cstdio>
#include <cstring>

using namespace qcv;

static int ports(int x, int y) {
  Device dev;
  Periph PH(dev.cv());
  for (const auto &pr : dev.block_ports(CV::GPIO, x, y))
    printf("%s -> %s (fabric %s)\n", CV::pn2s(pr.first).c_str(), rnode_name(pr.second).c_str(),
           CV::pn2s(PH.fabric_port(pr.first)).c_str());
  return 0;
}

int main(int argc, char **argv) {
  if (argc == 4 && !strcmp(argv[1], "ports"))
    return ports(atoi(argv[2]), atoi(argv[3]));
  // Board-driven pins are package pins of the device.
  Device dev;
  for (const auto &b : flow::board_driven_pins())
    CHECK(dev.cv().pin_find_name(b.first) != nullptr);
  return check_result("test_int");
}
