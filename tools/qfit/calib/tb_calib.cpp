// Verilator reference for a calibration design: prints q_out after each
// rising clock edge, most significant bit first.
// usage: Vcalib <cycles> [trace.vcd]   (the VCD needs verilator --trace)
#include "Vcalib.h"
#include "verilated.h"
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

#include <cstdio>
#include <cstdlib>

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  int n = argc > 1 ? atoi(argv[1]) : 1000;
  Vcalib top;
#if VM_TRACE
  VerilatedVcdC *vcd = nullptr;
  if (argc > 2) {
    Verilated::traceEverOn(true);
    vcd = new VerilatedVcdC;
    top.trace(vcd, 99);
    vcd->open(argv[2]);
  }
#endif
  top.clk = 0;
  top.eval();
  for (int i = 0; i < n; i++) {
    top.clk = 1;
    top.eval();
#if VM_TRACE
    if (vcd)
      vcd->dump(10 * i + 1); // values right after rising edge i
#endif
    top.clk = 0;
    top.eval();
    for (int b = 15; b >= 0; b--)
      putchar('0' + ((top.q_out >> b) & 1));
    putchar('\n');
  }
#if VM_TRACE
  if (vcd) {
    vcd->close();
    delete vcd;
  }
#endif
  return 0;
}
