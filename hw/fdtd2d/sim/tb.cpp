// Verilator testbench: run N FDTD steps, dump the fields, capture one frame.
//
// usage: Vsim_top <steps> [bright]
//   writes build/sim_{ez,hx,hy}.hex and build/sim_frame.ppm (1280x720)
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "Vsim_top.h"
#include "verilated.h"

static Vsim_top *top;
static uint64_t cycles = 0;

static void tick() {
    top->clk = 0;
    top->eval();
    top->clk = 1;
    top->eval();
    cycles++;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const uint32_t steps = argc > 1 ? strtoul(argv[1], nullptr, 0) : 100;
    const bool bright = argc > 2 && atoi(argv[2]) != 0;

    top = new Vsim_top;
    top->rst = 1;
    top->run = 0;
    top->dump = 0;
    top->disp_bright = bright;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;

    // Initial clear pass (65536 cycles), then run steps back to back.
    while (!top->idle) tick();
    uint64_t t0 = cycles;
    // run is sampled at the next clock edge, so dropping it as soon as
    // step_count reaches the target stops at exactly `steps`.
    top->run = 1;
    while (top->step_count < steps) tick();
    top->run = 0;
    while (!top->idle) tick();
    printf("steps=%u cycles/step=%.1f\n", (unsigned)top->step_count,
           double(cycles - t0) / top->step_count);

    top->dump = 1;
    tick();
    top->dump = 0;

    // Capture one full frame: wait for the start of blanking, then the next
    // frame's active region (de-gated pixels, in order).
    while (!top->frame_start) tick();
    std::vector<uint8_t> img;
    img.reserve(1280 * 720 * 3);
    bool seen_vs = false;
    int hs_pulses = 0, vs_cycles = 0;
    bool prev_hs = false;
    while (img.size() < 1280u * 720u * 3u) {
        tick();
        if (top->vs) { seen_vs = true; vs_cycles++; }
        if (top->hs && !prev_hs) hs_pulses++;
        prev_hs = top->hs;
        if (seen_vs && top->de) {
            img.push_back((top->rgb >> 16) & 0xFF);
            img.push_back((top->rgb >> 8) & 0xFF);
            img.push_back(top->rgb & 0xFF);
        }
    }
    printf("vsync cycles=%d (expect %d), hsync pulses before/within frame=%d\n",
           vs_cycles, 5 * 1650, hs_pulses);

    FILE *f = fopen("build/sim_frame.ppm", "wb");
    fprintf(f, "P6\n1280 720\n255\n");
    fwrite(img.data(), 1, img.size(), f);
    fclose(f);
    printf("wrote build/sim_frame.ppm and build/sim_*.hex\n");

    top->final();
    delete top;
    return 0;
}
