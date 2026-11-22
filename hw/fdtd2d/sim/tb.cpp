// Verilator testbench: run N FDTD steps, dump the fields, capture one frame.
//
// usage: Vsim_top <steps> [bright] [scene] [events]
//   writes build/sim_{ez,hx,hy}.hex and build/sim_frame.ppm (1280x720)
//
// events (optional): lines "<step> <frame hex>" (scripts/hostproto.py). After
// <step> time steps (counted from the start, across clears) the core is held
// idle and every frame for that step is shifted in through the JTAG receiver
// in one burst, as the host does on the board. A nonzero scene is sent the
// same way, as a SCENE register write before step 0.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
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

static const int FRAME_W = 272;

// Bit i of a frame written as a big-endian hex string
static int frame_bit(const std::string &hex, int i) {
    int pos = int(hex.size()) - 1 - i / 4;
    if (pos < 0) return 0;
    int d = std::stoi(hex.substr(pos, 1), nullptr, 16);
    return (d >> (i % 4)) & 1;
}

static void tck_cycle() {
    top->tck = 1;
    tick();
    top->tck = 0;
    tick();
}

// One DR scan, as host_jtag.tcl does it: capture, then SYNC, every frame and
// zero padding. TDI goes through a TDI_DELAY-edge delay line first, because
// the SLD hub on the board delivers it that late (measured: 7 edges); the
// receiver must find SYNC regardless. Checks the status word that shifts out
// first (magic and running frame count).
static const int TDI_DELAY = 7, SYNC = 0xB5E7, SYNC_W = 16, PAD_W = 32;
static uint32_t frames_sent = 0;
static std::vector<int> tdi_line(TDI_DELAY, 0);
static bool jtag_burst(const std::vector<std::string> &frames) {
    std::vector<int> bits;
    for (int i = 0; i < SYNC_W; i++) bits.push_back((SYNC >> i) & 1);
    for (const auto &f : frames)
        for (int i = 0; i < FRAME_W; i++) bits.push_back(frame_bit(f, i));
    bits.insert(bits.end(), PAD_W, 0);

    top->cdr = 1;
    tck_cycle();
    top->cdr = 0;
    top->sdr = 1;
    uint64_t status = 0;
    for (size_t n = 0; n < bits.size(); n++) {
        if (n < 64) status |= uint64_t(top->tdo) << n;
        tdi_line.push_back(bits[n]);
        top->tdi = tdi_line.front();
        tdi_line.erase(tdi_line.begin());
        tck_cycle();
    }
    top->sdr = 0;
    for (int i = 0; i < 16; i++) tick();   // synchroniser + register stage
    uint32_t magic = status & 0xFFFF, count = (status >> 16) & 0xFFFF;
    bool ok = magic == 0xFD2D && count == (frames_sent & 0xFFFF);
    if (!ok)
        printf("jtag status mismatch: magic=%04x count=%u (expect fd2d, %u)\n",
               magic, count, frames_sent);
    frames_sent += frames.size();
    return ok;
}

static uint32_t total = 0;   // steps run since the start, across clears
static void run_to(uint32_t target) {
    if (target <= total) return;
    // run is sampled at the next clock edge, so dropping it as soon as
    // step_count reaches the goal stops at exactly that step.
    uint32_t goal = top->step_count + (target - total);
    top->run = 1;
    while (top->step_count < goal) tick();
    top->run = 0;
    while (!top->idle) tick();
    total = target;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const uint32_t steps = argc > 1 ? strtoul(argv[1], nullptr, 0) : 100;
    const bool bright = argc > 2 && atoi(argv[2]) != 0;
    const int scene = argc > 3 ? atoi(argv[3]) : 0;

    std::map<uint32_t, std::vector<std::string>> events;
    if (scene != 0) {
        char buf[80];
        snprintf(buf, sizeof buf, "%x0002", scene);   // op 2, reg 0 (SCENE), data = scene
        events[0].push_back(buf);
    }
    if (argc > 4) {
        std::ifstream in(argv[4]);
        if (!in) { fprintf(stderr, "cannot open %s\n", argv[4]); return 2; }
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream ls(line);
            uint32_t st;
            std::string hex;
            if (line.empty() || line[0] == '#' || !(ls >> st >> hex)) continue;
            events[st].push_back(hex);
        }
    }

    top = new Vsim_top;
    top->rst = 1;
    top->run = 0;
    top->dump = 0;
    top->disp_bright = bright;
    top->tck = top->tdi = top->cdr = top->sdr = 0;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;

    // Initial clear pass (65536 cycles), then run steps back to back.
    while (!top->idle) tick();
    uint64_t t0 = cycles;
    bool link_ok = true;
    for (const auto &[st, frames] : events) {
        if (st > steps) break;
        run_to(st);
        link_ok &= jtag_burst(frames);
        while (!top->idle) tick();         // a clear request runs here
    }
    run_to(steps);
    printf("steps=%u cycles/step=%.1f%s\n", total, double(cycles - t0) / (total ? total : 1),
           events.empty() ? "" : link_ok ? ", host frames ok" : ", HOST LINK ERROR");
    if (!link_ok) return 1;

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
