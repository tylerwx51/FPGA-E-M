// bitsim: pin-level testbench (docs/bitsim.md). Drives bs_top (models/bs_top.sv)
// the way the board does: the 50 MHz clock pin, the PLL outputs as the PLL's
// parameters say (bs_pll.sv hands them over), push buttons and switches, the
// JTAG pins with a hard-TAP model, and the host's JTAG protocol (quartus_stp's
// virtual IR/DR scans through the SLD hub). Reads the HDMI pins, the LEDs and
// the DDR model's memory.
//
// usage: Vbs_top <script> [+ddr_stalls] [+ddrtrace]
//
// The script is a list of commands (bitsim/run.py writes it), one per line:
//   cycles <n>                 run n pixel-clock periods
//   enum                       enumerate the SLD hub (as quartus_stp does on open)
//   wait_ready                 poll the status probe until the DDR probe passed, the maps are
//                              loaded, a first (clear) pass ran and the core is idle
//                              (with `cfg idle count_stable`: 300k pixel clocks, then idle)
//   status <label>             read the status probe, write it to the log
//   steps <n>                  run exactly n FDTD steps through the switches (SW2 pause,
//                              SW1:0 steps per video frame), check the count with the probe
//   host <hex> [<hex> ...]     one host-link scan: SYNC, the frames, padding (host_jtag.tcl)
//   wait_idle                  poll the status probe until the core is idle
//   snap <file> <ir>           snapshot: a request scan with IR <ir> (2 full, 3 half), then a READ
//   dump                       the DDR field region to sim_fields.hex, or the fields in on-chip
//                              RAM through bs_dump (prep.py)
//   frame <file>               one HDMI frame from the pins (PPM, 1280 x 720)
//   key <k1k0>                 push buttons (binary, 1 = released)
// Results and checks go to stdout; the exit status is 1 after any failed check.
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "Vbs_top.h"
#include "svdpi.h"
#include "verilated.h"

static Vbs_top *top;
static bool failed = false;
static int nfail = 0;
static void fail(const char *fmt, ...) {
  failed = true;
  if (++nfail > 20) return;   // the first 20 are enough
  va_list ap;
  va_start(ap, fmt);
  printf("FAIL: ");
  vprintf(fmt, ap);
  printf("\n");
  va_end(ap);
  fflush(stdout);
}

// ---------------------------------------------------------------- clocks
// Time in femtoseconds. Every clock has a period and a phase; its edges are
// computed from the edge number, so long runs do not accumulate rounding.
struct Clock {
  bool on = false;
  double period_fs = 0, phase_fs = 0, duty = 0.5;
  uint64_t n = 0;  // next edge number (even: rising, odd: falling)
  int64_t t0 = 0;  // time of edge 0
  int64_t at(uint64_t k) const {
    double cyc = double(k / 2) * period_fs + ((k & 1) ? duty * period_fs : 0.0);
    return t0 + int64_t(llround(phase_fs + cyc));
  }
  int64_t next() const { return at(n); }
};

static int64_t now_fs = 0;
static Clock clk50;
static Clock pll[9];
static int pll_n = 0;
static bool pll_cfg = false;
static double ref_mhz = 50.0;
static uint64_t ref_edges_pin = 0, ref_edges_pll = 0;
static bool pll_locked = false;
static const int LOCK_EDGES = 16;   // reference edges to lock (as altera_pll_sim.v)
static uint64_t pclk_cycles = 0;
static int64_t pclk_rise_fs = 0;   // time of the last pixel-clock rising edge

static double parse_mhz(const char *s) {
  double v = 0;
  char unit[16] = {0};
  if (sscanf(s, "%lf %15s", &v, unit) < 1) return 0;
  if (!strcmp(unit, "kHz")) return v / 1000;
  if (!strcmp(unit, "Hz")) return v / 1e6;
  return v;   // MHz
}
static double parse_ps(const char *s) {
  double v = 0;
  char unit[16] = {0};
  if (sscanf(s, "%lf %15s", &v, unit) < 1) return 0;
  if (!strcmp(unit, "ns")) return v * 1000;
  if (!strcmp(unit, "fs")) return v / 1000;
  return v;   // ps
}

extern "C" void bs_pll_config(const char *ref, int n, const char *f0, const char *p0, int d0, const char *f1,
                              const char *p1, int d1, const char *f2, const char *p2, int d2, const char *f3,
                              const char *p3, int d3, const char *f4, const char *p4, int d4, const char *f5,
                              const char *p5, int d5, const char *f6, const char *p6, int d6, const char *f7,
                              const char *p7, int d7, const char *f8, const char *p8, int d8) {
  if (pll_cfg) {
    fail("more than one PLL");
    return;
  }
  pll_cfg = true;
  const char *f[9] = {f0, f1, f2, f3, f4, f5, f6, f7, f8}, *p[9] = {p0, p1, p2, p3, p4, p5, p6, p7, p8};
  int d[9] = {d0, d1, d2, d3, d4, d5, d6, d7, d8};
  ref_mhz = parse_mhz(ref);
  pll_n = n;
  printf("pll: reference %s, %d outputs:", ref, n);
  for (int i = 0; i < n && i < 9; i++) {
    double mhz = parse_mhz(f[i]);
    pll[i].period_fs = 1e9 / mhz;
    pll[i].phase_fs = parse_ps(p[i]) * 1000;
    pll[i].duty = d[i] / 100.0;
    printf(" [%d] %s %s %d%%", i, f[i], p[i], d[i]);
    if (mhz <= 0) fail("pll output %d: frequency '%s'", i, f[i]);
  }
  printf("\n");
  if (fabs(ref_mhz - 1e9 / clk50.period_fs) > 1e-9) fail("pll reference %s is not the 50 MHz pin", ref);
}
extern "C" void bs_pll_rst(svBit r) {
  if (r) fail("pll rst is driven high: a PLL reset is not modelled");
}
extern "C" void bs_pll_refedge() { ref_edges_pll++; }

// ---------------------------------------------------------------- JTAG pins and hard TAP
static bool tdoutap = false;
extern "C" void bs_jtag_tdo(svBit v) { tdoutap = v; }

enum { TLR, RTI, SDRS, CDR, SDR, E1DR, PDR, E2DR, UDR, SIRS, CIR, SIR, E1IR, PIR, E2IR, UIR };
static const int NEXT[16][2] = {{RTI, TLR}, {RTI, SDRS}, {CDR, SIRS}, {SDR, E1DR}, {SDR, E1DR}, {PDR, UDR},
                                {PDR, E2DR}, {SDR, UDR}, {RTI, SDRS}, {CIR, TLR}, {SIR, E1IR}, {SIR, E1IR},
                                {PIR, UIR}, {PIR, E2IR}, {SIR, UIR}, {RTI, SDRS}};
static const int64_t TCK_FS = 41666667;   // 24 MHz, the USB-Blaster II's TCK
struct Tap {
  int st = TLR;
  uint32_t ir = 0x006, irsr = 0;
  bool bypass = false, tdo_tap = false;
  bool user() const { return ir == 0x00C || ir == 0x00E; }
  bool tdo() const { return (st == SDR && user()) ? tdoutap : tdo_tap; }
} tap;

// ---------------------------------------------------------------- the simulation loop
static Clock tckc;          // runs only while a JTAG cycle is wanted
static std::vector<std::pair<int, int>> jtag_q;   // (tms, tdi) of TCK cycles still to do
static std::vector<int> jtag_tdo;                 // TDO sampled at each rising edge
static size_t jtag_pos = 0;

static bool prev_hdmi_clk = false;
static void (*on_hdmi)() = nullptr;
static bool prev_vs = false;
static uint8_t prev_led = 0;
static uint64_t vs_rises = 0;

static void tck_edge(bool rising) {
  if (rising) {
    jtag_tdo.push_back(tap.tdo());
    int tms = top->tms;
    int tdi = top->tdi;
    switch (tap.st) {
    case CIR: tap.irsr = 0x155; break;
    case SIR: tap.irsr = (tap.irsr >> 1) | (uint32_t(tdi) << 9); break;
    case CDR: tap.bypass = false; break;
    case SDR: tap.bypass = tdi; break;
    default: break;
    }
    if (tap.st == UIR) tap.ir = tap.irsr;
    if (tap.st == TLR) tap.ir = 0x006;
    tap.st = NEXT[tap.st][tms];
    top->tck = 1;
  } else {
    tap.tdo_tap = tap.st == SIR ? (tap.irsr & 1) : tap.st == SDR ? tap.bypass : false;
    top->tck = 0;
    if (jtag_pos < jtag_q.size()) {
      top->tms = jtag_q[jtag_pos].first;
      top->tdi = jtag_q[jtag_pos].second;
      jtag_pos++;
    }
  }
}

// One simulation event: the earliest pending clock edge(s).
static void step_event() {
  int64_t t = clk50.next();
  for (int i = 0; i < pll_n; i++)
    if (pll[i].on) t = std::min(t, pll[i].next());
  if (tckc.on) t = std::min(t, tckc.next());
  now_fs = t;
  if (clk50.next() == t) {
    bool r = !(clk50.n & 1);
    top->clk50 = r;
    clk50.n++;
    if (r) {
      ref_edges_pin++;
      if (!pll_locked && pll_cfg && ref_edges_pin == uint64_t(LOCK_EDGES)) {
        // lock: outputs start at the next reference rising edge, phases from there
        pll_locked = true;
        int64_t start = clk50.at(clk50.n + 1);
        for (int i = 0; i < pll_n; i++) {
          pll[i].on = true;
          pll[i].t0 = start;
          pll[i].n = 0;
        }
      }
    }
  }
  for (int i = 0; i < pll_n; i++)
    if (pll[i].on && pll[i].next() == t) {
      bool r = !(pll[i].n & 1);
      if (r) top->pll_clk |= 1u << i;
      else top->pll_clk &= ~(1u << i);
      if (i == 0 && r) {
        pclk_cycles++;
        pclk_rise_fs = t;
      }
      pll[i].n++;
    }
  if (tckc.on && tckc.next() == t) {
    bool r = !(tckc.n & 1);
    tck_edge(r);
    tckc.n++;
    if (!r && jtag_pos >= jtag_q.size() && jtag_tdo.size() >= jtag_q.size()) tckc.on = false;
  }
  top->pll_locked = pll_locked;
  top->eval();
  bool hc = top->hdmi_clk;
  if (hc && !prev_hdmi_clk && on_hdmi) on_hdmi();
  prev_hdmi_clk = hc;
  if (top->led != prev_led) {
    // LED changes with their pixel-clock cycle: two designs that behave alike
    // print the same lines (run.py compares the logs of two runs).
    printf("led %llu %02x\n", (unsigned long long)pclk_cycles, top->led);
    prev_led = top->led;
  }
  bool vs = top->hdmi_vs;
  if (vs && !prev_vs) vs_rises++;
  prev_vs = vs;
  if (Verilated::gotFinish()) {
    printf("$finish at %.3f us\n", now_fs / 1e9);
    exit(1);
  }
}

static void run_pclk(uint64_t n) {
  uint64_t end = pclk_cycles + n;
  while (pclk_cycles < end) step_event();
}

template <class P> static bool run_until(P pred, uint64_t max_pclk, const char *what) {
  uint64_t end = pclk_cycles + max_pclk;
  while (!pred()) {
    if (pclk_cycles >= end) {
      fail("timeout after %llu pixel clocks waiting for %s", (unsigned long long)max_pclk, what);
      return false;
    }
    step_event();
  }
  return true;
}

// ---------------------------------------------------------------- JTAG host (quartus_stp's view)
typedef std::vector<uint8_t> Bits;   // one bit per element, LSB first
static int hstate = TLR;              // the TAP state after every queued cycle
static uint32_t hir = 0xFFFFFFFF;     // instruction the host last loaded
static uint64_t tck_total = 0;

static std::vector<int> run_tck(const std::vector<std::pair<int, int>> &v) {
  if (v.empty()) return {};
  jtag_q = v;
  jtag_pos = 0;
  jtag_tdo.clear();
  tckc.on = true;
  tckc.n = 1;   // a falling edge first: it puts out TMS/TDI of the first cycle
  tckc.t0 = now_fs + 1000 - int64_t(llround(0.5 * tckc.period_fs));
  while (tckc.on) step_event();
  tck_total += v.size();
  return jtag_tdo;
}
struct Cyc {
  std::vector<std::pair<int, int>> v;
  void clk(int tms, int tdi = 0) {
    v.push_back({tms, tdi});
    hstate = NEXT[hstate][tms];
  }
};
static void tap_reset() {
  Cyc c;
  for (int i = 0; i < 6; i++) c.clk(1);
  c.clk(0);
  run_tck(c.v);
  hir = 0xFFFFFFFF;
}
static void tap_ir(uint32_t val) {
  if (hstate != RTI) fail("ir scan outside Run-Test/Idle");
  Cyc c;
  c.clk(1); c.clk(1); c.clk(0); c.clk(0);
  for (int i = 0; i < 10; i++) c.clk(i == 9, (val >> i) & 1);
  c.clk(1); c.clk(0);
  run_tck(c.v);
  hir = val;
}
// A DR scan in pieces: begin (to Shift-DR), shift (bits out; the last one of
// the scan leaves Shift-DR), end (Update-DR, Run-Test/Idle).
static void dr_begin() {
  if (hstate != RTI) fail("dr scan outside Run-Test/Idle");
  Cyc c;
  c.clk(1); c.clk(0); c.clk(0);
  run_tck(c.v);
}
static Bits dr_shift(const Bits &in, bool last) {
  Cyc c;
  for (size_t i = 0; i < in.size(); i++) c.clk(last && i + 1 == in.size(), in[i]);
  std::vector<int> t = run_tck(c.v);
  Bits out(t.begin(), t.end());
  return out;
}
static void dr_end() {
  Cyc c;
  c.clk(1); c.clk(0);
  run_tck(c.v);
}
static Bits tap_dr(const Bits &in) {
  dr_begin();
  Bits o = dr_shift(in, true);
  dr_end();
  return o;
}
static const uint32_t USER0 = 0x00C, USER1 = 0x00E;
static Bits bits_of(uint64_t v, int n) {
  Bits b(size_t(n), 0);
  for (int i = 0; i < n && i < 64; i++) b[size_t(i)] = (v >> i) & 1;
  return b;
}
static uint64_t val_of(const Bits &b, size_t from, int n) {
  uint64_t v = 0;
  for (int i = 0; i < n && from + size_t(i) < b.size(); i++) v |= uint64_t(b[from + size_t(i)] & 1) << i;
  return v;
}
static Bits vir_raw(uint64_t v, int w) {
  if (hir != USER1) tap_ir(USER1);
  return tap_dr(bits_of(v, w));
}
static Bits vdr(const Bits &in) {
  if (hir != USER0) tap_ir(USER0);
  return tap_dr(in);
}

// The hub as enumerated.
static int hub_m = 0, hub_n = 0, hub_aw = 0;
struct Node { int addr, type, inst; uint32_t info; };
static std::vector<Node> nodes;
static int node_addr(int type, int inst) {
  for (auto &n : nodes)
    if (n.type == type && n.inst == inst) return n.addr;
  fail("no SLD node of type %d instance %d", type, inst);
  return 0;
}
static void vir(int addr, uint32_t ir) { vir_raw((uint64_t(addr) << hub_m) | ir, hub_aw + hub_m); }

static void cmd_enum() {
  tap_reset();
  Cyc c;
  c.clk(0); c.clk(0); c.clk(0);
  run_tck(c.v);
  vir_raw(0, 64);
  auto word = [&]() {
    uint32_t w = 0;
    for (int k = 0; k < 8; k++) w |= uint32_t(val_of(vdr(bits_of(0, 4)), 0, 4)) << (4 * k);
    return w;
  };
  uint32_t h = word();
  hub_m = h & 0xFF;
  hub_n = (h >> 19) & 0xFF;
  hub_aw = 1;
  while ((1 << hub_aw) <= hub_n) hub_aw++;
  printf("enum: hub 0x%08X: %d nodes, hub IR %d, address bits %d\n", h, hub_n, hub_m, hub_aw);
  if (((h >> 8) & 0x7FF) != 110 || hub_n < 1 || hub_n > 16) {
    fail("enumeration: hub info word 0x%08X", h);
    return;
  }
  nodes.clear();
  for (int i = 0; i < hub_n; i++) {
    uint32_t w = word();
    Node n{i + 1, int((w >> 19) & 0xFF), int(w & 0xFF), w};
    nodes.push_back(n);
    printf("enum: node %d 0x%08X type %d instance %d\n", n.addr, w, n.type, n.inst);
  }
}

// ---------------------------------------------------------------- design configuration (script "cfg")
static int node_host[2] = {8, 0}, node_snap[2] = {8, 1}, node_status[2] = {9, 0};
static int probe_w = 128;
struct Field { std::string name; int lo, w; };
static std::vector<Field> fields;
static int frame_w = 288, status_w = 168, sync_w = 16, pad_w = 32;
static uint32_t link_magic = 0xFD2D, link_sync = 0xB5E7;
static int snap_hdr_w = 256, snap_req_w = 64;
static uint32_t snap_magic = 0xF1D6;
static std::vector<std::pair<int, int>> modes = {{32, 2}, {4, 1}, {1, 0}};   // steps per frame -> SW1:0
static int pause_sw = 4;    // SW bit pattern that pauses

static uint64_t field(const Bits &b, const char *name) {
  for (auto &f : fields)
    if (f.name == name) return val_of(b, size_t(f.lo), f.w);
  fail("probe field %s unknown", name);
  return 0;
}
static Bits read_probe() {
  vir(node_addr(node_status[0], node_status[1]), 0x2);
  return vdr(Bits(size_t(probe_w), 0));
}
static void print_probe(const char *label, const Bits &b) {
  printf("status %s:", label);
  for (auto &f : fields) printf(" %s=0x%llx", f.name.c_str(), (unsigned long long)val_of(b, size_t(f.lo), f.w));
  printf(" led=0x%02x i2c_writes=%u i2c_naks=%u pclk=%llu\n", top->led, top->i2c_writes, top->i2c_naks,
         (unsigned long long)pclk_cycles);
}

// ---------------------------------------------------------------- host link (rtl/host_if.sv, host_jtag.tcl)
static uint32_t frames_sent = 0;
static int frame_bit(const std::string &hex, int i) {
  int pos = int(hex.size()) - 1 - i / 4;
  if (pos < 0) return 0;
  int d = std::stoi(hex.substr(size_t(pos), 1), nullptr, 16);
  return (d >> (i % 4)) & 1;
}
static void cmd_host(const std::vector<std::string> &frames) {
  Bits in;
  for (int i = 0; i < sync_w; i++) in.push_back((link_sync >> i) & 1);
  for (auto &f : frames)
    for (int i = 0; i < frame_w; i++) in.push_back(uint8_t(frame_bit(f, i)));
  in.insert(in.end(), size_t(pad_w), 0);
  vir(node_addr(node_host[0], node_host[1]), 1);
  Bits out = vdr(in);
  uint32_t magic = uint32_t(val_of(out, 0, 16)), count = uint32_t(val_of(out, 16, 16));
  printf("host: %zu frames, status magic=%04x count=%u build_id=%08llx ddr_status=%04llx\n", frames.size(), magic,
         count, (unsigned long long)val_of(out, 104, 32), (unsigned long long)val_of(out, 136, 16));
  if (magic != link_magic || count != (frames_sent & 0xFFFF))
    fail("host link status: magic %04x count %u, expected %04x %u", magic, count, link_magic, frames_sent & 0xFFFF);
  frames_sent += uint32_t(frames.size());
  run_pclk(16);
}

// ---------------------------------------------------------------- snapshots (rtl/snap.sv)
static uint32_t snaps_taken = 0;
static void cmd_snap(const std::string &path, int ir) {
  int a = node_addr(node_snap[0], node_snap[1]);
  vir(a, uint32_t(ir));
  vdr(Bits(size_t(snap_req_w), 0));
  vir(a, 1);
  if (hir != USER0) tap_ir(USER0);
  dr_begin();
  Bits r = dr_shift(Bits(size_t(snap_hdr_w), 0), false);
  uint32_t nx = uint32_t(val_of(r, 96, 16)), ny = uint32_t(val_of(r, 112, 16));
  if (nx > 1024 || ny > 1024) nx = ny = 0;
  Bits body = dr_shift(Bits(size_t(nx) * ny * 8, 0), true);   // the scan ends with the last byte
  dr_end();
  r.insert(r.end(), body.begin(), body.end());
  snaps_taken++;
  uint32_t magic = uint32_t(val_of(r, 0, 16)), seq = uint32_t(val_of(r, 16, 8)), pend = r[24], half = r[25];
  printf("snap %s: magic=%04x seq=%u pending=%u half=%u nx=%u ny=%u step=%llu\n", path.c_str(), magic, seq, pend,
         half, nx, ny, (unsigned long long)val_of(r, 32, 32));
  if (magic != snap_magic || seq != (snaps_taken & 0xFF) || pend || nx < 64 || ny < 1 || int(half) != (ir == 3))
    fail("snapshot header: magic %04x seq %u pending %u nx %u ny %u half %u", magic, seq, pend, nx, ny, half);
  std::vector<uint8_t> bytes((r.size() + 7) / 8, 0);
  for (size_t i = 0; i < r.size(); i++)
    if (r[i]) bytes[i / 8] |= uint8_t(1u << (i % 8));
  FILE *f = fopen(path.c_str(), "wb");
  fwrite(bytes.data(), 1, bytes.size(), f);
  fclose(f);
}

// ---------------------------------------------------------------- stepping through the switches
static uint64_t steps_total = 0;     // steps run since the start, across clears (the events' clock)
static uint32_t expect_count = 0;    // the core's step_count as it should be
// Idle: the DDR state machine's idle code (ddr_status, commits with the HPS),
// or, for a probe without one (8703173: `cfg idle count_stable`), a step count
// that does not move over 3000 pixel clocks (a step takes about 1,030).
static int idle_rule = 0;   // 0 ddr_status, 1 count_stable
static bool core_idle(Bits *pb = nullptr) {
  Bits b = read_probe();
  if (idle_rule == 1) {
    uint64_t c0 = field(b, "step_count");
    run_pclk(3000);
    b = read_probe();
    if (pb) *pb = b;
    return field(b, "step_count") == c0;
  }
  if (pb) *pb = b;
  return (field(b, "ddr_status") & 15) == 5;
}
static bool wait_idle(uint64_t max_pclk = 10000000) {
  // Poll the probe until the core is idle twice, 2000 pixel clocks apart.
  uint64_t end = pclk_cycles + max_pclk;
  int quiet = 0;
  while (quiet < 2) {
    if (pclk_cycles > end) {
      fail("core not idle after %llu pixel clocks", (unsigned long long)max_pclk);
      return false;
    }
    quiet = core_idle() ? quiet + 1 : 0;
    run_pclk(2000);
  }
  return true;
}
static void wait_vs_rise() {
  uint64_t v = vs_rises;
  run_until([&] { return vs_rises > v; }, 3000000, "a vertical sync");
}
static void cmd_steps(uint64_t n) {
  if (!n) return;
  wait_idle();
  Bits b = read_probe();
  uint32_t c0 = uint32_t(field(b, "step_count"));
  if (c0 != expect_count) fail("step_count %u before stepping, expected %u", c0, expect_count);
  // Frames of 32, then 4, then 1 step: the budget is loaded at the start of
  // each vertical blank; switch changes are made just after vsync rises,
  // about five lines later, so they act on the next frame's budget.
  std::vector<int> plan;
  uint64_t left = n;
  for (auto &m : modes)
    while (left >= uint64_t(m.first)) {
      plan.push_back(m.second);
      left -= uint64_t(m.first);
    }
  uint8_t keep = top->sw & 8;   // SW3 (display gain) stays as set
  for (int sw : plan) {
    wait_vs_rise();
    top->sw = uint8_t(keep | sw);
  }
  wait_vs_rise();
  if (idle_rule == 1) {
    // 8703173: SW2 stops stepping at once (later commits finish the frame's
    // budget), and this frame's budget is already loaded: pause only once the
    // granted steps are done.
    uint64_t end = pclk_cycles + 1000000;
    while (uint32_t(field(read_probe(), "step_count")) != uint32_t(expect_count + n) && pclk_cycles < end)
      run_pclk(2000);
  }
  top->sw = uint8_t(keep | pause_sw);
  wait_idle();
  b = read_probe();
  uint32_t c1 = uint32_t(field(b, "step_count"));
  expect_count += uint32_t(n);
  steps_total += n;
  printf("steps: +%llu in %zu video frames -> step_count %u (total %llu, pclk %llu)\n", (unsigned long long)n,
         plan.size(), c1, (unsigned long long)steps_total, (unsigned long long)pclk_cycles);
  if (c1 != expect_count) fail("step_count %u after stepping, expected %u", c1, expect_count);
}

// ---------------------------------------------------------------- HDMI capture
static std::vector<uint8_t> img;
static bool cap_on = false, cap_vs = false;
static int vs_cycles = 0;
static void hdmi_sample() {
  if (!cap_on) return;
  if (top->hdmi_vs) { cap_vs = true; vs_cycles++; }
  // The data pins change on pclk's rising edge; HDMI_TX_CLK rises half a
  // period later, where the ADV7513 samples them.
  double ph = double(now_fs - pclk_rise_fs) / pll[0].period_fs;
  if (ph < 0.25 || ph > 0.75) fail("HDMI_TX_CLK rose %.3f periods after the pixel clock (expect about 0.5)", ph);
  if (cap_vs && top->hdmi_de && img.size() < 1280u * 720u * 3u) {
    if (img.empty()) printf("frame: first pixel at pixel clock %llu\n", (unsigned long long)pclk_cycles);
    img.push_back(uint8_t(top->hdmi_d >> 16));
    img.push_back(uint8_t(top->hdmi_d >> 8));
    img.push_back(uint8_t(top->hdmi_d));
  }
}
static void cmd_frame(const std::string &path) {
  img.clear();
  cap_vs = false;
  vs_cycles = 0;
  // From a rising vsync: count its length, then the next 720 active lines.
  on_hdmi = hdmi_sample;
  wait_vs_rise();
  cap_on = true;
  run_until([&] { return img.size() >= 1280u * 720u * 3u; }, 2000000, "a whole frame");
  cap_on = false;
  printf("frame %s: vsync high for %d HDMI_TX_CLK edges (expect %d)\n", path.c_str(), vs_cycles, 5 * 1650);
  if (vs_cycles != 5 * 1650) fail("vsync length %d", vs_cycles);
  FILE *f = fopen(path.c_str(), "wb");
  fprintf(f, "P6\n1280 720\n255\n");
  fwrite(img.data(), 1, img.size(), f);
  fclose(f);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  if (argc < 2) {
    fprintf(stderr, "usage: %s <script> [+ddr_stalls]\n", argv[0]);
    return 2;
  }
  std::ifstream in(argv[1]);
  if (!in) {
    fprintf(stderr, "cannot open %s\n", argv[1]);
    return 2;
  }
  top = new Vbs_top;
  clk50.period_fs = 20e6;
  clk50.on = true;
  tckc.period_fs = double(TCK_FS);
  top->key = 3;
  top->sw = uint8_t(pause_sw);
  top->hdmi_int = 1;
  top->tck = top->tms = top->tdi = 0;
  top->dump = 0;
  // Power-up: `locked` is low until the PLL locks, and an asynchronous clear
  // driven from it is level-sensitive in the device: active from power-up.
  // Verilator's two-state simulation has no x -> 0 transition at time 0, so
  // `locked` starts with a 1 -> 0 edge before any clock edge, which applies
  // every clear that low `locked` asserts (RTL `negedge locked`, a decoded
  // MISTRAL_FF's ACLR alike).
  top->pll_locked = 1;
  top->eval();
  top->pll_locked = 0;
  top->eval();
  std::string line;
  int lineno = 0;
  while (std::getline(in, line) && !(failed && getenv("BITSIM_KEEP_GOING") == nullptr)) {
    lineno++;
    std::istringstream ls(line);
    std::string cmd;
    if (!(ls >> cmd) || cmd[0] == '#') continue;
    if (cmd == "cfg") {
      std::string k;
      ls >> k;
      if (k == "node") {
        std::string role;
        int t, i;
        ls >> role >> t >> i;
        int *d = role == "host" ? node_host : role == "snap" ? node_snap : node_status;
        d[0] = t;
        d[1] = i;
      } else if (k == "probe_width") ls >> probe_w;
      else if (k == "field") {
        Field f;
        ls >> f.name >> f.lo >> f.w;
        fields.push_back(f);
      } else if (k == "modes") {
        modes.clear();
        int st, sw;
        while (ls >> st >> sw) modes.push_back({st, sw});
      } else if (k == "pause") ls >> pause_sw;
      else if (k == "host_link") ls >> frame_w >> status_w >> std::hex >> link_magic >> link_sync >> std::dec >> sync_w >> pad_w;
      else if (k == "snap") ls >> snap_hdr_w >> snap_req_w >> std::hex >> snap_magic;
      else if (k == "idle") {
        std::string r;
        ls >> r;
        idle_rule = r == "count_stable" ? 1 : 0;
      }
      else fail("script line %d: unknown cfg %s", lineno, k.c_str());
      top->sw = uint8_t(pause_sw);
      continue;
    }
    printf("> %s\n", line.c_str());
    fflush(stdout);
    if (cmd == "cycles") {
      uint64_t n;
      ls >> n;
      run_pclk(n);
    } else if (cmd == "enum") {
      cmd_enum();
    } else if (cmd == "wait_ready" && idle_rule == 1) {
      // No DDR: the PLL locks, the reset clears the fields; then idle.
      run_pclk(300000);
      wait_idle();
      print_probe("ready", read_probe());
    } else if (cmd == "wait_ready") {
      // DDR probe passed, maps loaded, the first clear pass done, idle.
      Bits b;
      uint64_t end = pclk_cycles + 6000000;   // ready after about 1 M pixel clocks
      while (true) {
        bool idle = core_idle(&b);
        uint64_t ds = field(b, "ddr_status");
        if (idle && (ds & 0x30) == 0x30 && field(b, "passes") >= 1) break;
        if (pclk_cycles > end) {
          print_probe("timeout", b);
          fail("core never became ready");
          break;
        }
        run_pclk(20000);
      }
      if (!failed) wait_idle();
      print_probe("ready", read_probe());
    } else if (cmd == "status") {
      std::string label;
      ls >> label;
      print_probe(label.c_str(), read_probe());
    } else if (cmd == "wait_field") {
      // wait_field <field> <value hex> <max pixel clocks>: poll the probe
      std::string f, v;
      uint64_t mx;
      ls >> f >> v >> mx;
      uint64_t want = std::stoull(v, nullptr, 16), end = pclk_cycles + mx;
      while (field(read_probe(), f.c_str()) != want && pclk_cycles < end) run_pclk(50000);
      printf("wait_field %s = 0x%llx: %s at pixel clock %llu\n", f.c_str(), (unsigned long long)want,
             pclk_cycles < end ? "reached" : "NOT reached", (unsigned long long)pclk_cycles);
      if (pclk_cycles >= end) fail("status field %s never became 0x%llx", f.c_str(), (unsigned long long)want);
    } else if (cmd == "expect") {
      // expect <field> <value>: a status probe field (hex)
      std::string f, v;
      ls >> f >> v;
      Bits b = read_probe();
      uint64_t got = field(b, f.c_str()), want = std::stoull(v, nullptr, 16);
      printf("expect %s = 0x%llx: 0x%llx %s\n", f.c_str(), (unsigned long long)want, (unsigned long long)got,
             got == want ? "ok" : "WRONG");
      if (got != want) fail("status field %s is 0x%llx, expected 0x%llx", f.c_str(), (unsigned long long)got,
                            (unsigned long long)want);
    } else if (cmd == "steps") {
      uint64_t n;
      ls >> n;
      cmd_steps(n);
    } else if (cmd == "host") {
      std::vector<std::string> fr;
      std::string h;
      while (ls >> h) fr.push_back(h);
      cmd_host(fr);
    } else if (cmd == "wait_idle") {
      wait_idle();
    } else if (cmd == "sync_count") {
      // After host frames: a scene change with clear or a new grid size
      // restarts the core's step count (the model does the same, and the
      // snapshot headers are checked against it by compare.py).
      Bits b = read_probe();
      uint32_t c = uint32_t(field(b, "step_count"));
      if (c != expect_count) printf("step_count restarts: %u (was %u)\n", c, expect_count);
      expect_count = c;
    } else if (cmd == "snap") {
      std::string path;
      int ir;
      ls >> path >> ir;
      cmd_snap(path, ir);
    } else if (cmd == "dump") {
      top->dump = 1;
      top->eval();
      top->dump = 0;
      top->eval();
      printf("dump: fields written (sim_fields.hex, or bs_dump's files)\n");
    } else if (cmd == "frame") {
      std::string path;
      ls >> path;
      cmd_frame(path);
    } else if (cmd == "key") {
      std::string k;
      ls >> k;
      top->key = uint8_t(std::stoi(k, nullptr, 2));
    } else if (cmd == "sw") {
      std::string k;
      ls >> k;
      top->sw = uint8_t(std::stoi(k, nullptr, 2));
    } else {
      fail("script line %d: unknown command %s", lineno, cmd.c_str());
    }
    fflush(stdout);
  }
  if (ref_edges_pll != ref_edges_pin)
    fail("the PLL's refclk saw %llu rising edges, the clock pin %llu", (unsigned long long)ref_edges_pll,
         (unsigned long long)ref_edges_pin);
  printf("end: %llu pixel clocks, %.3f ms simulated, %llu TCK cycles, led=0x%02x%s\n",
         (unsigned long long)pclk_cycles, now_fs / 1e12, (unsigned long long)tck_total, top->led,
         failed ? ", FAILED" : "");
  top->final();
  delete top;
  return failed ? 1 : 0;
}
