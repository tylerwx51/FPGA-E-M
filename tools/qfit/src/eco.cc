// qfit eco: apply an ECO (changed logic mapped by Yosys, plus its bindings to
// the base fit) to a decoded Quartus bitstream and write the patched one.
//
//   qfit eco <model> <base.rbf> <ba.qsf> <plan.txt> <netlist.txt> <out.rbf>
//
// netlist.txt is the Yosys-mapped ECO module (scripts/map2txt.py): Cyclone V
// cells MISTRAL_ALUT2..6, MISTRAL_NOT, MISTRAL_ALUT_ARITH and plain MISTRAL_FF.
// plan.txt (scripts/ecodiff.py) says where its ports attach to the base:
//   in  <port> ff x y alm half ff        output of a base register
//   clk <port> ff x y alm half ff        the clock of a base register's LAB
//   out <port> regsinks <sites>          take over every sink of these registers
//   out <port> bbsinks <inst> <sites>    ... only the sinks inside black box <inst>
//
// New logic goes into LABs the base leaves completely free, one LUT per ALM
// and carry chains in ALM order (continuing into the LAB below). Encodings
// are the inverse of the calibrated decoder (decode.cc).
#include "decode.h"
#include "eco.h"
#include "route.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <sstream>

namespace qfit {

namespace {

[[noreturn]] void fail(const std::string &m) {
  fprintf(stderr, "qfit eco: %s\n", m.c_str());
  exit(3);
}

struct NCell {
  std::string type, name;
  std::map<std::string, std::string> params, conn;
};

struct Netlist {
  std::vector<NCell> cells;
  std::map<std::string, std::pair<bool, std::string>> ports; // name -> (is output, signal)
};

Netlist read_netlist(const char *path) {
  std::ifstream f(path);
  if (!f)
    fail(std::string("cannot read ") + path);
  Netlist nl;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream s(line);
    std::string k;
    s >> k;
    if (k == "port") {
      std::string n, d, b;
      s >> n >> d >> b;
      nl.ports[n] = {d == "out", b};
    } else if (k == "cell") {
      NCell c;
      s >> c.type >> c.name;
      nl.cells.push_back(c);
    } else if (k == "param") {
      std::string n, v;
      s >> n >> v;
      nl.cells.back().params[n] = v;
    } else if (k == "conn") {
      std::string p, b;
      s >> p >> b;
      nl.cells.back().conn[p] = b;
    }
  }
  return nl;
}

bool is_const(const std::string &s) { return s == "0" || s == "1" || s == "x" || s == "z"; }

struct Site {
  int x, y, alm, half, ff;
};

Site parse_site(const std::string &s) {
  Site r;
  if (sscanf(s.c_str(), "%d,%d,%d,%d,%d", &r.x, &r.y, &r.alm, &r.half, &r.ff) != 5)
    fail("bad site " + s);
  return r;
}

std::string norm_quartus(const std::string &n) {
  std::string out, part;
  std::istringstream s(n);
  bool first = true;
  while (std::getline(s, part, '|')) {
    auto c = part.find(':');
    if (c != std::string::npos)
      part = part.substr(c + 1);
    if (!first)
      out += '.';
    out += part;
    first = false;
  }
  return out;
}

// Logical function of a cell, evaluated on its input signal values.
struct Func {
  int nin = 0;
  std::vector<std::string> ins; // signal per input (constants allowed)
  std::vector<uint8_t> tt;      // 2^nin entries
  uint8_t eval(const std::map<std::string, uint8_t> &v) const {
    int idx = 0;
    for (int i = 0; i < nin; i++) {
      uint8_t b;
      if (ins[i] == "1")
        b = 1;
      else if (is_const(ins[i]))
        b = 0;
      else
        b = v.at(ins[i]);
      idx |= b << i;
    }
    return tt[idx];
  }
};

Func lut_func(const NCell &c) {
  Func f;
  static const char *names[] = {"A", "B", "C", "D", "E", "F"};
  if (c.type == "MISTRAL_NOT") {
    f.nin = 1;
    f.ins = {c.conn.at("A")};
    f.tt = {1, 0};
    return f;
  }
  int n = c.type.back() - '0';
  f.nin = n;
  for (int i = 0; i < n; i++)
    f.ins.push_back(c.conn.count(names[i]) ? c.conn.at(names[i]) : std::string("0"));
  const std::string &lut = c.params.at("LUT");
  f.tt.resize(1 << n);
  for (int i = 0; i < (1 << n); i++)
    f.tt[i] = lut[lut.size() - 1 - i] == '1';
  return f;
}

// The two 4-input functions of an arithmetic cell: q0 = LUT0[{D0,C,B,A}],
// q1 = LUT1[{D1,C,B,A}]; SO/CO = q0 + !q1 + CI (Yosys alm_sim.v).
Func arith_func(const NCell &c, int which) {
  Func f;
  f.nin = 4;
  auto get = [&](const char *p) { return c.conn.count(p) ? c.conn.at(p) : std::string("0"); };
  f.ins = {get("A"), get("B"), get("C"), get(which ? "D1" : "D0")};
  const std::string &lut = c.params.at(which ? "LUT1" : "LUT0");
  f.tt.resize(16);
  for (int i = 0; i < 16; i++)
    f.tt[i] = lut[lut.size() - 1 - i] == '1';
  return f;
}

// Signals a function really depends on.
std::vector<std::string> support(const Func &f) {
  std::vector<std::string> sig;
  for (const auto &s : f.ins)
    if (!is_const(s) && std::find(sig.begin(), sig.end(), s) == sig.end())
      sig.push_back(s);
  std::vector<std::string> out;
  for (const auto &s : sig) {
    bool dep = false;
    for (int m = 0; m < (1 << sig.size()) && !dep; m++) {
      std::map<std::string, uint8_t> v0, v1;
      for (size_t i = 0; i < sig.size(); i++)
        v0[sig[i]] = v1[sig[i]] = (m >> i) & 1;
      v0[s] = 0;
      v1[s] = 1;
      dep = f.eval(v0) != f.eval(v1);
    }
    if (dep)
      out.push_back(s);
  }
  return out;
}

// Combinational outputs of a base ALM for physical pin values (decode.cc's
// Sim::eval_alm without the registers): comb top/bottom, sum top/bottom,
// carry out, share out.
void alm_comb(const Alm &A, const uint8_t ph[IN_COUNT], const uint8_t fbp[2], uint8_t ci, uint8_t shin, uint8_t out[6]) {
  auto lut = [&](int bit) -> uint8_t { return !((A.mask >> bit) & 1); };
  uint8_t pa = ph[IN_A], pb = ph[IN_B];
  uint8_t own_p[2] = {ph[IN_C], ph[IN_D]}, own_e[2] = {ph[IN_E0], ph[IN_E1]}, own_f[2] = {ph[IN_F0], ph[IN_F1]};
  uint8_t ta[2], ts[2], u[2], v[2];
  for (int h = 0; h < 2; h++) {
    switch (A.h[h].mode) {
    case 0: ta[h] = own_e[h]; ts[h] = h; break;            // E
    case 1: ta[h] = fbp[h]; ts[h] = h; break;              // FB
    case 2: ta[h] = own_p[1 - h]; ts[h] = own_e[h]; break; // PE
    case 3: ta[h] = own_p[1 - h]; ts[h] = fbp[h]; break;   // PFB
    default: ta[h] = 0; ts[h] = h; break;
    }
    int idx = 32 * h + (pa | pb << 1 | own_p[h] << 2 | ta[h] << 3);
    u[h] = lut(idx);
    v[h] = lut(idx + 16);
  }
  for (int h = 0; h < 2; h++)
    out[h] = own_f[h] ? v[ts[h]] : u[ts[h]];
  for (int h = 0; h < 2; h++) {
    int base = 32 * h + (pa | pb << 1 | own_p[h] << 2);
    uint8_t f0 = u[h], f2f = lut(base + 16 + (own_f[h] << 3));
    uint8_t op2 = A.share ? shin : !f2f;
    out[2 + h] = ci ^ f0 ^ op2;
    ci = (ci & f0) | (ci & op2) | (f0 & op2);
    shin = v[h];
  }
  out[4] = ci;
  out[5] = shin;
}

// True when no output of base ALM A depends on input pin `pin` (unrouted
// now, so it reads physical 0): routing a signal there changes nothing else.
bool pin_unused_by_logic(const Alm &A, int pin) {
  std::vector<int> var;
  for (int k = 0; k < IN_COUNT; k++)
    if (k != pin && A.in[k] >= 0)
      var.push_back(k);
  int nv = var.size() + 4; // + feedback x2, carry in, share in
  for (int m = 0; m < (1 << nv); m++) {
    uint8_t ph[IN_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0};
    for (size_t i = 0; i < var.size(); i++)
      ph[var[i]] = (m >> i) & 1;
    int b = var.size();
    uint8_t fbp[2] = {uint8_t((m >> b) & 1), uint8_t((m >> (b + 1)) & 1)};
    uint8_t ci = (m >> (b + 2)) & 1, sh = (m >> (b + 3)) & 1;
    uint8_t o0[6], o1[6];
    ph[pin] = 0;
    alm_comb(A, ph, fbp, ci, sh, o0);
    ph[pin] = 1;
    alm_comb(A, ph, fbp, ci, sh, o1);
    if (memcmp(o0, o1, 6))
      return false;
  }
  return true;
}

enum JobKind { J_LUT5, J_LUT6, J_ARITH };

struct EHalf {
  int cell = -1;                     // netlist cell (LUT or arith), -1 none
  Func f0, f2;                       // arith: q0 / q1; LUT: f0 only
  std::string out;                   // comb/sum signal
  std::string ff[2];                 // FF Q signals in this half ("" none)
  std::map<int, std::string> pin;    // AlmIn -> signal
  bool comb_out = false;
};

struct Job {
  JobKind kind;
  EHalf h[2];
  int lab = -1, alm = -1;            // placement (index into Design::labs)
  int chain = -1, chain_pos = -1;    // arithmetic: chain id and ALM index in it
  std::string clk;                   // clock port of its registers ("" none)
};

struct Chain {
  std::vector<int> jobs;             // ALMs in carry order
  int lab0 = -1;                     // first LAB (chain starts at ALM 0)
};

} // namespace

int cmd_eco(int argc, char **argv) {
  if (argc != 6) {
    fprintf(stderr, "usage: qfit eco <model> <base.rbf> <ba.qsf> <plan.txt> <netlist.txt> <out.rbf>\n");
    return 1;
  }
  auto t0 = std::chrono::steady_clock::now();
  auto secs = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  CV *cv = load_model(argv[0], argv[1]);
  Design d;
  d.decode(*cv);
  fprintf(stderr, "qfit eco: decoded base in %.1f s\n", secs());
  Netlist nl = read_netlist(argv[4]);

  std::map<CV::pos_t, int> lab_at;
  for (size_t i = 0; i < d.labs.size(); i++)
    lab_at[d.labs[i].pos] = i;
  auto alm_index = [&](int x, int y, int a) {
    auto it = lab_at.find(CV::xy2pos(x, y));
    if (it == lab_at.end())
      fail("no LAB at " + std::to_string(x) + "," + std::to_string(y));
    return d.labs[it->second].first_alm + a;
  };

  // ---------------------------------------------------------------- plan
  struct OutReq {
    std::string port, kind, inst;
    std::vector<Site> sites;
    bool inplace = false; // the planner allows rewiring the base register's D
    bool async = false;   // sinks are in another (JTAG) clock domain: no timing
  };
  int t_period = 0, t_slack = 0; // ps: tightest clock period, base worst slack
  std::vector<std::string> async_prefix; // hierarchy of JTAG-clocked logic
  std::map<std::string, Site> in_site, clk_site;
  std::vector<OutReq> outs;
  {
    std::ifstream f(argv[3]);
    if (!f)
      fail(std::string("cannot read ") + argv[3]);
    std::string line;
    while (std::getline(f, line)) {
      auto hash = line.find('#');
      if (hash != std::string::npos)
        line = line.substr(0, hash);
      std::istringstream s(line);
      std::string k, port;
      if (!(s >> k >> port))
        continue;
      if (k == "async") {
        async_prefix.push_back(port + ".");
        continue;
      }
      if (k == "timing") {
        t_period = atoi(port.c_str());
        s >> t_slack;
        continue;
      }
      if (k == "in" || k == "clk") {
        std::string ff;
        Site st;
        s >> ff >> st.x >> st.y >> st.alm >> st.half >> st.ff;
        (k == "in" ? in_site : clk_site)[port] = st;
      } else if (k == "out") {
        OutReq o;
        o.port = port;
        s >> o.kind;
        if (o.kind == "bbsinks")
          s >> o.inst;
        std::string w;
        while (s >> w)
          if (w == "inplace")
            o.inplace = true;
          else if (w == "async")
            o.async = true;
          else
            o.sites.push_back(parse_site(w));
        outs.push_back(o);
      }
    }
  }

  // Signals: what drives them.
  std::map<std::string, std::string> port_of_sig; // input port signal -> port
  for (auto &p : nl.ports)
    if (!p.second.first)
      port_of_sig[p.second.second] = p.first;

  // ---------------------------------------------------------------- base sources
  // A base register's output as a router source: the base net(s) its output
  // ports drive. Ports in LUT mode carry the LUT, not the register.
  auto ff_out_ports = [&](const Site &s) {
    std::vector<int> ports;
    if (s.ff == 0)
      ports = {s.half * 3 + 0};
    else
      ports = {s.half * 3 + 1, s.half * 3 + 2};
    return ports;
  };
  auto ff_nets = [&](const Site &s) {
    const Alm &A = d.alms[alm_index(s.x, s.y, s.alm)];
    std::vector<int> nets;
    for (int k : ff_out_ports(s))
      if (A.out[k] >= 0 && A.h[s.half].out_reg[k % 3])
        nets.push_back(A.out[k]);
    return nets;
  };

  Router router(*cv, d.pn);
  fprintf(stderr, "qfit eco: routing graph in %.1f s\n", secs());

  // ---------------------------------------------------------------- pack
  std::map<std::string, std::pair<int, std::string>> drv; // signal -> (cell, port)
  for (size_t i = 0; i < nl.cells.size(); i++)
    for (auto &c : nl.cells[i].conn) {
      const std::string &t = nl.cells[i].type;
      bool out = c.first == "Q" || (t == "MISTRAL_ALUT_ARITH" && (c.first == "SO" || c.first == "CO"));
      if (out && !is_const(c.second))
        drv[c.second] = {int(i), c.first};
    }
  std::map<std::string, std::vector<std::pair<int, std::string>>> users; // signal -> (cell, port)
  for (size_t i = 0; i < nl.cells.size(); i++)
    for (auto &c : nl.cells[i].conn) {
      const std::string &t = nl.cells[i].type;
      bool out = c.first == "Q" || (t == "MISTRAL_ALUT_ARITH" && (c.first == "SO" || c.first == "CO"));
      if (!out && !is_const(c.second))
        users[c.second].push_back({int(i), c.first});
    }
  std::set<std::string> port_out_sigs;
  for (auto &p : nl.ports)
    if (p.second.first)
      port_out_sigs.insert(p.second.second);

  // Changed registers that keep their base flip-flop: its D comes from the
  // packed-register path (an E/F pin) fed by the new logic, so its fan-out
  // and placement stay as Quartus made them. Needs a pin of that half no
  // logic depends on, no other register of the half on the pin path, and no
  // synchronous clear acting on it (or one that can be turned off).
  struct InPlace {
    Site s;
    int ai, pin;
    bool use_f, rip;
  };
  std::map<int, InPlace> inplace; // FF cell -> base site
  std::set<std::string> inplace_ports;
  for (auto &o : outs) {
    if (o.kind != "regsinks" || !o.inplace || o.sites.size() != 1)
      continue;
    const std::string &sig = nl.ports.at(o.port).second;
    auto dv = drv.find(sig);
    if (dv == drv.end() || nl.cells[dv->second.first].type != "MISTRAL_FF")
      continue;
    const NCell &ffc = nl.cells[dv->second.first];
    if (is_const(ffc.conn.at("DATAIN")))
      continue;
    const Site &st = o.sites[0];
    int ai = alm_index(st.x, st.y, st.alm);
    const Alm &A = d.alms[ai];
    const Lab &L = d.labs[ai / 10];
    if (A.ram)
      continue;
    int h = st.half, f = st.ff;
    const qfit::Half &H = A.h[h];
    // The half's other register only matters if something reads it: an
    // output port in register mode, or the LUT feedback.
    int f2 = 1 - f;
    bool other_used = (H.mode == 1 || H.mode == 3) && int(H.feedback_ff1) == f2;
    for (int k : f2 == 0 ? std::vector<int>{0} : std::vector<int>{1, 2})
      other_used |= A.out[h * 3 + k] >= 0 && H.out_reg[k];
    bool pk_own = H.pkreg[1 - f], pk_other = H.pkreg[f] && other_used;
    bool dbg = getenv("QFIT_DEBUG_INPLACE");
    auto why = [&](const char *r) {
      if (dbg)
        fprintf(stderr, "  not in place %s (%d,%d,%d,%d,%d): %s\n", o.port.c_str(), st.x, st.y, st.alm, st.half, st.ff, r);
    };
    if (pk_other || (L.sload_en && H.sload_en && other_used)) {
      why(pk_other ? "other register of the half uses the pin path" : "LAB load selects the pin path");
      continue;
    }
    if (!L.sclr_dis && !H.sclr_dis && H.sload_en) {
      why("synchronous clear shared with a load-enabled half");
      continue;
    }
    int pin_e = h ? IN_E1 : IN_E0, pin_f = h ? IN_F0 : IN_F1;
    int pin = -1;
    bool use_f = false, rip = false;
    if (pk_own) {
      int cand = H.ef_sel_f ? pin_f : pin_e;
      // The pin carries the old D; it may be re-driven if no LUT reads it.
      Alm B = A;
      B.in[cand] = -1;
      if (pin_unused_by_logic(B, cand)) {
        pin = cand;
        use_f = H.ef_sel_f;
        rip = A.in[cand] >= 0;
      }
    } else {
      for (int cand : {pin_e, pin_f})
        if (A.in[cand] < 0 && pin_unused_by_logic(A, cand)) {
          pin = cand;
          use_f = cand == pin_f;
          break;
        }
    }
    if (pin < 0) {
      why(pk_own ? "its pin also feeds LUT logic" : "no free E/F pin");
      continue;
    }
    inplace[dv->second.first] = {st, ai, pin, use_f, rip};
    inplace_ports.insert(o.port);
  }
  if (!inplace.empty())
    fprintf(stderr, "qfit eco: %zu changed registers stay in place (D rewired)\n", inplace.size());

  std::vector<Job> jobs;
  std::vector<Chain> chains;
  std::map<int, std::pair<int, int>> cell_half; // LUT/arith cell -> (job, half)

  // Carry chains.
  std::map<std::string, int> arith_by_ci;
  for (size_t i = 0; i < nl.cells.size(); i++)
    if (nl.cells[i].type == "MISTRAL_ALUT_ARITH")
      arith_by_ci[nl.cells[i].conn.at("CI")] = i;
  int fresh = 0;
  auto new_sig = [&]() { return "$qfit" + std::to_string(fresh++); };
  for (size_t i = 0; i < nl.cells.size(); i++) {
    const NCell &c = nl.cells[i];
    if (c.type != "MISTRAL_ALUT_ARITH")
      continue;
    const std::string &ci = c.conn.at("CI");
    auto dv = drv.find(ci);
    if (dv != drv.end() && nl.cells[dv->second.first].type == "MISTRAL_ALUT_ARITH" && dv->second.second == "CO")
      continue; // not a head
    std::vector<int> cells;
    // A carry-in other than 0 comes from an extra cell: carry = maj(0, s, s) = s.
    if (ci != "0" && ci != "x") {
      NCell h;
      h.type = "MISTRAL_ALUT_ARITH";
      h.name = "$qfit_carry_in";
      h.conn = {{"A", ci}, {"B", "0"}, {"C", "0"}, {"D0", "0"}, {"D1", "0"}, {"CI", "0"}, {"SO", new_sig()}};
      std::string co = new_sig();
      h.conn["CO"] = co;
      h.params["LUT0"] = "1010101010101010"; // q0 = A
      h.params["LUT1"] = "0101010101010101"; // q1 = !A, op2 = A
      nl.cells.push_back(h);
      cells.push_back(nl.cells.size() - 1);
      nl.cells[i].conn["CI"] = co;
    }
    for (int k = i;;) {
      cells.push_back(k);
      const std::string &co = nl.cells[k].conn.count("CO") ? nl.cells[k].conn.at("CO") : std::string("x");
      auto nx = arith_by_ci.find(co);
      if (nx != arith_by_ci.end() && !is_const(co)) {
        k = nx->second;
        continue;
      }
      // Carry-out used as a signal: an extra cell passes it out as its sum.
      bool used = !is_const(co) && (users.count(co) || port_out_sigs.count(co));
      if (used) {
        std::string inner = new_sig();
        nl.cells[k].conn["CO"] = inner;
        NCell t;
        t.type = "MISTRAL_ALUT_ARITH";
        t.name = "$qfit_carry_out";
        t.conn = {{"A", "0"}, {"B", "0"}, {"C", "0"}, {"D0", "0"}, {"D1", "0"}, {"CI", inner}, {"SO", co}, {"CO", "x"}};
        t.params["LUT0"] = "0000000000000000"; // q0 = 0
        t.params["LUT1"] = "1111111111111111"; // q1 = 1, op2 = 0: SO = CI
        nl.cells.push_back(t);
        cells.push_back(nl.cells.size() - 1);
        drv[co] = {int(nl.cells.size() - 1), "SO"};
      }
      break;
    }
    Chain ch;
    for (size_t p = 0; p < cells.size(); p += 2) {
      Job j;
      j.kind = J_ARITH;
      j.chain = chains.size();
      j.chain_pos = p / 2;
      for (int hh = 0; hh < 2 && p + hh < cells.size(); hh++) {
        int ci2 = cells[p + hh];
        j.h[hh].cell = ci2;
        j.h[hh].f0 = arith_func(nl.cells[ci2], 0);
        j.h[hh].f2 = arith_func(nl.cells[ci2], 1);
        j.h[hh].out = nl.cells[ci2].conn.count("SO") ? nl.cells[ci2].conn.at("SO") : "";
        cell_half[ci2] = {int(jobs.size()), hh};
      }
      ch.jobs.push_back(jobs.size());
      jobs.push_back(j);
    }
    chains.push_back(ch);
  }

  // LUTs, one per ALM.
  for (size_t i = 0; i < nl.cells.size(); i++) {
    const NCell &c = nl.cells[i];
    if (c.type.rfind("MISTRAL_ALUT", 0) != 0 && c.type != "MISTRAL_NOT")
      continue;
    if (c.type == "MISTRAL_ALUT_ARITH")
      continue;
    Job j;
    j.h[0].cell = i;
    j.h[0].f0 = lut_func(c);
    j.h[0].out = c.conn.at("Q");
    j.kind = support(j.h[0].f0).size() > 5 ? J_LUT6 : J_LUT5;
    cell_half[i] = {int(jobs.size()), 0};
    jobs.push_back(j);
  }
  auto passthrough = [&](const std::string &sig) {
    Job j;
    j.kind = J_LUT5;
    j.h[0].f0.nin = 1;
    j.h[0].f0.ins = {sig};
    j.h[0].f0.tt = {0, 1};
    j.h[0].out = new_sig();
    jobs.push_back(j);
    return int(jobs.size()) - 1;
  };

  // Registers go with the LUT or adder bit that computes their D.
  for (size_t i = 0; i < nl.cells.size(); i++) {
    const NCell &c = nl.cells[i];
    if (c.type != "MISTRAL_FF" || inplace.count(i))
      continue;
    auto want = [&](const char *p, const char *v) {
      if (c.conn.count(p) && c.conn.at(p) != v)
        fail(c.name + ": " + p + " is not constant " + v + " (enables/clears are folded into LUTs first)");
    };
    want("ENA", "1");
    want("SCLR", "0");
    want("SLOAD", "0");
    want("ACLR", "1");
    const std::string &ck = c.conn.at("CLK");
    if (!port_of_sig.count(ck) || !clk_site.count(port_of_sig[ck]))
      fail(c.name + ": clock is not a base clock");
    const std::string cp = port_of_sig[ck];
    const std::string &dsig = c.conn.at("DATAIN");
    const std::string &q = c.conn.at("Q");
    int job = -1, half = 0;
    auto dv = drv.find(dsig);
    if (dv != drv.end() && cell_half.count(dv->second.first)) {
      auto jh = cell_half[dv->second.first];
      EHalf &H = jobs[jh.first].h[jh.second];
      const std::string &jc = jobs[jh.first].clk;
      if ((H.ff[0].empty() || H.ff[1].empty()) && (jc.empty() || jc == cp)) {
        job = jh.first;
        half = jh.second;
      }
    }
    if (job < 0) {
      job = passthrough(dsig);
      half = 0;
    }
    EHalf &H = jobs[job].h[half];
    H.ff[H.ff[0].empty() ? 0 : 1] = q;
    jobs[job].clk = cp;
  }
  // One clock per chain (its LABs get one clock line).
  for (auto &ch : chains) {
    std::string ck;
    for (int ji : ch.jobs)
      if (!jobs[ji].clk.empty()) {
        if (!ck.empty() && ck != jobs[ji].clk)
          fail("a carry chain feeds registers on two clocks");
        ck = jobs[ji].clk;
      }
    for (int ji : ch.jobs)
      jobs[ji].clk = ck;
  }
  // Constant outputs need a LUT to drive them.
  std::map<std::string, std::string> const_sig;
  for (auto &p : nl.ports)
    if (p.second.first && is_const(p.second.second)) {
      std::string v = p.second.second == "1" ? "1" : "0";
      if (!const_sig.count(v)) {
        Job j;
        j.kind = J_LUT5;
        j.h[0].f0.nin = 0;
        j.h[0].f0.tt = {uint8_t(v == "1")};
        j.h[0].out = "$qfit_const" + v;
        jobs.push_back(j);
        const_sig[v] = j.h[0].out;
      }
      p.second.second = const_sig[v];
    }

  // Which comb outputs leave their ALM.
  for (auto &j : jobs)
    for (int hh = 0; hh < 2; hh++) {
      EHalf &H = j.h[hh];
      if (H.out.empty())
        continue;
      H.comb_out = users.count(H.out) || port_out_sigs.count(H.out) || H.out.rfind("$qfit_const", 0) == 0;
      if (users.count(H.out)) {
        // Users that are only this half's registers do not need the output.
        bool other = false;
        for (auto &u : users[H.out]) {
          const NCell &uc = nl.cells[u.first];
          if (uc.type == "MISTRAL_FF" && (uc.conn.at("Q") == H.ff[0] || uc.conn.at("Q") == H.ff[1]))
            continue;
          other = true;
        }
        H.comb_out = other || port_out_sigs.count(H.out) || H.out.rfind("$qfit_const", 0) == 0;
      }
      if (H.comb_out && !H.ff[1].empty())
        fail("a half needs its LUT output and two registers");
    }

  // ---------------------------------------------------------------- pins
  // Arithmetic halves: q0-only signals on own E, q1-only on own F, shared
  // ones on own C/D, then the A/B pins both halves share.
  for (auto &j : jobs) {
    if (j.kind == J_ARITH) {
      std::map<int, std::string> shared; // IN_A/IN_B -> signal
      for (int hh = 0; hh < 2; hh++) {
        EHalf &H = j.h[hh];
        if (H.cell < 0)
          continue;
        auto s0 = support(H.f0), s2 = support(H.f2);
        std::vector<std::string> only0, only2, both;
        for (auto &s : s0)
          (std::find(s2.begin(), s2.end(), s) != s2.end() ? both : only0).push_back(s);
        for (auto &s : s2)
          if (std::find(s0.begin(), s0.end(), s) == s0.end())
            only2.push_back(s);
        int pin_e = hh ? IN_E1 : IN_E0, pin_f = hh ? IN_F1 : IN_F0, pin_p = hh ? IN_D : IN_C;
        auto place_shared = [&](const std::string &s) {
          for (int p : {IN_A, IN_B}) {
            if (!shared.count(p) || shared[p] == s) {
              shared[p] = s;
              H.pin[p] = s;
              return;
            }
          }
          fail("arithmetic ALM needs more shared inputs than A and B");
        };
        if (only0.size() > 0)
          H.pin[pin_e] = only0[0];
        if (only2.size() > 0)
          H.pin[pin_f] = only2[0];
        std::vector<std::string> rest(both);
        for (size_t k = 1; k < only0.size(); k++)
          rest.push_back(only0[k]);
        for (size_t k = 1; k < only2.size(); k++)
          rest.push_back(only2[k]);
        if (!rest.empty()) {
          H.pin[pin_p] = rest[0];
          for (size_t k = 1; k < rest.size(); k++)
            place_shared(rest[k]);
        }
      }
    } else {
      EHalf &H = j.h[0];
      auto s = support(H.f0);
      static const int p5[] = {IN_A, IN_B, IN_C, IN_E0, IN_F0};
      static const int p6[] = {IN_A, IN_B, IN_C, IN_D, IN_E0, IN_F0};
      for (size_t k = 0; k < s.size(); k++)
        H.pin[j.kind == J_LUT6 ? p6[k] : p5[k]] = s[k];
    }
  }

  // ---------------------------------------------------------------- clock
  // Each clock port: the base net on the reference register's LAB clock
  // input, and whether that LAB inverts it.
  struct ClkInfo {
    int net = -1;
    bool inv = false;
  };
  std::map<std::string, ClkInfo> clk_info;
  for (auto &kv : clk_site) {
    const Site &s = kv.second;
    int ai = alm_index(s.x, s.y, s.alm);
    const Alm &A = d.alms[ai];
    const Lab &L = d.labs[ai / 10];
    int hc = s.half ^ s.ff; // clk_half convention
    int sel = A.h[hc].clk_sel;
    if (!sel)
      fail("reference register has no clock");
    int k = sel - 1;
    bool selb = L.clk_inv[k]; // CLKk_SEL/INV are swapped (decode.h)
    ClkInfo ci;
    ci.inv = L.clk_b[k];
    if (selb ? L.clkb_din1 : L.clka_din0)
      fail("reference register is clocked from a DATAIN line");
    ci.net = L.clkin[selb ? 1 : 0];
    if (ci.net < 0)
      fail("reference LAB clock input is not routed");
    clk_info[kv.first] = ci;
  }

  // ---------------------------------------------------------------- place
  // Slots: every ALM of a LAB the base leaves completely free (qfit sets
  // its LAB-wide controls), and free ALMs inside used LABs. A job with
  // registers fits a used LAB only if one of its clock lines carries the
  // same clock with no enable and an async clear line is the inactive
  // global one; the LAB's sync clear/load do not reach registers fed from
  // their own LUT (decode.h). Each job goes as close as it can to the base
  // logic it connects to. Carry chains go into free LABs.
  auto alm_free = [&](const Alm &A) {
    for (int k = 0; k < IN_COUNT; k++)
      if (A.in[k] >= 0)
        return false;
    for (int k = 0; k < OUT_COUNT; k++)
      if (A.out[k] >= 0)
        return false;
    return true;
  };
  std::set<int> free_labs;
  std::vector<std::pair<int, int>> shared_slots; // (lab, alm) in used LABs
  for (size_t l = 0; l < d.labs.size(); l++) {
    const Lab &L = d.labs[l];
    if (L.bt != CV::LAB)
      continue;
    bool f = true;
    for (int a = 0; a < 10; a++)
      f &= alm_free(d.alms[L.first_alm + a]);
    for (int k = 0; k < 4; k++)
      f &= L.datain[k] < 0;
    for (int k = 0; k < 2; k++)
      f &= L.clkin[k] < 0;
    if (f) {
      free_labs.insert(l);
      continue;
    }
    for (int a = 0; a < 10; a++)
      if (alm_free(d.alms[L.first_alm + a]) && !d.alms[L.first_alm + a].arith)
        shared_slots.push_back({int(l), a});
  }
  // Clock line (0..2) and async clear line of used LAB l for clock port ck, or -1.
  auto lab_line = [&](int l, const std::string &ck, int &clr) {
    const Lab &L = d.labs[l];
    clr = L.aclr_global[0] ? 0 : L.aclr_global[1] ? 1 : -1;
    if (clr < 0)
      return -1;
    const ClkInfo &ci = clk_info.at(ck);
    for (int k = 0; k < 3; k++) {
      bool selb = L.clk_inv[k];
      if (L.en_en[k] || (selb ? L.clkb_din1 : L.clka_din0))
        continue;
      if (L.clkin[selb ? 1 : 0] == ci.net && L.clk_b[k] == ci.inv)
        return k;
    }
    return -1;
  };

  // Base endpoints of each job, for its target position.
  std::map<std::string, Site> sig_site;   // base source sites of signals
  for (auto &kv : in_site)
    sig_site[nl.ports.at(kv.first).second] = kv.second;
  for (auto &kv : inplace)
    sig_site[nl.cells[kv.first].conn.at("Q")] = kv.second.s;
  std::map<std::string, std::vector<Site>> sig_sinks; // base sink sites of signals
  for (auto &o : outs)
    for (auto &st : o.sites)
      sig_sinks[nl.ports.at(o.port).second].push_back(st);
  for (auto &kv : inplace)
    sig_sinks[nl.cells[kv.first].conn.at("DATAIN")].push_back(kv.second.s);
  std::map<std::string, int> sig_job; // produced by job
  for (size_t ji = 0; ji < jobs.size(); ji++)
    for (int hh = 0; hh < 2; hh++) {
      if (!jobs[ji].h[hh].out.empty())
        sig_job[jobs[ji].h[hh].out] = ji;
      for (int k = 0; k < 2; k++)
        if (!jobs[ji].h[hh].ff[k].empty())
          sig_job[jobs[ji].h[hh].ff[k]] = ji;
    }
  std::map<int, std::set<int>> job_nb; // neighbouring jobs
  for (size_t ji = 0; ji < jobs.size(); ji++)
    for (int hh = 0; hh < 2; hh++)
      for (auto &pv : jobs[ji].h[hh].pin) {
        auto it = sig_job.find(pv.second);
        if (it != sig_job.end() && it->second != int(ji)) {
          job_nb[ji].insert(it->second);
          job_nb[it->second].insert(ji);
        }
      }
  std::vector<double> tx(jobs.size(), -1), ty(jobs.size(), -1);
  double cx = 0, cy = 0;
  int cn = 0;
  for (size_t ji = 0; ji < jobs.size(); ji++) {
    double sx = 0, sy = 0;
    int n = 0;
    auto add = [&](const Site &st) {
      sx += st.x;
      sy += st.y;
      n++;
    };
    for (int hh = 0; hh < 2; hh++) {
      const EHalf &H = jobs[ji].h[hh];
      for (auto &pv : H.pin)
        if (sig_site.count(pv.second))
          add(sig_site[pv.second]);
      std::vector<std::string> outsig = {H.out, H.ff[0], H.ff[1]};
      for (auto &os : outsig)
        if (!os.empty() && sig_sinks.count(os))
          for (auto &st : sig_sinks[os])
            add(st);
    }
    if (n) {
      tx[ji] = sx / n;
      ty[ji] = sy / n;
      cx += tx[ji];
      cy += ty[ji];
      cn++;
    }
  }
  if (cn) {
    cx /= cn;
    cy /= cn;
  }
  // Jobs without base endpoints sit between their neighbours.
  for (int iter = 0; iter < 20; iter++)
    for (size_t ji = 0; ji < jobs.size(); ji++) {
      if (tx[ji] >= 0 && iter == 0)
        continue;
      double sx = 0, sy = 0;
      int n = 0;
      for (int nb : job_nb[ji])
        if (tx[nb] >= 0) {
          sx += tx[nb];
          sy += ty[nb];
          n++;
        }
      if (n && tx[ji] < 0) {
        tx[ji] = sx / n;
        ty[ji] = sy / n;
      }
    }
  for (size_t ji = 0; ji < jobs.size(); ji++)
    if (tx[ji] < 0) {
      tx[ji] = cx;
      ty[ji] = cy;
    }
  auto ldist = [&](int l, double x, double y) {
    return std::abs(CV::pos2x(d.labs[l].pos) - x) + std::abs(CV::pos2y(d.labs[l].pos) - y);
  };

  std::map<int, std::vector<int>> lab_alms; // LABs with new logic -> job per ALM (-1 free)
  std::map<int, std::string> lab_clk;       // fresh LAB -> clock port ("" none yet)
  std::set<int> fresh_labs;                 // LABs qfit configures entirely
  std::vector<int> job_line(jobs.size(), 0), job_clr(jobs.size(), 0);
  auto take_lab = [&](int l) {
    free_labs.erase(l);
    lab_alms[l].assign(10, -1);
    lab_clk[l] = "";
    fresh_labs.insert(l);
  };
  for (size_t c = 0; c < chains.size(); c++) {
    int n = chains[c].jobs.size();
    int nlabs = (n + 9) / 10;
    double gx = 0, gy = 0;
    for (int ji : chains[c].jobs) {
      gx += tx[ji];
      gy += ty[ji];
    }
    gx /= n;
    gy /= n;
    int best = -1;
    double bd = 1e9;
    for (int l : free_labs) {
      int x = CV::pos2x(d.labs[l].pos), y = CV::pos2y(d.labs[l].pos);
      bool ok = true;
      for (int k = 1; k < nlabs && ok; k++) {
        auto it = lab_at.find(CV::xy2pos(x, y - k));
        ok = it != lab_at.end() && free_labs.count(it->second);
      }
      if (ok && ldist(l, gx, gy) < bd) {
        bd = ldist(l, gx, gy);
        best = l;
      }
    }
    if (best < 0)
      fail("no free LAB column for a " + std::to_string(n) + "-ALM carry chain");
    int x = CV::pos2x(d.labs[best].pos), y = CV::pos2y(d.labs[best].pos);
    chains[c].lab0 = best;
    for (int k = 0; k < nlabs; k++) {
      int l = lab_at[CV::xy2pos(x, y - k)];
      take_lab(l);
      lab_clk[l] = jobs[chains[c].jobs[0]].clk;
    }
    for (int p = 0; p < n; p++) {
      int l = lab_at[CV::xy2pos(x, y - p / 10)];
      jobs[chains[c].jobs[p]].lab = l;
      jobs[chains[c].jobs[p]].alm = p % 10;
      lab_alms[l][p % 10] = chains[c].jobs[p];
    }
  }
  // Remaining jobs, those with base endpoints first.
  std::vector<int> order;
  for (size_t ji = 0; ji < jobs.size(); ji++)
    if (jobs[ji].lab < 0)
      order.push_back(ji);
  std::set<std::pair<int, int>> used_shared;
  for (int ji : order) {
    Job &j = jobs[ji];
    int bl = -1, ba = -1, bline = 0, bclr = 0;
    double bd = 1e9;
    // Shared slots in used LABs.
    for (auto &sl : shared_slots) {
      if (used_shared.count(sl))
        continue;
      double dd = ldist(sl.first, tx[ji], ty[ji]);
      if (dd >= bd)
        continue;
      int line = 0, clr = 0;
      if (!j.clk.empty()) {
        line = lab_line(sl.first, j.clk, clr);
        if (line < 0)
          continue;
      }
      bd = dd;
      bl = sl.first;
      ba = sl.second;
      bline = line;
      bclr = clr;
    }
    // ALMs left in fresh LABs already taken.
    for (auto &kv : lab_alms) {
      if (!fresh_labs.count(kv.first))
        continue;
      if (!j.clk.empty() && !lab_clk[kv.first].empty() && lab_clk[kv.first] != j.clk)
        continue;
      double dd = ldist(kv.first, tx[ji], ty[ji]);
      if (dd >= bd)
        continue;
      for (int a = 0; a < 10; a++)
        if (kv.second[a] < 0) {
          bd = dd;
          bl = kv.first;
          ba = a;
          bline = 0;
          bclr = 0;
          break;
        }
    }
    // A new free LAB if it is closer still.
    int bf = -1;
    for (int l : free_labs)
      if (ldist(l, tx[ji], ty[ji]) < bd) {
        bd = ldist(l, tx[ji], ty[ji]);
        bf = l;
      }
    if (bf >= 0) {
      take_lab(bf);
      bl = bf;
      ba = 0;
      bline = 0;
      bclr = 0;
    }
    if (bl < 0)
      fail("no room for the new logic");
    j.lab = bl;
    j.alm = ba;
    job_line[ji] = bline;
    job_clr[ji] = bclr;
    if (!lab_alms.count(bl))
      lab_alms[bl].assign(10, -1);
    lab_alms[bl][ba] = ji;
    if (fresh_labs.count(bl)) {
      if (!j.clk.empty())
        lab_clk[bl] = j.clk;
    } else
      used_shared.insert({bl, ba});
  }
  {
    double far = 0;
    for (size_t ji = 0; ji < jobs.size(); ji++)
      far = std::max(far, ldist(jobs[ji].lab, tx[ji], ty[ji]));
    fprintf(stderr, "qfit eco: %zu ALMs: %zu in %zu free LABs, %zu in free ALMs of used LABs; %zu carry chains; "
                    "farthest %.0f LABs from its target\n",
            jobs.size(), jobs.size() - used_shared.size(), fresh_labs.size(), used_shared.size(), chains.size(), far);
  }

  // ---------------------------------------------------------------- encode
  auto bt = CV::LAB;
  for (auto &kv : lab_alms) {
    if (!fresh_labs.count(kv.first))
      continue; // a used LAB keeps its LAB-wide settings
    CV::pos_t pos = d.labs[kv.first].pos;
    cv->bmux_m_set(bt, pos, CV::ACLR0_SEL, 0, CV::ACLR0);
    cv->bmux_b_set(bt, pos, CV::EN0_EN, 0, false);
    cv->bmux_b_set(bt, pos, CV::SCLR_DIS, 0, true);
    cv->bmux_b_set(bt, pos, CV::SLOAD_EN, 0, false);
    const std::string &ck = lab_clk[kv.first];
    if (!ck.empty()) {
      cv->bmux_m_set(bt, pos, CV::CLK0_SEL, 0, clk_info[ck].inv ? CV::CLKB : CV::CLKA);
      cv->bmux_b_set(bt, pos, CV::CLK0_INV, 0, false);
    }
  }
  for (auto &c : chains) {
    int n = c.jobs.size();
    int x = CV::pos2x(d.labs[c.lab0].pos), y = CV::pos2y(d.labs[c.lab0].pos);
    for (int p = 1; p < n; p++) {
      CV::pos_t pos = CV::xy2pos(x, y - p / 10);
      if (p % 10 == 0)
        cv->bmux_b_set(bt, pos, CV::TTO_DIS, 0, true);
      if (p % 10 == 5)
        cv->bmux_b_set(bt, pos, CV::BTO_DIS, 0, true);
    }
  }
  for (auto &j : jobs) {
    CV::pos_t pos = d.labs[j.lab].pos;
    int a = j.alm;
    uint64_t mask = 0;
    auto setbit = [&](int bit, uint8_t logical) {
      if (!logical) // stored complemented (lut_out_inv)
        mask |= uint64_t(1) << bit;
    };
    auto value_of = [&](const EHalf &H, int pin, int phys) -> std::pair<std::string, uint8_t> {
      auto it = H.pin.find(pin);
      if (it == H.pin.end())
        return {"", 0};
      return {it->second, uint8_t(!phys)}; // inputs are complemented (lut_in_inv)
    };
    if (j.kind == J_ARITH) {
      cv->bmux_m_set(bt, pos, CV::ARITH_SEL, a, CV::ADDER);
      cv->bmux_m_set(bt, pos, CV::TMODE, a, CV::E_0);
      cv->bmux_m_set(bt, pos, CV::BMODE, a, CV::E_1);
      for (int hh = 0; hh < 2; hh++) {
        const EHalf &H = j.h[hh];
        if (H.cell < 0) {
          // Unused half at the chain end: q0 = 0, op2 = 0 keeps nothing alive.
          for (int i = 0; i < 16; i++) {
            setbit(32 * hh + i, 0);
            setbit(32 * hh + 16 + i, 1);
          }
          continue;
        }
        int pp = hh ? IN_D : IN_C, pe = hh ? IN_E1 : IN_E0, pf = hh ? IN_F1 : IN_F0;
        for (int idx = 0; idx < 16; idx++) {
          int fa = idx & 1, fb = (idx >> 1) & 1, fp = (idx >> 2) & 1, f4 = (idx >> 3) & 1;
          std::map<std::string, uint8_t> v0, v2;
          for (auto pv : {value_of(H, IN_A, fa), value_of(H, IN_B, fb), value_of(H, pp, fp)}) {
            if (!pv.first.empty()) {
              v0[pv.first] = pv.second;
              v2[pv.first] = pv.second;
            }
          }
          auto e = value_of(H, pe, f4), f = value_of(H, pf, f4);
          if (!e.first.empty())
            v0[e.first] = e.second;
          if (!f.first.empty())
            v2[f.first] = f.second;
          // Signals not on a pin do not matter (outside the support).
          for (auto &s : H.f0.ins)
            if (!is_const(s) && !v0.count(s))
              v0[s] = 0;
          for (auto &s : H.f2.ins)
            if (!is_const(s) && !v2.count(s))
              v2[s] = 0;
          setbit(32 * hh + idx, H.f0.eval(v0));      // f0 = q0
          setbit(32 * hh + 16 + idx, H.f2.eval(v2)); // f2 = q1, op2 = !q1
        }
      }
    } else {
      cv->bmux_m_set(bt, pos, CV::ARITH_SEL, a, CV::LUT);
      const EHalf &H = j.h[0];
      if (j.kind == J_LUT5) {
        cv->bmux_m_set(bt, pos, CV::TMODE, a, CV::E_0);
        for (int pfv = 0; pfv < 2; pfv++)
          for (int idx = 0; idx < 16; idx++) {
            std::map<std::string, uint8_t> v;
            for (auto pv : {value_of(H, IN_A, idx & 1), value_of(H, IN_B, (idx >> 1) & 1),
                            value_of(H, IN_C, (idx >> 2) & 1), value_of(H, IN_E0, (idx >> 3) & 1),
                            value_of(H, IN_F0, pfv)})
              if (!pv.first.empty())
                v[pv.first] = pv.second;
            for (auto &s : H.f0.ins)
              if (!is_const(s) && !v.count(s))
                v[s] = 0;
            setbit(16 * pfv + idx, H.f0.eval(v));
          }
      } else {
        cv->bmux_m_set(bt, pos, CV::TMODE, a, CV::D_E);
        cv->bmux_m_set(bt, pos, CV::BMODE, a, CV::C_E);
        for (int pair = 0; pair < 2; pair++)
          for (int pfv = 0; pfv < 2; pfv++)
            for (int idx = 0; idx < 16; idx++) {
              int pa = idx & 1, pb = (idx >> 1) & 1, p2 = (idx >> 2) & 1, p3 = (idx >> 3) & 1;
              int pc = pair ? p3 : p2, pd = pair ? p2 : p3;
              std::map<std::string, uint8_t> v;
              for (auto pv : {value_of(H, IN_A, pa), value_of(H, IN_B, pb), value_of(H, IN_C, pc),
                              value_of(H, IN_D, pd), value_of(H, IN_E0, pair), value_of(H, IN_F0, pfv)})
                if (!pv.first.empty())
                  v[pv.first] = pv.second;
              for (auto &s : H.f0.ins)
                if (!is_const(s) && !v.count(s))
                  v[s] = 0;
              setbit(32 * pair + 16 * pfv + idx, H.f0.eval(v));
            }
      }
    }
    cv->bmux_r_set(bt, pos, CV::LUT_MASK, a, mask);
    bool any_ff = false;
    for (int hh = 0; hh < 2; hh++) {
      const EHalf &H = j.h[hh];
      any_ff |= !H.ff[0].empty() || !H.ff[1].empty();
      static const CV::bmux_type_t dff1[2] = {CV::TDFF1, CV::BDFF1}, dff1l[2] = {CV::TDFF1L, CV::BDFF1L};
      if (H.comb_out) {
        cv->bmux_m_set(bt, pos, dff1[hh], a, CV::NLUT);
        cv->bmux_m_set(bt, pos, dff1l[hh], a, CV::NLUT);
      }
      cv->bmux_b_set(bt, pos, hh ? CV::BSCLR_DIS : CV::TSCLR_DIS, a, true);
    }
    // Free ALMs of used LABs may carry Quartus leftovers: back to plain registers.
    cv->bmux_b_set(bt, pos, CV::TPKREG0, a, false);
    cv->bmux_b_set(bt, pos, CV::TPKREG1, a, false);
    cv->bmux_b_set(bt, pos, CV::BPKREG0, a, false);
    cv->bmux_b_set(bt, pos, CV::BPKREG1, a, false);
    cv->bmux_b_set(bt, pos, CV::TSLOAD_EN, a, false);
    cv->bmux_b_set(bt, pos, CV::BSLOAD_EN, a, false);
    cv->bmux_b_set(bt, pos, CV::SHARE, a, false);
    if (any_ff) {
      static const CV::bmux_type_t lines[3] = {CV::CLK0, CV::CLK1, CV::CLK2};
      int ji = &j - &jobs[0];
      cv->bmux_m_set(bt, pos, CV::TCLK_SEL, a, lines[job_line[ji]]);
      cv->bmux_m_set(bt, pos, CV::BCLK_SEL, a, lines[job_line[ji]]);
      cv->bmux_b_set(bt, pos, CV::TCLR_SEL, a, job_clr[ji] == 1);
      cv->bmux_b_set(bt, pos, CV::BCLR_SEL, a, job_clr[ji] == 1);
    }
  }

  // ---------------------------------------------------------------- nets
  // Router net for every signal: new ALM outputs, or base nets for leaves.
  std::map<std::string, int> sig_net;
  static const CV::port_type_t outp[6] = {CV::FFT0, CV::FFT1, CV::FFT1L, CV::FFB0, CV::FFB1, CV::FFB1L};
  auto out_rnode = [&](const Job &j, int port) {
    return cv->pnode_to_rnode(CV::pnode(bt, d.labs[j.lab].pos, outp[port], j.alm, -1));
  };
  for (auto &j : jobs)
    for (int hh = 0; hh < 2; hh++) {
      const EHalf &H = j.h[hh];
      if (!H.ff[0].empty())
        sig_net[H.ff[0]] = router.new_net({out_rnode(j, hh * 3 + 0)});
      if (!H.ff[1].empty())
        sig_net[H.ff[1]] = router.new_net({out_rnode(j, hh * 3 + 1), out_rnode(j, hh * 3 + 2)});
      if (H.comb_out)
        sig_net[H.out] = router.new_net({out_rnode(j, hh * 3 + 1), out_rnode(j, hh * 3 + 2)});
    }
  // A base register as a source: its general-routing output (FFx0 / FFx1,
  // GIN) carrying the register. When Quartus left that output unused (the
  // register only feeds its own LAB through FFx1L), it is switched on.
  static const CV::bmux_type_t dff_mux[6] = {CV::TDFF0, CV::TDFF1, CV::TDFF1L, CV::BDFF0, CV::BDFF1, CV::BDFF1L};
  std::map<std::string, int> site_net;
  auto site_source = [&](const Site &s, const std::string &what) {
    std::string key = std::to_string(s.x) + "," + std::to_string(s.y) + "," + std::to_string(s.alm) + "," +
                      std::to_string(s.half) + "," + std::to_string(s.ff);
    if (!site_net.count(key)) {
      int ai = alm_index(s.x, s.y, s.alm);
      const Alm &A = d.alms[ai];
      int g = s.half * 3 + (s.ff ? 1 : 0);
      int net = -1;
      if (A.out[g] >= 0 && A.h[s.half].out_reg[g % 3])
        net = A.out[g];
      else if (A.out[g] < 0) {
        cv->bmux_m_set(A.bt, A.pos, dff_mux[g], A.idx, CV::REG);
        net = router.new_net({cv->pnode_to_rnode(CV::pnode(A.bt, A.pos, outp[g], A.idx, -1))});
      } else {
        auto nets = ff_nets(s);
        if (nets.empty())
          fail("base register for " + what + " has no usable output");
        net = nets[0];
      }
      site_net[key] = net;
    }
    return site_net[key];
  };
  for (auto &kv : in_site)
    sig_net[nl.ports.at(kv.first).second] = site_source(kv.second, kv.first);
  // Registers kept in place: their output is the base register's, their D
  // goes to the chosen pin, which now feeds the register.
  static const CV::bmux_type_t pkreg_mux[2][2] = {{CV::TPKREG0, CV::TPKREG1}, {CV::BPKREG0, CV::BPKREG1}};
  static const CV::port_type_t inpt[IN_COUNT] = {CV::A, CV::B, CV::C, CV::D, CV::E0, CV::F0, CV::E1, CV::F1};
  std::vector<std::pair<std::string, rnode_t>> inplace_conns;
  for (auto &kv : inplace) {
    const NCell &ffc = nl.cells[kv.first];
    const InPlace &ip = kv.second;
    const Alm &A = d.alms[ip.ai];
    const Lab &L = d.labs[ip.ai / 10];
    int h = ip.s.half, f = ip.s.ff;
    sig_net[ffc.conn.at("Q")] = site_source(ip.s, ffc.name);
    cv->bmux_b_set(A.bt, A.pos, pkreg_mux[h][1 - f], A.idx, true);
    cv->bmux_m_set(A.bt, A.pos, h ? CV::BEF_SEL : CV::TEF_SEL, A.idx, ip.use_f ? CV::F : CV::E);
    if (!L.sclr_dis && !A.h[h].sclr_dis)
      cv->bmux_b_set(A.bt, A.pos, h ? CV::BSCLR_DIS : CV::TSCLR_DIS, A.idx, true);
    rnode_t pr = cv->pnode_to_rnode(CV::pnode(A.bt, A.pos, inpt[ip.pin], A.idx, -1));
    if (ip.rip)
      router.rip_sink(pr);
    inplace_conns.push_back({ffc.conn.at("DATAIN"), pr});
  }

  // Sinks taken over from the base.
  std::map<std::string, std::string> site_name; // "x,y,N" -> normalised name
  bool need_names = !async_prefix.empty();
  for (auto &o : outs)
    need_names |= o.kind == "bbsinks";
  if (need_names) {
    std::ifstream f(argv[2]);
    std::string line;
    while (std::getline(f, line)) {
      int x, y, n;
      char kind[16], name[4096];
      if (sscanf(line.c_str(), "set_location_assignment %15[A-Z]_X%d_Y%d_N%d -to %4095[^\n]", kind, &x, &y, &n, name) != 5)
        continue;
      std::string nm = name;
      if (!nm.empty() && nm.front() == '"')
        nm = nm.substr(1, nm.size() - 2);
      site_name[std::to_string(x) + "," + std::to_string(y) + "," + std::to_string(n)] = norm_quartus(nm);
    }
  }
  auto consumers = [&](pnode_t p) {
    std::vector<std::string> names;
    if (!p)
      return names;
    auto b = CV::pn2bt(p);
    if (b != CV::LAB && b != CV::MLAB)
      return names;
    int x = CV::pn2x(p), y = CV::pn2y(p), bi = CV::pn2bi(p);
    std::vector<int> almsv;
    if (bi >= 0)
      almsv = {bi};
    else
      for (int a = 0; a < 10; a++)
        almsv.push_back(a);
    for (int a : almsv)
      for (int k = 0; k < 6; k++) {
        auto it = site_name.find(std::to_string(x) + "," + std::to_string(y) + "," + std::to_string(6 * a + k));
        if (it != site_name.end())
          names.push_back(it->second);
      }
    return names;
  };

  struct Conn {
    std::string sig;
    rnode_t sink;
    int old_delay = -1; // moved base sink: route delay from the old register; -1 otherwise
    bool async = false;
  };
  std::vector<Conn> conns;
  size_t ripped = 0;
  for (auto &o : outs) {
    if (inplace_ports.count(o.port))
      continue;
    const std::string &sig = nl.ports.at(o.port).second;
    std::string prefix = o.inst + ".";
    for (auto &s : o.sites)
      for (int n : ff_nets(s)) {
        const PhysNet &N = d.pn.nets[n];
        for (size_t k = 0; k < N.sinks.size(); k++) {
          if (o.kind == "bbsinks") {
            auto names = consumers(N.sink_ports[k]);
            int in = 0;
            for (auto &nm : names)
              in += nm.rfind(prefix, 0) == 0;
            if (in == 0)
              continue;
            if (in != int(names.size()))
              fail("sink " + CV::pn2s(N.sink_ports[k]) + " feeds both " + o.inst + " and other logic");
          }
          if (!N.sink_ports[k])
            continue; // dangling wire, not an input
          bool async = o.async;
          if (!async && !async_prefix.empty()) {
            auto names = consumers(N.sink_ports[k]);
            int na = 0;
            for (auto &nm : names)
              for (auto &ap : async_prefix)
                if (nm.rfind(ap, 0) == 0) {
                  na++;
                  break;
                }
            async = !names.empty() && na == int(names.size());
          }
          conns.push_back({sig, N.sinks[k], router.path_delay(N.sinks[k]), async});
        }
      }
  }
  // Liveness: after the change, the replaced registers' outputs feed nothing,
  // so logic that only fed them (their old D cones) is dead and its inputs
  // need no new connection. Propagated backwards from block inputs outside
  // LABs (I/O, RAM, DSP, HPS, clock muxes). Conservative: an ALM's pins are
  // live when any of its outputs is.
  {
    std::set<int> dead_src; // nets driven by replaced registers
    for (auto &o : outs)
      if (o.kind == "regsinks")
        for (auto &st : o.sites)
          for (int n : ff_nets(st))
            dead_src.insert(n);
    std::vector<uint8_t> net_live(d.pn.nets.size(), 0), alm_live(d.alms.size(), 0);
    std::map<pnode_t, int> pin_alm; // ALM / LAB input pnode -> first ALM index (LAB pins: -1 - lab)
    std::vector<int> work;
    auto mark_alm = [&](int a) {
      if (alm_live[a])
        return;
      alm_live[a] = 1;
      const Alm &A = d.alms[a];
      for (int k = 0; k < IN_COUNT; k++)
        if (A.in[k] >= 0 && !net_live[A.in[k]]) {
          net_live[A.in[k]] = 1;
          work.push_back(A.in[k]);
        }
      const Lab &L = d.labs[a / 10];
      for (int k = 0; k < 4; k++)
        if (L.datain[k] >= 0 && !net_live[L.datain[k]]) {
          net_live[L.datain[k]] = 1;
          work.push_back(L.datain[k]);
        }
    };
    // Which ALM drives each net.
    std::vector<int> net_alm(d.pn.nets.size(), -1);
    for (size_t a = 0; a < d.alms.size(); a++)
      for (int k = 0; k < OUT_COUNT; k++)
        if (d.alms[a].out[k] >= 0)
          net_alm[d.alms[a].out[k]] = a;
    for (size_t n = 0; n < d.pn.nets.size(); n++) {
      if (dead_src.count(n))
        continue;
      for (pnode_t p : d.pn.nets[n].sink_ports) {
        if (!p)
          continue;
        auto b = CV::pn2bt(p);
        if (b != CV::LAB && b != CV::MLAB) {
          net_live[n] = 1;
          work.push_back(n);
          break;
        }
      }
    }
    while (!work.empty()) {
      int n = work.back();
      work.pop_back();
      if (net_alm[n] >= 0 && !dead_src.count(n))
        mark_alm(net_alm[n]);
    }
    // A net is live only if some live ALM reads it; recompute per moved sink.
    size_t skipped = 0;
    std::vector<Conn> keep;
    for (auto &c : conns) {
      pnode_t p = cv->rnode_to_pnode(c.sink);
      bool live = true;
      if (p && (CV::pn2bt(p) == CV::LAB || CV::pn2bt(p) == CV::MLAB)) {
        auto it = lab_at.find(CV::pn2p(p));
        if (it != lab_at.end()) {
          const Lab &L = d.labs[it->second];
          int bi = CV::pn2bi(p);
          live = false;
          if (bi >= 0)
            live = alm_live[L.first_alm + bi];
          else
            for (int a = 0; a < 10; a++)
              live |= bool(alm_live[L.first_alm + a]);
        }
      }
      if (live)
        keep.push_back(c);
      else
        skipped++;
    }
    conns.swap(keep);
    fprintf(stderr, "qfit eco: %zu base sinks feed only replaced logic, left as they are\n", skipped);
  }
  for (auto &c : conns) {
    router.rip_sink(c.sink);
    ripped++;
  }
  for (auto &ic : inplace_conns)
    conns.push_back({ic.first, ic.second});
  // Inputs of the new ALMs.
  static const CV::port_type_t inp[IN_COUNT] = {CV::A, CV::B, CV::C, CV::D, CV::E0, CV::F0, CV::E1, CV::F1};
  for (auto &j : jobs)
    for (int hh = 0; hh < 2; hh++)
      for (auto &pv : j.h[hh].pin)
        conns.push_back({pv.second, cv->pnode_to_rnode(CV::pnode(bt, d.labs[j.lab].pos, inp[pv.first], j.alm, -1))});
  // Clock into every new LAB.
  std::vector<std::pair<int, rnode_t>> clk_sinks;
  for (auto &kv : lab_alms)
    if (fresh_labs.count(kv.first) && !lab_clk[kv.first].empty())
      clk_sinks.push_back({clk_info[lab_clk[kv.first]].net,
                           cv->pnode_to_rnode(CV::pnode(bt, d.labs[kv.first].pos, CV::CLKIN, -1, 0))});

  // ---------------------------------------------------------------- route
  size_t ok = 0;
  std::string err;
  for (auto &kv : clk_info)
    router.protect(kv.second.net);
  for (size_t n = 0; n < d.pn.nets.size(); n++)
    if (d.clock_net[n])
      router.protect(n);
  for (auto &ct : clk_sinks) {
    if (!router.route(ct.first, ct.second, &err))
      fail("clock: " + err);
    ok++;
  }
  // Shared pins (A/B of arithmetic ALMs) appear once per half; route once.
  std::set<std::pair<std::string, rnode_t>> done;
  for (auto &c : conns) {
    if (!done.insert({c.sig, c.sink}).second)
      continue;
    auto it = sig_net.find(c.sig);
    if (it == sig_net.end())
      fail("signal " + c.sig + " has no source");
    if (!router.route(it->second, c.sink, &err))
      fail(err);
    ok++;
  }
  fprintf(stderr, "qfit eco: %zu connections routed (%zu base sinks moved, %zu base wires taken and re-routed), "
          "%zu wires added, %zu removed, %.1f s\n", ok, ripped, router.ripups, router.wires_added, router.wires_removed, secs());

  // ---------------------------------------------------------------- timing
  // Estimate with nextpnr-mistral's delays (1.1 V, 100 C): register to
  // register through the new logic must fit the clock period; a base sink
  // moved to a new driver may get later by no more than the base's worst
  // slack (Quartus only reports that, not each path's).
  {
    const int TCO = 731, MARGIN = 300;
    auto lut_d = [](int pin) {
      switch (pin) {
      case IN_A: return 605;
      case IN_B: return 583;
      case IN_C: return 510;
      case IN_D: return 512;
      case IN_E0: case IN_E1: return 400;
      default: return 97;
      }
    };
    auto ar_d = [](int pin, int h, bool co) {
      if (pin == IN_A) return co ? 1082 : 1342;
      if (pin == IN_B) return co ? 1062 : 1323;
      if (pin == (h ? IN_D : IN_C)) return co ? 813 : 927;
      if (pin == (h ? IN_E1 : IN_E0)) return co ? 866 : 887;
      return co ? 1198 : 785;
    };
    std::map<std::string, int> arr;
    for (auto &kv : sig_net)
      arr[kv.first] = TCO; // registers (new or base) and base leaves
    auto in_arr = [&](const Job &j, int pin, const std::string &sig) {
      auto it = arr.find(sig);
      int a = it == arr.end() ? TCO : it->second;
      rnode_t r = cv->pnode_to_rnode(CV::pnode(bt, d.labs[j.lab].pos, inp[pin], j.alm, -1));
      return a + router.path_delay(r);
    };
    std::vector<int> cout_arr(jobs.size(), 0);
    for (int iter = 0; iter < 2000; iter++) {
      bool changed = false;
      auto upd = [&](const std::string &sig, int v) {
        if (sig.empty())
          return;
        auto it = arr.find(sig);
        if (it == arr.end() || it->second < v) {
          arr[sig] = v;
          changed = true;
        }
      };
      for (size_t ji = 0; ji < jobs.size(); ji++) {
        const Job &j = jobs[ji];
        if (j.kind != J_ARITH) {
          int a = 0;
          for (auto &pv : j.h[0].pin)
            a = std::max(a, in_arr(j, pv.first, pv.second) + lut_d(pv.first));
          upd(j.h[0].out, a);
          continue;
        }
        int ci = 0;
        if (j.chain_pos > 0)
          ci = cout_arr[chains[j.chain].jobs[j.chain_pos - 1]];
        for (int hh = 0; hh < 2; hh++) {
          const EHalf &H = j.h[hh];
          if (H.cell < 0)
            continue;
          int so = ci + 368, co = ci + 35;
          for (auto &pv : H.pin) {
            int a = in_arr(j, pv.first, pv.second);
            so = std::max(so, a + ar_d(pv.first, hh, false));
            co = std::max(co, a + ar_d(pv.first, hh, true));
          }
          upd(H.out, so);
          ci = co;
        }
        if (cout_arr[ji] < ci) {
          cout_arr[ji] = ci;
          changed = true;
        }
      }
      if (!changed)
        break;
    }
    struct Viol {
      int slack;
      std::string what;
    };
    std::vector<Viol> v;
    int worst = 1 << 30;
    auto check = [&](int slack, const std::string &what) {
      worst = std::min(worst, slack);
      if (slack < 0)
        v.push_back({slack, what});
    };
    if (t_period > 0) {
      for (auto &j : jobs)
        for (int hh = 0; hh < 2; hh++)
          for (int k = 0; k < 2; k++)
            if (!j.h[hh].ff[k].empty())
              check(t_period - MARGIN - arr[j.h[hh].out], "register " + j.h[hh].ff[k] + " (D)");
      for (auto &kv : inplace) {
        const NCell &ffc = nl.cells[kv.first];
        const Alm &A = d.alms[kv.second.ai];
        rnode_t pr = cv->pnode_to_rnode(CV::pnode(A.bt, A.pos, inpt[kv.second.pin], A.idx, -1));
        check(t_period - MARGIN - arr[ffc.conn.at("DATAIN")] - router.path_delay(pr) - 100,
              "in-place register " + ffc.name);
      }
      for (auto &c : conns) {
        if (c.old_delay < 0 || c.async)
          continue;
        int now = arr[c.sig] + router.path_delay(c.sink);
        check(t_slack - MARGIN - (now - (TCO + c.old_delay)), "moved sink " + CV::rn2s(c.sink));
      }
      std::sort(v.begin(), v.end(), [](const Viol &a, const Viol &b) { return a.slack < b.slack; });
      fprintf(stderr, "qfit eco: timing estimate: worst margin %+d ps (%zu violations; period %d ps, base slack %d ps)\n",
              worst == (1 << 30) ? 0 : worst, v.size(), t_period, t_slack);
      for (size_t i = 0; i < v.size() && i < 5; i++)
        fprintf(stderr, "  %+6d ps  %s\n", v[i].slack, v[i].what.c_str());
      if (!v.empty() && !getenv("QFIT_IGNORE_TIMING"))
        fail("timing estimate fails; the change needs the full compile (QFIT_IGNORE_TIMING=1 overrides)");
    }
  }

  std::vector<uint8_t> out;
  cv->rbf_save(out);
  std::ofstream f(argv[5], std::ios::binary);
  f.write((const char *)out.data(), out.size());
  if (!f)
    fail(std::string("cannot write ") + argv[5]);

  // Report the placement for checking (qfit sim / alm).
  for (size_t ji = 0; ji < jobs.size(); ji++) {
    const Job &j = jobs[ji];
    for (int hh = 0; hh < 2; hh++)
      for (int k = 0; k < 2; k++)
        if (!j.h[hh].ff[k].empty())
          printf("ff %s %d %d %d %d %d\n", j.h[hh].ff[k].c_str(), CV::pos2x(d.labs[j.lab].pos),
                 CV::pos2y(d.labs[j.lab].pos), j.alm, hh, k);
  }
  delete cv;
  return 0;
}

} // namespace qfit
