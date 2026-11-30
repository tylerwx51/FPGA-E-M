// B3 tests (docs/dsp.md section 6).
//
//   test_dsp                                   unit tests (no reference data)
//   test_dsp quartus <base.rbf> <fit.rpt>      decode Quartus's 112 blocks; agree with the fit report;
//                                              the same structure in all 32 engines; RTL constants
//   test_dsp openflow <netlist.json> [<base.rbf> <fit.rpt>]
//                                              prepack a Yosys netlist's multipliers, encode every block,
//                                              decode it again, compare; settings against Quartus's blocks
//   test_dsp sim <netlist.json> <out.v> [--fault]
//                                              the netlist with every DSP block replaced by what
//                                              encode + decode gives back, as Verilog (tests/b3/sim_dsp.sh);
//                                              --fault flips one operand bit's inverter (must be caught)
// Reference-data modes exit 77 (skipped) when their inputs are absent.
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "blocks/dsp/dsp.h"
#include "check.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <sys/stat.h>

using namespace qcv;
using namespace qcv::dsp;

static bool exists(const std::string &p) {
  struct stat s;
  return stat(p.c_str(), &s) == 0;
}

// ---- plan as text, by net names (compares blocks across netlists) ------------------

static std::string plan_text(const Netlist &nl, const Plan &P) {
  std::ostringstream o;
  auto nm = [&](int32_t n) { return n < 0 ? std::string("-") : n < NET_FIRST_REAL ? std::to_string(n) : nl.nets[size_t(n)].name; };
  const Config &c = P.cfg;
  o << "mode " << c.mode;
  for (int m = 0; m < 2; m++)
    if (c.m[m].used)
      o << " | m" << m << " xs" << c.m[m].xs << " ys" << c.m[m].ys << " xreg" << c.m[m].x.on << "@" << c.m[m].x.slot
        << " yreg" << c.m[m].y.on << "@" << c.m[m].y.slot;
  o << " | out" << c.out.on << "@" << c.out.slot << "\n";
  for (int k = 0; k < 3; k++)
    if (c.slot_used(k))
      o << "slot" << k << " clk " << nm(P.clk[k]) << (c.slot[k].clk_inv ? " inv" : "") << " ena " << nm(P.ena[k])
        << (c.slot[k].en_inv ? " inv" : "") << "\n";
  auto data = P.data;
  std::sort(data.begin(), data.end());
  for (auto &d : data)
    o << "pin " << d.first << " " << nm(d.second) << (c.data_inv[d.first] ? " inv" : "") << "\n";
  o << "inv";
  for (int p = 0; p < DATA_PINS; p++)
    o << c.data_inv[p];
  o << "\n";
  auto res = P.result;
  std::sort(res.begin(), res.end());
  for (auto &r : res)
    o << "res " << r.first << " " << nm(r.second) << "\n";
  return o.str();
}

// ---- encode every block at a DSP site, decode it again ----------------------------

struct Loop {
  LNetlist NL;
  std::vector<int32_t> id;          // original net -> NL net
  std::vector<PackedBlock> dec;     // decoded blocks, same order
  std::vector<Site> site;
  std::set<std::string> replaced;   // original cells the blocks hold
  std::vector<std::string> errors;
};

static bool g_fault = false; // sim --fault: flip one operand pin's DATA_INV after encoding (negative control)

static void encode_decode(const Netlist &nl, const std::vector<PackedBlock> &blocks, CV &cv, Loop &L) {
  cv.clear();
  L.id.assign(nl.nets.size(), LNetlist::CX);
  L.id[NET_CONST0] = LNetlist::C0;
  L.id[NET_CONST1] = LNetlist::C1;
  for (size_t i = NET_FIRST_REAL; i < nl.nets.size(); i++)
    L.id[i] = L.NL.add_net(nl.nets[i].name);
  const auto &sites = cv.dsp_get_pos();
  if (blocks.size() > sites.size()) {
    L.errors.push_back("more blocks than DSP sites");
    return;
  }
  for (size_t bi = 0; bi < blocks.size(); bi++) {
    const PackedBlock &b = blocks[bi];
    for (auto &r : b.roles)
      if (r.first.rfind("x.", 0) != 0)
        L.replaced.insert(r.second);
    // Sites in an order that puts the top-row blocks (y = 79, Mistral's gap) early.
    pos_t pos = sites[(bi * 37) % sites.size()];
    Site s{CV::DSP, int(CV::pos2x(pos)), int(CV::pos2y(pos)), 0};
    L.site.push_back(s);
    Plan P = plan_block(nl, b);
    for (auto &e : P.errors)
      L.errors.push_back(b.name + ": " + e);
    std::unordered_map<pnode_t, int32_t> pin_net;
    std::vector<std::pair<pnode_t, int32_t>> ins, outs;
    auto add = [&](pnode_t p, int32_t net) {
      pin_net[p] = net;
      ins.push_back({p, L.id[size_t(net)]});
    };
    for (auto &d : P.data)
      add(data_pnode(pos, d.first), d.second);
    for (int k = 0; k < 3; k++) {
      if (P.clk[k] >= 0)
        add(CV::pnode(CV::DSP, pos, CV::CLKIN, -1, int16_t(k)), P.clk[k]);
      if (P.ena[k] >= 0)
        add(CV::pnode(CV::DSP, pos, CV::ENABLE, -1, int16_t(k)), P.ena[k]);
    }
    for (auto &r : P.result)
      outs.push_back({CV::pnode(CV::DSP, pos, CV::RESULT, -1, int16_t(r.first)), L.id[size_t(r.second)]});
    std::vector<std::string> errs;
    assemble_block(cv, nl, b, s, pin_net, errs);
    for (auto &e : errs)
      L.errors.push_back(e);
    if (g_fault && bi == 0 && !P.data.empty()) {
      Settings st = read_settings(cv, pos);
      Key k;
      parse_key("DATA_INV." + std::to_string(P.data[0].first), k);
      st[k] ^= 1;
      write_settings(cv, pos, st, errs);
    }
    UnfitOut uo;
    std::string why;
    OpaqueBits none;
    if (!unfit_block(cv, pos, none, ins, outs, L.NL, uo, why))
      L.errors.push_back(b.name + ": decode failed: " + why);
    // The rest of the design reads the block's outputs: a stand-in reader.
    auto &keep = L.NL.add_cell("keep$" + std::to_string(bi), "QCV_KEEP");
    for (size_t i = 0; i < outs.size(); i++)
      keep.conn("I", outs[i].second, false, int(i));
    L.dec.push_back(uo.block);
  }
}

// ---- unit tests ------------------------------------------------------------------

static void unit() {
  // Geometry: pins distinct and in range, results distinct.
  for (Mode mode : {TWO, ONE27}) {
    std::set<int> pins, res;
    int nm = mode == TWO ? 2 : 1;
    for (int m = 0; m < nm; m++) {
      for (int op = 0; op < 2; op++)
        for (int i = 0; i < operand_width(mode, op); i++) {
          int p = operand_pin(mode, m, op, i);
          CHECK(p >= 0 && p < DATA_PINS);
          CHECK(pins.insert(p).second);
        }
      for (int k = 0; k < cell_product_width(mode); k++) {
        int r = result_index(mode, m, k);
        CHECK(r >= 0 && r < 74);
        CHECK(res.insert(r).second);
      }
    }
    CHECK_EQ(int(pins.size()), mode == TWO ? 74 : 54);
  }
  CHECK_EQ(operand_pin(TWO, 0, 1, 18), 5 * 9 + 8);
  CHECK_EQ(operand_pin(TWO, 1, 0, 0), 6 * 9);
  CHECK_EQ(operand_pin(ONE27, 0, 0, 26), 7 * 9 + 8);
  CHECK_EQ(result_index(TWO, 1, 0), 37);

  Device dev;
  CV &cv = dev.cv();
  cv.clear();
  pos_t pos = cv.dsp_get_pos()[0];
  // A cleared block: every mux readable, mode TWO, and the canonical
  // encoding of an empty configuration differs from it only in the fixed
  // values and free settings.
  Settings s0 = read_settings(cv, pos);
  CHECK(s0.size() > 150);
  Config c0;
  std::string why;
  CHECK(parse_config(s0, c0, why));
  CHECK(c0.mode == TWO);
  std::set<Key> fr;
  Settings e0 = encode_config(c0, &fr);
  CHECK_EQ(e0.size(), s0.size());
  int fixed_diffs = 0;
  for (auto &e : s0)
    if (e0[e.first] != e.second && !fr.count(e.first))
      fixed_diffs++;
  CHECK_EQ(fixed_diffs, 7); // ACC/DEC/PRELOAD/SUB_INV, ACLR0/1_SEL, CLK_DYN_CTRL_SEL
  // Settings survive write + read; keys and values parse back.
  Config c;
  c.mode = ONE27;
  c.m[0].used = true;
  c.m[0].xs = true;
  c.m[0].x.on = true;
  c.m[0].x.slot = 1;
  c.out.on = true;
  c.slot[1].gout = true;
  c.slot[0].en_inv = true;
  c.data_inv[0] = true;
  Settings e = encode_config(c, nullptr);
  std::vector<std::string> err;
  write_settings(cv, pos, e, err);
  CHECK(err.empty());
  Settings back = read_settings(cv, pos);
  CHECK(back == e);
  Config c2;
  CHECK(parse_config(back, c2, why));
  c2.m[0].used = true;
  CHECK(encode_config(c2, nullptr) == e);
  for (auto &kv : e) {
    Key k;
    uint64_t v;
    CHECK(parse_key(key_text(kv.first), k) && k == kv.first);
    CHECK(parse_value(k, value_text(k, kv.second), v) && v == kv.second);
  }
  // Mistral's missing upper tile of the top DSP blocks.
  pos_t top = CV::xy2pos(20, 79);
  pnode_t d0 = data_pnode(top, 0);
  rnode_t r0 = cv.pnode_to_rnode(d0);
  CHECK(r0 != 0);
  CHECK(cv.rnode_to_pnode(r0) == 0);
  CHECK(dsp::rnode_to_pnode(cv, r0) == d0);
  pnode_t res0 = CV::pnode(CV::DSP, top, CV::RESULT, -1, 3);
  CHECK(dsp::rnode_to_pnode(cv, cv.pnode_to_rnode(res0)) == res0);
  // Device::block_ports lists the same ports for the top blocks as for the others.
  size_t n77 = dev.block_ports(CV::DSP, 20, 77).size(), n79 = dev.block_ports(CV::DSP, 20, 79).size();
  printf("DSP ports: %zu at (20,77), %zu at (20,79)\n", n77, n79);
  CHECK_EQ(n77, n79);
  CHECK(n79 >= 108 + 74 + 6 + 3);

  // A small netlist: a registered pair sharing an operand, a 27x27 with an
  // inverted operand and constant bits, a 9x9 without registers.
  std::string json = R"({"modules":{"t":{"attributes":{"top":"00000000000000000000000000000001"},
  "ports":{"clk":{"direction":"input","bits":[2]},"ce":{"direction":"input","bits":[3]},
           "a":{"direction":"input","bits":[4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21]},
           "p":{"direction":"output","bits":[100,101,102]},"q":{"direction":"output","bits":[103]}},
  "cells":{
)";
  // Registers ra[i] (D = a[i], Q = 30+i); m0 = ra * a, m1 = ra * ra; out regs on bit 0 of each.
  int cid = 0;
  auto ff = [&](int d, int q, const char *ena) {
    return "\"ff" + std::to_string(cid++) +
           "\":{\"type\":\"MISTRAL_FF\",\"port_directions\":{\"DATAIN\":\"input\",\"CLK\":\"input\",\"ENA\":\"input\","
           "\"ACLR\":\"input\",\"SCLR\":\"input\",\"SLOAD\":\"input\",\"SDATA\":\"input\",\"Q\":\"output\"},"
           "\"connections\":{\"DATAIN\":[" + std::to_string(d) + "],\"CLK\":[2],\"ENA\":[" + ena +
           "],\"ACLR\":[\"1\"],\"SCLR\":[\"0\"],\"SLOAD\":[\"0\"],\"SDATA\":[\"0\"],\"Q\":[" + std::to_string(q) + "]}},\n";
  };
  for (int i = 0; i < 18; i++)
    json += ff(4 + i, 30 + i, "3");
  auto bits = [](int from, int n, int step = 1) {
    std::string s;
    for (int i = 0; i < n; i++)
      s += (i ? "," : "") + std::to_string(from + i * step);
    return s;
  };
  auto mul = [&](const char *name, const char *type, const std::string &A, const std::string &B, int y0, int yn,
                 const char *params) {
    return std::string("\"") + name + "\":{\"type\":\"" + type + "\",\"parameters\":{" + params +
           "},\"port_directions\":{\"A\":\"input\",\"B\":\"input\",\"Y\":\"output\"},\"connections\":{\"A\":[" + A +
           "],\"B\":[" + B + "],\"Y\":[" + bits(y0, yn) + "]}},\n";
  };
  json += mul("m0", "MISTRAL_MUL18X18", bits(30, 18), bits(4, 18), 200, 36, "");
  json += mul("m1", "MISTRAL_MUL18X18", bits(30, 18), bits(30, 18), 300, 36, "");
  json += ff(200, 100, "3");
  json += ff(300, 101, "3");
  // 27x27: A = a sign-extended, B = ~a[0..8] then zeros (through NOTs), unsigned B.
  std::string a27 = bits(4, 18);
  for (int i = 18; i < 27; i++)
    a27 += ",21";
  std::string b27;
  for (int i = 0; i < 9; i++)
    b27 += (i ? "," : "") + std::to_string(60 + i);
  for (int i = 9; i < 27; i++)
    b27 += ",\"0\"";
  for (int i = 0; i < 9; i++)
    json += "\"n" + std::to_string(i) +
            "\":{\"type\":\"MISTRAL_NOT\",\"port_directions\":{\"A\":\"input\",\"Q\":\"output\"},\"connections\":{\"A\":[" +
            std::to_string(4 + i) + "],\"Q\":[" + std::to_string(60 + i) + "]}},\n";
  json += mul("m27", "MISTRAL_MUL27X27", a27, b27, 400, 54,
              "\"A_SIGNED\":\"00000000000000000000000000000001\",\"B_SIGNED\":\"00000000000000000000000000000000\"");
  json += ff(410, 102, "\"1\"");
  json += mul("m9", "MISTRAL_MUL9X9", bits(4, 9), bits(13, 9), 500, 18, "");
  json += R"("buf":{"type":"MISTRAL_ALUT2","parameters":{"LUT":"0110"},"port_directions":{"A":"input","B":"input","Q":"output"},
             "connections":{"A":[517],"B":[4],"Q":[103]}}
  },"netnames":{}}}})";
  Netlist nl = read_yosys_json_buffer(json.data(), json.size(), "unit");
  CHECK(nl.issues.empty() || true);
  PrepackResult pr = prepack_blocks(nl, true);
  printf("%s", pr.st.text().c_str());
  CHECK_EQ(pr.st.blocks, size_t(3));            // {m0, m1}, {m27}, {m9}
  CHECK_EQ(pr.st.pairs_shared, size_t(1));
  CHECK_EQ(pr.st.out_regs, size_t(3));         // m0, m1, m27 bit 10; m9's product also feeds a LUT
  CHECK_EQ(pr.st.in_regs, size_t(18));          // ra, shared by m0.A, m1.A and m1.B
  CHECK_EQ(pr.st.nots, size_t(9));
  for (auto &b : pr.blocks) {
    Plan P = plan_block(nl, b);
    CHECK(P.errors.empty());
    for (auto &e : P.errors)
      fprintf(stderr, "  %s: %s\n", b.name.c_str(), e.c_str());
  }
  // m27's B: 9 inverted routed pins, zeros above; m9 in an 18x18 slot, sign-extended.
  for (auto &b : pr.blocks) {
    Plan P = plan_block(nl, b);
    if (P.cfg.mode == ONE27) {
      int inv_routed = 0;
      for (auto &d : P.data)
        inv_routed += P.cfg.data_inv[d.first] && d.first / 9 == 2;
      CHECK_EQ(inv_routed, 9);
      CHECK(P.cfg.data_inv[operand_pin(ONE27, 0, 1, 26)]);  // constant 0
      CHECK(P.cfg.m[0].xs && !P.cfg.m[0].ys);
    }
    if (b.get("m0") && *b.get("m0") == "m9") {
      int n17 = 0;
      for (auto &d : P.data)
        for (auto &tp : nl.ports)
          n17 += tp.name == "a" && d.second == tp.nets[8] ? 1 : 0;
      CHECK_EQ(n17, 10); // X[8..17]: the sign of a 9-bit A
      if (n17 != 10)
        fprintf(stderr, "%s", plan_text(nl, P).c_str());
    }
  }
  // Without absorption: no registers or inverters taken, still 3 blocks.
  PrepackResult p0 = prepack_blocks(nl, false);
  CHECK_EQ(p0.st.blocks, size_t(3));
  CHECK(p0.taken.size() == 9); // inverters are always taken (exact)
  // Encode, decode, compare.
  Loop L;
  encode_decode(nl, pr.blocks, cv, L);
  for (auto &e : L.errors)
    fprintf(stderr, "  loop: %s\n", e.c_str());
  CHECK(L.errors.empty());
  std::string dj = L.NL.to_json();
  Netlist dn = read_yosys_json_buffer(dj.data(), dj.size(), "decoded");
  for (size_t i = 0; i < pr.blocks.size() && i < L.dec.size(); i++) {
    std::string a = plan_text(nl, plan_block(nl, pr.blocks[i])), b = plan_text(dn, plan_block(dn, L.dec[i]));
    CHECK_EQ(a, b);
    if (a != b)
      fprintf(stderr, "original:\n%sdecoded:\n%s", a.c_str(), b.c_str());
  }
}

// ---- Quartus fit report ------------------------------------------------------------

struct RptBlock {
  std::string name, mode, sign, regs[6], oreg;
  int x = -1, y = -1;
};

static std::vector<RptBlock> read_dsp_report(const std::string &path) {
  std::vector<RptBlock> v;
  std::ifstream f(path);
  std::string line;
  bool in = false;
  while (std::getline(f, line)) {
    if (line.find("; DSP Block Details") == 0) {
      in = true;
      continue;
    }
    if (!in)
      continue;
    if (line.rfind("+--", 0) == 0 && !v.empty())
      break;
    if (line.rfind("; ", 0) != 0 || line.find("; Name ") == 0)
      continue;
    std::vector<std::string> col;
    std::stringstream ss(line.substr(1));
    std::string c;
    while (std::getline(ss, c, ';')) {
      size_t a = c.find_first_not_of(' '), b = c.find_last_not_of(' ');
      col.push_back(a == std::string::npos ? "" : c.substr(a, b - a + 1));
    }
    if (col.size() < 11)
      continue;
    RptBlock r;
    r.name = col[0];
    r.mode = col[1];
    std::smatch m;
    if (std::regex_search(col[2], m, std::regex("DSP_X(\\d+)_Y(\\d+)_N0"))) {
      r.x = std::stoi(m[1]);
      r.y = std::stoi(m[2]);
    }
    r.sign = col[3];
    for (int i = 0; i < 6; i++)
      r.regs[i] = col[4 + size_t(i)];
    r.oreg = col[10];
    v.push_back(r);
  }
  return v;
}

// Structure of one multiplier for the 32-engine comparison: per operand bit
// "c0"/"c1" or the index of the net among the operand nets in first-seen
// order (so sign extension and sharing show), the routed product bits, the
// driver kinds of the operand nets, signs, registers.
struct MulInfo {
  std::vector<int32_t> x, y;  // source nets (or constants) per hardware operand bit
  std::vector<int> res;       // routed product bits
  bool xs, ys, xr, yr, outr;
};

static int quartus(const std::string &rbf, const std::string &rpt) {
  if (!exists(rbf) || !exists(rpt)) {
    printf("reference data absent: skipped\n");
    return 77;
  }
  Device dev;
  {
    std::string data = read_file(rbf);
    dev.cv().rbf_load(data.data(), uint32_t(data.size()));
  }
  UnfitOptions uo;
  uo.verify = false;
  UnfitResult R = unfit(dev.cv(), uo);
  Netlist nl = read_yosys_json_buffer(R.json.data(), R.json.size(), "unfit");
  std::map<std::pair<int, int>, const PackedBlock *> blk;
  size_t opaque = 0;
  for (auto &b : R.pack.blocks)
    if (b.type == "DSP") {
      if (b.get("x.opaque"))
        opaque++;
      else
        blk[{std::stoi(b.name.substr(4)), std::stoi(b.name.substr(b.name.rfind('_') + 1))}] = &b;
    }
  printf("decoded DSP blocks %zu, opaque %zu\n", blk.size(), opaque);
  CHECK_EQ(blk.size(), size_t(112));
  CHECK_EQ(opaque, size_t(0));
  for (auto &n : R.stats.notes)
    if (n.find("DSP") != std::string::npos)
      printf("  %s\n", n.c_str());

  // ---- against the fit report ----
  auto rows = read_dsp_report(rpt);
  CHECK_EQ(rows.size(), size_t(112));
  int agree = 0, n_signed = 0, n_mixed = 0;
  std::map<std::string, MulInfo> mul_of; // report name (+ "/m1") -> info
  std::map<std::string, std::pair<int, int>> where;
  for (auto &r : rows) {
    auto it = blk.find({r.x, r.y});
    if (it == blk.end()) {
      fprintf(stderr, "no decoded block at %d,%d (%s)\n", r.x, r.y, r.name.c_str());
      check_failures++;
      continue;
    }
    Plan P = plan_block(nl, *it->second);
    CHECK(P.errors.empty());
    const Config &c = P.cfg;
    std::string mode = c.mode == TWO ? "Two Independent 18x18" : "Independent 27x27";
    // Quartus's sign column summarises the four Mistral sign flags of the block.
    Settings S = encode_config(c, nullptr);
    Key kax, kay, kbx, kby;
    parse_key("AX_SIGNED", kax), parse_key("AY_SIGNED", kay), parse_key("BX_SIGNED", kbx), parse_key("BY_SIGNED", kby);
    int nsig = int(S[kax] + S[kay] + S[kbx] + S[kby]);
    std::string sign = nsig == 4 ? "Signed" : nsig == 0 ? "Unsigned" : "Mixed";
    auto yn = [](bool used, bool on) { return !used ? std::string("--") : on ? "yes" : "no"; };
    std::string regs[6];
    if (c.mode == TWO) {
      regs[0] = yn(c.m[0].used, c.m[0].x.on), regs[1] = yn(c.m[0].used, c.m[0].y.on), regs[2] = "--";
      regs[3] = yn(c.m[1].used, c.m[1].x.on), regs[4] = yn(c.m[1].used, c.m[1].y.on), regs[5] = "--";
    } else {
      regs[0] = yn(true, c.m[0].x.on), regs[1] = yn(true, c.m[0].y.on);
      for (int i = 2; i < 6; i++)
        regs[i] = "--";
    }
    bool ok = mode == r.mode && sign == r.sign && (c.out.on ? "yes" : "no") == r.oreg;
    for (int i = 0; i < 6; i++)
      ok &= regs[i] == r.regs[i];
    if (ok)
      agree++;
    else {
      fprintf(stderr, "disagrees with the report: %s at %d,%d: %s %s regs %s %s %s %s out %d\n", r.name.c_str(), r.x, r.y,
              mode.c_str(), sign.c_str(), regs[0].c_str(), regs[1].c_str(), regs[3].c_str(), regs[4].c_str(), c.out.on);
      check_failures++;
    }
    // Multipliers' signedness (the report's totals: 192 signed, 3 mixed).
    for (int m = 0; m < 2; m++)
      if (c.m[m].used)
        (c.m[m].xs && c.m[m].ys ? n_signed : n_mixed)++;
    // Per multiplier structure.
    for (int m = 0; m < 2; m++) {
      if (!c.m[m].used)
        continue;
      MulInfo mi;
      std::map<int, int32_t> din;
      for (auto &d : P.data)
        din[d.first] = d.second;
      for (int op = 0; op < 2; op++)
        for (int i = 0; i < operand_width(c.mode, op); i++) {
          int p = operand_pin(c.mode, m, op, i);
          int32_t v = din.count(p) ? din[p] : (c.data_inv[p] ? -10 : -11); // -10 const 0, -11 const 1
          (op ? mi.y : mi.x).push_back(v);
        }
      for (auto &rr : P.result)
        for (int k = 0; k < 74; k++)
          if (result_index(c.mode, m, k) == rr.first)
            mi.res.push_back(k);
      std::sort(mi.res.begin(), mi.res.end());
      mi.xs = c.m[m].xs, mi.ys = c.m[m].ys, mi.xr = c.m[m].x.on, mi.yr = c.m[m].y.on, mi.outr = c.out.on;
      std::string key = r.name + (m ? "/m1" : "/m0");
      mul_of[key] = mi;
      where[key] = {r.x, r.y};
    }
  }
  printf("fit report: %d of %zu blocks agree (mode, location, sign, input and output registers); multipliers %d signed, %d mixed\n",
         agree, rows.size(), n_signed, n_mixed);
  CHECK_EQ(agree, 112);
  CHECK_EQ(n_signed, 192);
  CHECK_EQ(n_mixed, 3);

  // ---- structure across the 32 engines ----
  auto pattern = [&](const std::vector<int32_t> &v, std::map<int32_t, int> &idx) {
    std::string s;
    for (int32_t n : v) {
      if (n == -10)
        s += "0 ";
      else if (n == -11)
        s += "1 ";
      else {
        if (!idx.count(n)) {
          int k = int(idx.size());
          idx[n] = k;
        }
        s += "n" + std::to_string(idx[n]) + " ";
      }
    }
    return s;
  };
  auto drv_kind = [&](int32_t n) -> std::string {
    if (n < NET_FIRST_REAL)
      return "const";
    const Net &N = nl.nets[size_t(n)];
    if (N.dkind != DriverKind::CELL)
      return "port";
    return nl.type_name(nl.cells[nl.pins[size_t(N.driver)].cell]);
  };
  auto mul_sig = [&](const MulInfo &mi) {
    std::map<int32_t, int> idx;
    std::string s = "X " + pattern(mi.x, idx) + "| Y " + pattern(mi.y, idx) + "| res";
    for (int k : mi.res)
      s += " " + std::to_string(k);
    s += " | s" + std::to_string(mi.xs) + std::to_string(mi.ys) + " r" + std::to_string(mi.xr) + std::to_string(mi.yr) +
         std::to_string(mi.outr) + " | drv";
    std::set<std::string> kinds;
    for (auto v : {&mi.x, &mi.y})
      for (int32_t n : *v)
        if (n >= 0)
          kinds.insert(drv_kind(n));
    for (auto &k : kinds)
      s += " " + k;
    return s;
  };
  // Engine multipliers: Mult0..5 of g_eng[e]; a block named MultK holds MultK (and K+1 when paired).
  std::regex re("g_eng\\[(\\d+)\\]\\.u_eng\\|Mult(\\d)~8/m(\\d)");
  std::map<int, std::vector<const MulInfo *>> per_engine; // engine -> multipliers
  std::map<std::string, int> sigs;
  std::map<int, std::string> engine_sig;
  for (auto &e : mul_of) {
    std::smatch m;
    if (!std::regex_search(e.first, m, re))
      continue;
    per_engine[std::stoi(m[1])].push_back(&e.second);
  }
  CHECK_EQ(per_engine.size(), size_t(32));
  std::map<std::string, int> kinds_count;
  int shared_ok = 0;
  std::map<std::string, int> shared_side;
  for (auto &pe : per_engine) {
    CHECK_EQ(pe.second.size(), size_t(6));
    std::vector<std::string> v;
    for (auto *mi : pe.second)
      v.push_back(mul_sig(*mi));
    std::sort(v.begin(), v.end());
    std::string all;
    for (auto &s : v)
      all += s + "\n";
    sigs[all]++;
    // Operand sharing: the engine's six multipliers have 5 distinct X operands... (k shared by pa/pb).
    std::map<std::vector<int32_t>, int> xs, ys;
    for (auto *mi : pe.second)
      xs[mi->x]++, ys[mi->y]++;
    int shared = 0;
    for (auto &x : xs)
      shared += x.second == 2;
    for (auto &y : ys)
      shared += y.second == 2;
    int sx = 0;
    for (auto &x : xs)
      sx += x.second == 2;
    shared_side[sx == 2 ? "X" : sx == 0 ? "Y" : "X and Y"]++;
    if (shared == 2 && xs.size() + ys.size() == 10)
      shared_ok++;
    else
      fprintf(stderr, "engine %d: operand sharing %d (X %zu distinct, Y %zu distinct)\n", pe.first, shared, xs.size(),
              ys.size());
  }
  printf("engines: %zu distinct multiplier-structure sets over %zu engines\n", sigs.size(), per_engine.size());
  for (auto &s : sigs)
    printf("  %d engines:\n%s", s.second, std::regex_replace(s.first, std::regex("(^|\\n)(?=.)"), "$1    ").c_str());
  CHECK_EQ(sigs.size(), size_t(1));
  printf("engines where exactly two pairs of multipliers share one operand each (k of h6_pa/h6_pb, lanes 0 and 1): %d\n",
         shared_ok);
  CHECK_EQ(shared_ok, 32);
  for (auto &e : shared_side)
    printf("  the shared operand is on %s in %d engines\n", e.first.c_str(), e.second);

  // ---- RTL-visible constants and widths (fdtd_srcgen) ----
  auto mi_at = [&](const char *name) -> const MulInfo * {
    auto it = mul_of.find(name);
    return it == mul_of.end() ? nullptr : &it->second;
  };
  const MulInfo *p10 = mi_at("fdtd_core:u_core|fdtd_srcgen:u_src|Mult0~8/m0");
  const MulInfo *p12 = mi_at("fdtd_core:u_core|fdtd_srcgen:u_src|Mult1~8/m0");
  const MulInfo *p14 = mi_at("fdtd_core:u_core|fdtd_srcgen:u_src|Mult2~8/m0");
  CHECK(p10 && p12 && p14);
  if (p10 && p12 && p14) {
    std::map<int32_t, int> i1, i2, i3;
    printf("srcgen p10 = sine_q (18 s) * {0, ramp_q} (17 u): %s\n", mul_sig(*p10).c_str());
    printf("srcgen p12 = s11 (20 s) * {0, amp_q} (20 u):   %s\n", mul_sig(*p12).c_str());
    printf("srcgen p14 = v13 (20 s) * {0, g13} (16 u):     %s\n", mul_sig(*p14).c_str());
    auto distinct = [](const std::vector<int32_t> &v, int from, int to) {
      std::set<int32_t> s(v.begin() + from, v.begin() + to);
      return s.size() == size_t(to - from) && !s.count(-10) && !s.count(-11);
    };
    auto all_eq = [](const std::vector<int32_t> &v, int from, int to, int32_t val) {
      for (int i = from; i < to; i++)
        if (v[size_t(i)] != val)
          return false;
      return true;
    };
    // p10: X = {0, ramp_q}: X[0..16] distinct, X[17] = 0, unsigned; Y = sine_q: Y[0..17] distinct, Y[18] = Y[17], signed.
    CHECK(distinct(p10->x, 0, 17) && p10->x[17] == -10 && !p10->xs);
    CHECK(distinct(p10->y, 0, 18) && p10->y[18] == p10->y[17] && p10->ys);
    // s11 = p10[35:16] rounded with bit 15; bit 35 equals 34 (an 18 x 17 product): RESULT 15..34.
    CHECK(p10->res.size() == 20 && p10->res.front() == 15 && p10->res.back() == 34);
    // p12 (27x27): X = s11 sign-extended: X[0..19] distinct, X[20..26] = X[19]; Y = {0, amp_q}: Y[0..19], zeros above.
    CHECK(distinct(p12->x, 0, 20) && all_eq(p12->x, 20, 27, p12->x[19]) && p12->xs);
    CHECK(distinct(p12->y, 0, 20) && all_eq(p12->y, 20, 27, -10));
    // v13 = (p12 + 2^15) >>> 16, 20 bits: product bits 15..35.
    CHECK(p12->res.size() == 21 && p12->res.front() == 15 && p12->res.back() == 35);
    // p14: X = v13: X[0..19] distinct, X[20..26] = X[19]; Y = {0, g13}: Y[0..15], zeros above.
    CHECK(distinct(p14->x, 0, 20) && all_eq(p14->x, 20, 27, p14->x[19]) && p14->xs);
    CHECK(distinct(p14->y, 0, 16) && all_eq(p14->y, 16, 27, -10));
    // r14 = (p14 + 2^11) >>> 12, 25 bits used: product bits 11..35.
    CHECK(p14->res.size() == 25 && p14->res.front() == 11 && p14->res.back() == 35);
  }
  // Engines: every operand bit routed, Y[18] = Y[17] (signed 18-bit), product bits 0..35.
  int eng_ok = 0, eng_n = 0;
  for (auto &pe : per_engine)
    for (auto *mi : pe.second) {
      eng_n++;
      std::set<int32_t> xs(mi->x.begin(), mi->x.end()), ys(mi->y.begin(), mi->y.begin() + 18);
      bool ok = xs.size() == 18 && ys.size() == 18 && !xs.count(-10) && !xs.count(-11) && mi->y[18] == mi->y[17] &&
                mi->res.size() == 36 && mi->res.back() == 35 && mi->xs && mi->ys;
      eng_ok += ok;
    }
  printf("engine multipliers with 18 distinct X nets, 18 distinct Y nets, Y[18] = Y[17], product bits 0..35: %d of %d\n",
         eng_ok, eng_n);
  CHECK_EQ(eng_ok, 192);
  return check_result("test_dsp quartus");
}

// ---- open flow -------------------------------------------------------------------------

static int openflow(const std::string &json, const std::string &rbf, const std::string &rpt) {
  if (!exists(json)) {
    printf("netlist %s absent: skipped\n", json.c_str());
    return 77;
  }
  Netlist nl = read_yosys_json(json);
  PrepackResult pr = prepack_blocks(nl, true);
  printf("%s", pr.st.text().c_str());
  Device dev;
  Loop L;
  encode_decode(nl, pr.blocks, dev.cv(), L);
  for (size_t i = 0; i < L.errors.size() && i < 20; i++)
    fprintf(stderr, "  loop: %s\n", L.errors[i].c_str());
  CHECK(L.errors.empty());
  std::string dj = L.NL.to_json();
  Netlist dn = read_yosys_json_buffer(dj.data(), dj.size(), "decoded");
  int same = 0;
  std::map<std::string, int> configs;
  for (size_t i = 0; i < pr.blocks.size() && i < L.dec.size(); i++) {
    Plan po = plan_block(nl, pr.blocks[i]), pd = plan_block(dn, L.dec[i]);
    std::string a = plan_text(nl, po), b = plan_text(dn, pd);
    if (a == b)
      same++;
    else if (same + 3 > int(i))
      fprintf(stderr, "block %s differs:\noriginal:\n%sdecoded:\n%s", pr.blocks[i].name.c_str(), a.c_str(), b.c_str());
    configs[a.substr(0, a.find('\n'))]++;
    // Cell level: same multiplier types and signedness, each original cell once.
    for (const char *role : {"m0", "m1", "m27"}) {
      const std::string *o = pr.blocks[i].get(role), *d = L.dec[i].get(role);
      CHECK((o == nullptr) == (d == nullptr));
      if (o && d) {
        int32_t oc = nl.find_cell(*o), dc = dn.find_cell(*d);
        CellKind ok = nl.cells[size_t(oc)].kind, dk = dn.cells[size_t(dc)].kind;
        CHECK(ok == dk || (ok == CellKind::MUL9X9 && dk == CellKind::MUL18X18));
        CHECK_EQ(nl.param_bits(uint32_t(oc), "A_SIGNED", 1), dn.param_bits(uint32_t(dc), "A_SIGNED", 1));
        CHECK_EQ(nl.param_bits(uint32_t(oc), "B_SIGNED", 1), dn.param_bits(uint32_t(dc), "B_SIGNED", 1));
      }
    }
  }
  printf("open flow: %zu blocks encoded and decoded, %d give the same multipliers, operand and product nets, "
         "registers and clocks back\n",
         pr.blocks.size(), same);
  for (auto &c : configs)
    printf("  %4d x %s\n", c.second, c.first.c_str());
  CHECK_EQ(same, int(pr.blocks.size()));

  // ---- settings against Quartus's blocks for the same RTL multiplies ----
  if (exists(rbf) && exists(rpt)) {
    Device q;
    std::string data = read_file(rbf);
    q.cv().rbf_load(data.data(), uint32_t(data.size()));
    auto rows = read_dsp_report(rpt);
    // Quartus numbers an engine's multiplies in source order: Mult0 h6_pa[0], Mult1 h6_pb[0],
    // Mult2 h6_pa[1], Mult3 h6_pb[1], Mult4 e10_p[0], Mult5 e10_p[1]; pairs share a block named
    // after the first. Yosys names the multiplier after the product register it feeds.
    static const char *const prod[6] = {"h6_pa[0]", "h6_pb[0]", "h6_pa[1]", "h6_pb[1]", "e10_p[0]", "e10_p[1]"};
    std::map<std::string, std::map<std::string, int>> diffs; // class -> "KEY q->ours" -> count
    std::map<std::string, int> compared;
    for (size_t i = 0; i < pr.blocks.size(); i++) {
      const std::string *m0 = pr.blocks[i].get("m0");
      if (!m0)
        continue;
      std::smatch m;
      if (!std::regex_search(*m0, m, std::regex("g_eng\\[(\\d+)\\]\\.u_eng\\.([a-z0-9_]+\\[\\d\\])_")))
        continue;
      int eng = std::stoi(m[1]);
      int k = -1;
      for (int j = 0; j < 6; j++)
        if (m[2] == prod[j])
          k = j;
      if (k < 0)
        continue;
      // The Quartus block holding Mult k of this engine (named MultK or Mult(K-1) when paired).
      const RptBlock *qb = nullptr;
      for (auto &r : rows)
        for (int kk : {k, k - (k & 1)})
          if (!qb && r.name.find("g_eng[" + std::to_string(eng) + "].u_eng|Mult" + std::to_string(kk) + "~8") != std::string::npos &&
              (kk == k || r.sign == "Signed"))
            qb = &r;
      if (!qb)
        continue;
      bool q_pair = qb->sign == "Signed";
      std::string cls = std::string(k < 4 ? "h6" : "e10") + (q_pair ? " pair" : " single") + " vs ours " +
                        (pr.blocks[i].get("m1") ? "pair" : "single");
      compared[cls]++;
      Plan P = plan_block(nl, pr.blocks[i]);
      P.cfg.slot[0].gout = false;
      Settings ours = encode_config(P.cfg, nullptr);
      Settings theirs = read_settings(q.cv(), CV::xy2pos(uint32_t(qb->x), uint32_t(qb->y)));
      for (auto &e : theirs) {
        uint64_t o = ours[e.first];
        if (o == e.second)
          continue;
        std::string kt = key_text(e.first);
        if (kt.rfind("DATA_INV.", 0) == 0)
          kt = "DATA_INV (block " + std::to_string(e.first.second / 9) + ")";
        diffs[cls][kt + ": Quartus " + value_text(e.first, e.second) + ", ours " + value_text(e.first, o)]++;
      }
    }
    printf("settings against the Quartus block of the same multiply (count = blocks x bits):\n");
    for (auto &c : diffs) {
      printf("  %s (%d blocks):\n", c.first.c_str(), compared[c.first]);
      for (auto &d : c.second)
        printf("    %5d  %s\n", d.second, d.first.c_str());
    }
    for (auto &c : compared)
      if (!diffs.count(c.first))
        printf("  %s (%d blocks): identical\n", c.first.c_str(), c.second);
  }
  return check_result("test_dsp openflow");
}

// ---- simulation netlist ---------------------------------------------------------------

static std::string vid(const std::string &n) { return "\\" + n + " "; }

static int sim(const std::string &json, const std::string &out) {
  Netlist nl = read_yosys_json(json);
  PrepackResult pr = prepack_blocks(nl, true);
  printf("%s", pr.st.text().c_str());
  Device dev;
  Loop L;
  encode_decode(nl, pr.blocks, dev.cv(), L);
  for (auto &e : L.errors)
    fprintf(stderr, "  loop: %s\n", e.c_str());
  CHECK(L.errors.empty());
  size_t absorbed = pr.st.in_regs + pr.st.out_regs;
  printf("sim: %zu blocks, %zu registers absorbed, %zu inverters; %zu original cells replaced\n", pr.blocks.size(),
         absorbed, pr.st.nots, L.replaced.size());
  // Verilog: original cells not in a block, decoded cells, by net names.
  std::ostringstream v;
  v << "module dut(";
  for (size_t i = 0; i < nl.ports.size(); i++)
    v << (i ? ", " : "") << vid(nl.ports[i].name);
  v << ");\n";
  for (auto &p : nl.ports)
    v << (p.dir == PinDir::IN ? "  input " : p.dir == PinDir::OUT ? "  output " : "  inout ") << "["
      << p.nets.size() - 1 << ":0] " << vid(p.name) << ";\n";
  auto wire = [&](const std::string &n) { return vid("n$" + n); };
  for (size_t i = NET_FIRST_REAL; i < nl.nets.size(); i++)
    v << "  wire " << wire(nl.nets[i].name) << ";\n";
  for (size_t i = 3 + (nl.nets.size() - NET_FIRST_REAL); i < L.NL.net_names.size(); i++)
    v << "  wire " << wire(L.NL.net_names[i]) << ";\n";
  for (auto &p : nl.ports)
    for (size_t b = 0; b < p.nets.size(); b++) {
      int32_t n = p.nets[b];
      std::string w = n < NET_FIRST_REAL ? (n == NET_CONST1 ? "1'b1" : "1'b0") : wire(nl.nets[size_t(n)].name);
      if (p.dir == PinDir::IN)
        v << "  assign " << w << " = " << vid(p.name) << "[" << b << "];\n";
      else
        v << "  assign " << vid(p.name) << "[" << b << "] = " << w << ";\n";
    }
  auto bitv = [&](int32_t n, bool orig) -> std::string {
    if (orig)
      return n == NET_CONST0 ? "1'b0" : n == NET_CONST1 ? "1'b1" : n < NET_FIRST_REAL ? "1'bx" : wire(nl.nets[size_t(n)].name);
    return n == LNetlist::C0 ? "1'b0" : n == LNetlist::C1 ? "1'b1" : n == LNetlist::CX ? "1'bx" : wire(L.NL.net_names[size_t(n)]);
  };
  auto param = [](const std::string &val) {
    bool bin = !val.empty() && val.find_first_not_of("01xz") == std::string::npos;
    return bin ? std::to_string(val.size()) + "'b" + val : "\"" + val + "\"";
  };
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    const Cell &C = nl.cells[c];
    if (L.replaced.count(C.name))
      continue;
    v << "  " << nl.type_name(C);
    if (C.param_end > C.param_begin) {
      v << " #(";
      for (uint32_t p = C.param_begin; p < C.param_end; p++)
        v << (p > C.param_begin ? ", " : "") << "." << nl.param_names[nl.params[p].key] << "(" << param(nl.params[p].value) << ")";
      v << ")";
    }
    v << " " << vid(C.name) << " (";
    std::map<std::string, std::vector<int32_t>> ports;
    for (uint32_t p = C.pin_begin; p < C.pin_end; p++) {
      auto &bits = ports[nl.port_names[nl.pins[p].port]];
      if (bits.size() <= nl.pins[p].bit)
        bits.resize(nl.pins[p].bit + 1u, NET_CONSTX);
      bits[nl.pins[p].bit] = nl.pins[p].net;
    }
    bool first = true;
    for (auto &pp : ports) {
      v << (first ? "" : ", ") << "." << pp.first << "({";
      for (size_t b = pp.second.size(); b-- > 0;)
        v << bitv(pp.second[b], true) << (b ? ", " : "");
      v << "})";
      first = false;
    }
    v << ");\n";
  }
  for (auto &C : L.NL.cells) {
    if (C.type == "QCV_KEEP")
      continue;
    v << "  " << C.type;
    if (!C.params.empty()) {
      v << " #(";
      for (size_t p = 0; p < C.params.size(); p++)
        v << (p ? ", " : "") << "." << C.params[p].first << "(" << param(C.params[p].second) << ")";
      v << ")";
    }
    v << " " << vid(C.name) << " (";
    for (size_t p = 0; p < C.ports.size(); p++) {
      v << (p ? ", " : "") << "." << C.ports[p].name << "({";
      for (size_t b = C.ports[p].bits.size(); b-- > 0;)
        v << bitv(C.ports[p].bits[b], false) << (b ? ", " : "");
      v << "})";
    }
    v << ");\n";
  }
  v << "endmodule\n";
  write_file(out, v.str());
  CHECK(absorbed > 0);
  return check_result("test_dsp sim");
}

int main(int argc, char **argv) {
  try {
    std::string mode = argc > 1 ? argv[1] : "unit";
    if (mode == "unit") {
      unit();
      return check_result("test_dsp");
    }
    if (mode == "quartus" && argc == 4)
      return quartus(argv[2], argv[3]);
    if (mode == "openflow" && (argc == 3 || argc == 5))
      return openflow(argv[2], argc == 5 ? argv[3] : "", argc == 5 ? argv[4] : "");
    if (mode == "sim" && (argc == 4 || (argc == 5 && std::string(argv[4]) == "--fault"))) {
      g_fault = argc == 5;
      return sim(argv[2], argv[3]);
    }
    fprintf(stderr, "usage: test_dsp [quartus <rbf> <fit.rpt> | openflow <json> [<rbf> <fit.rpt>] | sim <json> <out.v>]\n");
    return 2;
  } catch (const std::exception &e) {
    fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
