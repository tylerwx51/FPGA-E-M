// Work package INT tests (docs/flow.md).
//
//   test_int                      unit checks that need no design (board pins)
//   test_int ports <x> <y>        lists a GPIO block's ports and routing nodes (development)
//   test_int drc-negative <outdir> <name> <qsf>
//                                 a passing build of `qcvfitter build` (<outdir>/<name>.*),
//                                 corrupted on purpose once per rule: each corruption
//                                 must make its rule fail (and the clean files pass)
#include "check.h"
#include "asm/asm.h"
#include "asm/devextra.h"
#include "asm/periph.h"
#include "device/device.h"
#include "flow/drc_gate.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>
#include <algorithm>
#include <random>
#include <set>

using namespace qcv;

static int ports(int x, int y) {
  Device dev;
  Periph PH(dev.cv());
  for (const auto &pr : dev.block_ports(CV::GPIO, x, y))
    printf("%s -> %s (fabric %s)\n", CV::pn2s(pr.first).c_str(), rnode_name(pr.second).c_str(),
           CV::pn2s(PH.fabric_port(pr.first)).c_str());
  return 0;
}

namespace {

struct Case {
  const char *name;
  const char *rule;
};

std::string failed_rules(const std::vector<flow::DrcRule> &r) {
  std::string s;
  for (auto &x : r)
    if (!x.ran || !x.errors.empty())
      s += (s.empty() ? "" : ",") + x.id;
  return s.empty() ? "none" : s;
}

bool rule_failed(const std::vector<flow::DrcRule> &r, const std::string &id) {
  for (auto &x : r)
    if (x.id == id)
      return x.ran && !x.errors.empty();
  return false;
}

// Output options of a 3.3-V LVTTL pad, applied to pad (pos, z).
void make_output(CV &cv, const Periph &PH, pos_t pos, int z) {
  for (const auto &o : default_pad_options(true, false)) {
    if (o.where == PadOption::GPIO_MUX) {
      CV::bmux_type_t m;
      if (bmux_from_name(o.name, m))
        set_bmux_text(cv, CV::GPIO, pos, m, z, o.value);
    } else if (o.where == PadOption::INV) {
      PortRef pr;
      if (parse_port(o.name, pr))
        if (rnode_t rn = cv.pnode_to_rnode(PH.fabric_port(CV::pnode(CV::GPIO, pos, pr.pt, z, pr.index))))
          cv.inv_set(rn, o.value == "1");
    }
  }
}

} // namespace

static int drc_negative(const std::string &dir, const std::string &name, const std::string &qsf_path) {
  std::string P = dir + "/" + name;
  std::string data = read_file(P + ".rbf");
  std::vector<uint8_t> good(data.begin(), data.end());
  Qsf qsf = read_qsf(qsf_path);
  Netlist nl = read_yosys_json(dir + "/syn/" + name + ".json");
  RouteFile rt = read_route(P + ".route");
  std::string sta = read_file(P + ".sta");
  Device dev;
  auto run = [&](const std::vector<uint8_t> &rbf, const RouteFile *r, const std::string &s) {
    flow::DrcInput in;
    in.rbf = rbf;
    in.qsf = &qsf;
    in.netlist = &nl;
    in.route = r;
    in.sta_text = s;
    return flow::run_drc(dev, in);
  };
  // The clean build passes every rule.
  auto base = run(good, &rt, sta);
  printf("clean: failed rules %s\n", failed_rules(base).c_str());
  CHECK(failed_rules(base) == "none");

  // Loaded copy to corrupt.
  auto loaded = [&](Device &d) { d.cv().rbf_load(good.data(), uint32_t(good.size())); };
  Device work;
  CV &cv = work.cv();
  Periph PH(cv);
  int ncase = 0, caught = 0;
  auto expect = [&](const char *what, const char *rule, const std::vector<flow::DrcRule> &r) {
    ncase++;
    bool ok = rule_failed(r, rule);
    caught += ok;
    printf("%-58s rule %-3s %s (failed: %s)\n", what, rule, ok ? "caught" : "MISSED", failed_rules(r).c_str());
    CHECK(ok);
  };

  // D1: one data byte changed (CRC no longer matches); and a truncated file.
  {
    auto b = good;
    b[b.size() / 2] ^= 0x10;
    expect("D1 one byte of a configuration frame flipped", "D1", run(b, &rt, sta));
    auto c = good;
    c.resize(c.size() - 4096);
    expect("D1 file truncated by 4 KiB", "D1", run(c, &rt, sta));
  }
  // D2: an option RAM strip that is not this device's.
  {
    loaded(work);
    set_oram_strip(cv, 3, oram_strip(cv, 3) ^ 0x4);
    cv.opt_b_set(CV::COMPRESSION_DIS, true);
    std::vector<uint8_t> b;
    cv.rbf_save(b);
    expect("D2 option RAM strip 3 changed", "D2", run(b, &rt, sta));
  }
  // D3/D4: random configuration bits flipped until a mux holds an unlisted value.
  for (const char *rule : {"D3", "D4"}) {
    std::mt19937 rng(rule[1]);
    bool hit = false;
    for (int round = 0; round < 40 && !hit; round++) {
      std::vector<uint8_t> b = good;
      // Flip bits inside the configuration frames (after the option and peripheral areas).
      for (int k = 0; k < 64; k++) {
        size_t off = good.size() / 3 + rng() % (good.size() / 2);
        b[off] ^= uint8_t(1u << (rng() % 8));
      }
      // Re-frame with Mistral so D1 does not hide the content error.
      Device t;
      t.cv().rbf_load(b.data(), uint32_t(b.size()));
      std::vector<uint8_t> f = save_rbf(t.cv());
      bool bad = std::string(rule) == "D3" ? !invalid_rmux_values(t.cv()).empty() : false;
      if (std::string(rule) == "D4")
        for (const auto &s : t.cv().bmux_get())
          if ((s.type == CV::MT_MUX && s.s == CV::BMNONE) || (s.type == CV::MT_NUM && int32_t(s.s) == -1))
            bad = true;
      if (!bad)
        continue;
      hit = true;
      expect(std::string(rule) == "D3" ? "D3 random frame bits: a routing mux with no listed value"
                                       : "D4 random frame bits: a block mux with no listed value",
             rule, run(f, &rt, sta));
    }
    if (!hit) {
      printf("%s: 40 rounds of random bit flips produced no unlisted value (corruption not built)\n", rule);
      CHECK(hit);
    }
  }
  // D5: a routing node of one net added to another net's tree in the .route.
  {
    RouteFile r = rt;
    RoutedNet *a = nullptr, *b = nullptr;
    for (auto &n : r.nets)
      if (n.nodes.size() > 3) {
        if (!a)
          a = &n;
        else if (!b) {
          b = &n;
          break;
        }
      }
    CHECK(a && b);
    if (a && b) {
      b->add(a->nodes[1], 0);
      expect("D5 .route: a node of one net copied into another", "D5", run(good, &r, sta));
    }
  }
  // D6: a used LAB input re-pointed at a wire nothing drives.
  {
    loaded(work);
    qfit::PhysNetlist pn;
    pn.extract(cv);
    bool done = false;
    for (const auto &n : rt.nets) {
      for (const auto &p : n.pins) {
        if (p.bt != CV::LAB || p.bindex < 0)
          continue;
        rnode_t r = cv.pnode_to_rnode(p.pnode());
        for (rnode_t s : rnode_sources_of(cv, r))
          if (!pn.wire_net.count(s) && try_link(cv, s, r)) {
            done = true;
            break;
          }
        if (done)
          break;
      }
      if (done)
        break;
    }
    CHECK(done);
    expect("D6 a LUT input re-pointed at an undriven wire", "D6", run(save_rbf(cv), &rt, sta));
  }
  // D7: an extra link from a used wire to an unused one (not in the .route).
  {
    loaded(work);
    qfit::PhysNetlist pn;
    pn.extract(cv);
    bool done = false;
    // Any unused wire of the same tile whose mux can select a used wire.
    for (const auto &e : pn.wire_net) {
      if (done)
        break;
      rnode_t used = e.first;
      int x = CV::rn2x(used), y = CV::rn2y(used);
      // Scan H3 wires of the same tile for one that can select `used`.
      for (int z = 0; z < 128 && !done; z++)
        for (auto t : {CV::H3, CV::V2, CV::H6, CV::V4}) {
          rnode_t c = CV::rnode(t, x, y, z);
          if (!rnode_exists(cv, c) || pn.wire_net.count(c))
            continue;
          auto srcs = rnode_sources_of(cv, c);
          if (std::find(srcs.begin(), srcs.end(), used) != srcs.end() && try_link(cv, used, c)) {
            done = true;
            break;
          }
        }
    }
    CHECK(done);
    expect("D7 an extra wire driven from a used one", "D7", run(save_rbf(cv), &rt, sta));
  }
  // D8: an assigned output pad loses its drive strength (no longer 3.3-V LVTTL output).
  {
    loaded(work);
    std::string loc;
    for (const auto &a : qsf.locations)
      if (a.to.rfind("LED", 0) == 0)
        loc = a.value;
    const CV::pin_info_t *pi = cv.pin_find_name(loc.substr(4));
    CHECK(pi != nullptr);
    if (pi) {
      CV::bmux_setting_t def;
      Device clean;
      clean.cv().clear();
      clean.cv().bmux_get(CV::GPIO, pi->pad & 0x3fff, CV::DRIVE_STRENGTH, int(pi->pad >> 14), def);
      cv.bmux_m_set(CV::GPIO, pi->pad & 0x3fff, CV::DRIVE_STRENGTH, int(pi->pad >> 14), CV::bmux_type_t(def.s));
      expect("D8 an assigned output pad with the default drive strength", "D8", run(save_rbf(cv), &rt, sta));
    }
  }
  // D9: an unassigned pad configured as an output.
  {
    loaded(work);
    const CV::pin_info_t *pi = cv.pin_find_name("AD12"); // HDMI_TX_D[0], not used by this design
    CHECK(pi != nullptr);
    if (pi) {
      make_output(cv, PH, pi->pad & 0x3fff, int(pi->pad >> 14));
      expect("D9 an unassigned pad (AD12) configured as an output", "D9", run(save_rbf(cv), &rt, sta));
    }
  }
  // D10: a pin the board drives (SW[0], Y24) configured as an output.
  {
    loaded(work);
    const CV::pin_info_t *pi = cv.pin_find_name("Y24");
    CHECK(pi != nullptr);
    if (pi) {
      make_output(cv, PH, pi->pad & 0x3fff, int(pi->pad >> 14));
      expect("D10 the SW[0] pin (Y24) configured as an output", "D10", run(save_rbf(cv), &rt, sta));
    }
  }
  // D11: a timing report with a failing path.
  {
    std::string s = sta;
    size_t p = s.find("\nsummary ");
    CHECK(p != std::string::npos);
    if (p != std::string::npos) {
      size_t e = s.find('\n', p + 1);
      auto t = split(s.substr(p + 1, e - p - 1), ' ');
      std::string line = "summary " + std::string(t[1]) + " -250 -250 " + std::string(t[4]) + " 1";
      s = s.substr(0, p + 1) + line + s.substr(e);
      expect("D11 a .sta whose worst slack is -250 ps", "D11", run(good, &rt, s));
    }
  }
  printf("drc negative tests: %d of %d corruptions caught by their rule\n", caught, ncase);
  return check_result("test_int drc-negative");
}

int main(int argc, char **argv) {
  if (argc == 4 && !strcmp(argv[1], "ports"))
    return ports(atoi(argv[2]), atoi(argv[3]));
  if (argc == 5 && !strcmp(argv[1], "drc-negative"))
    return drc_negative(argv[2], argv[3], argv[4]);
  // Board-driven pins are package pins of the device.
  Device dev;
  for (const auto &b : flow::board_driven_pins())
    CHECK(dev.cv().pin_find_name(b.first) != nullptr);
  return check_result("test_int");
}
