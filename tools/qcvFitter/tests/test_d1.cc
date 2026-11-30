// D1 (docs/modules.md): hierarchical netlists, module hashes, per-module prepack.
//
//   test_d1 [<hier.json>] [--expect MODULE=N]... [--permuted f.json] [--mutated f.json MODULE] [--flat f.json]
//
// Default netlist: tests/d1/synthetic.json (synth/generic.sh, QCV_HIER=1,
// of tests/d1/synthetic.sv). Checks:
//   - the reader: every kept-instance cell is named <path>.<local name> and
//     maps back to its definition cell with the same type, parameters and
//     pins (through ModInstance::nets); no cell of an instance is shared;
//   - hashes: stable across two reads; equal for --permuted (same netlist,
//     JSON order reversed); for --mutated, only MODULE's hash and the design
//     hash change;
//   - prepack_modules: every root instance's objects are its module's pack
//     replicated (identical after renaming); no ALM, chain, LAB or block
//     holds cells of two units (an instance, or the glue); every ALM is legal
//     (alm::load_pack_reqs); every cell is packed once; two runs give
//     byte-identical whole-design and module packs;
//   - --expect MODULE=N: MODULE has N instances;
//   - --flat f.json: the flat netlist of the same design loads with no
//     modules (the flat path is unchanged).
// Exits 77 (skipped) when a named netlist file is absent.
#include "alm/packreq.h"
#include "check.h"
#include "netlist/netlist.h"
#include "prepack/modpack.h"
#include "util/text.h"

#include <cstring>
#include <map>
#include <set>
#include <sys/stat.h>

using namespace qcv;

static bool exists(const std::string &p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0;
}

static std::map<std::string, uint64_t> hashes(const Netlist &nl) {
  std::map<std::string, uint64_t> h;
  for (const ModuleDef &m : nl.modules)
    h[m.name] = m.hash;
  return h;
}

// One line per object, as written to the .pack (for exact comparisons).
static std::map<std::string, std::string> objects(const PackedNetlist &p) {
  PackedNetlist one;
  one.header = p.header;
  std::map<std::string, std::string> r;
  auto line = [&](const PackedNetlist &q) {
    std::string t = write_pack(q);
    size_t s = t.rfind('\n', t.size() - 2);
    return t.substr(s + 1);
  };
  for (const auto &a : p.alms) {
    one.alms = {a};
    r["alm " + a.name] = line(one);
  }
  one.alms.clear();
  for (const auto &c : p.chains) {
    one.chains = {c};
    r["chain " + c.name] = line(one);
  }
  one.chains.clear();
  for (const auto &l : p.labs) {
    one.labs = {l};
    r["lab " + l.name] = line(one);
  }
  one.labs.clear();
  for (const auto &b : p.blocks) {
    one.blocks = {b};
    r["block " + b.name] = line(one);
  }
  return r;
}

static void check_reader(const Netlist &nl) {
  std::vector<int> owner(nl.cells.size(), 0);
  for (size_t i = 0; i < nl.modinsts.size(); i++) {
    const ModInstance &I = nl.modinsts[i];
    const Netlist &d = *nl.modules[I.module].def;
    CHECK_EQ(I.cells.size(), d.cells.size());
    CHECK_EQ(I.nets.size(), d.nets.size());
    for (size_t k = 0; k < d.cells.size() && k < I.cells.size(); k++) {
      const Cell &g = nl.cells[I.cells[k]];
      const Cell &l = d.cells[k];
      if (I.parent < 0)
        owner[I.cells[k]]++;
      CHECK_EQ(g.name, I.path + "." + l.name);
      CHECK_EQ(nl.type_name(g), d.type_name(l));
      CHECK(nl.root_modinst(g.minst) == nl.root_modinst(int32_t(i)));
      CHECK_EQ(g.pin_end - g.pin_begin, l.pin_end - l.pin_begin);
      for (uint32_t p = 0; p < l.pin_end - l.pin_begin && p < g.pin_end - g.pin_begin; p++) {
        const Pin &gp = nl.pins[g.pin_begin + p], &lp = d.pins[l.pin_begin + p];
        CHECK_EQ(nl.port_names[gp.port], d.port_names[lp.port]);
        CHECK_EQ(gp.bit, lp.bit);
        CHECK_EQ(gp.net, lp.net < 0 ? -1 : I.nets[lp.net]);
      }
      CHECK_EQ(g.param_end - g.param_begin, l.param_end - l.param_begin);
      for (uint32_t p = 0; p < l.param_end - l.param_begin && p < g.param_end - g.param_begin; p++) {
        CHECK_EQ(nl.param_names[nl.params[g.param_begin + p].key], d.param_names[d.params[l.param_begin + p].key]);
        CHECK_EQ(nl.params[g.param_begin + p].value, d.params[l.param_begin + p].value);
      }
    }
    // internal nets are named <path>.<local>; port nets are the outer nets
    std::set<int32_t> portnets;
    for (const TopPort &tp : d.ports)
      for (int32_t n : tp.nets)
        portnets.insert(n);
    for (size_t n = NET_FIRST_REAL; n < d.nets.size() && n < I.nets.size(); n++) {
      if (portnets.count(int32_t(n)))
        continue;
      CHECK_EQ(nl.nets[I.nets[n]].name, I.path + "." + d.nets[n].name);
      CHECK(nl.nets[I.nets[n]].minst >= 0);
    }
    // every input bit is a real net (synth/hier.py ties)
    for (const TopPort &tp : d.ports)
      if (tp.dir == PinDir::IN)
        for (int32_t n : tp.nets)
          CHECK(n < NET_FIRST_REAL || I.nets[n] >= NET_FIRST_REAL);
  }
  for (int o : owner)
    CHECK(o <= 1);
}

static void check_pack(const Netlist &nl, const PrepackOptions &opt) {
  HierPack a = prepack_modules(nl, opt);
  HierPack b = prepack_modules(nl, opt);
  CHECK(write_pack(a.whole) == write_pack(b.whole));
  CHECK_EQ(a.modules.size(), b.modules.size());
  for (size_t m = 0; m < a.modules.size() && m < b.modules.size(); m++) {
    CHECK(write_module_pack(nl, a.modules[m]) == write_module_pack(nl, b.modules[m]));
    CHECK(write_port_map(nl, a.modules[m].module) == write_port_map(nl, b.modules[m].module));
  }
  CHECK(a.whole.validate().empty());
  // replicated module packs, exactly
  auto whole = objects(a.whole);
  size_t replicated = 0;
  for (const ModulePack &mp : a.modules)
    for (int32_t i : mp.instances) {
      auto exp = objects(replicate_pack(nl, *nl.modules[mp.module].def, mp.pack, i));
      for (auto &e : exp) {
        auto it = whole.find(e.first);
        CHECK(it != whole.end());
        if (it != whole.end() && it->second != e.second) {
          fprintf(stderr, "differs: %s\n  whole:      %s  replicated: %s", e.first.c_str(), it->second.c_str(),
                  e.second.c_str());
          check_failures++;
        }
      }
      replicated += exp.size();
    }
  size_t glue = a.glue_alms;
  printf("d1: %zu objects in the whole pack, %zu from replicated module packs, glue %zu ALMs\n", whole.size(),
         replicated, glue);
  // unit of each cell: root kept instance, or -1 for the glue
  auto unit = [&](const std::string &cell) -> int {
    int32_t c = nl.find_cell(cell);
    CHECK(c >= 0);
    return c < 0 ? -2 : nl.root_modinst(nl.cells[c].minst);
  };
  std::map<std::string, int> alm_unit;
  size_t spans = 0, cells = 0;
  for (const PackedAlm &al : a.whole.alms) {
    std::set<int> u;
    for (const auto &c : al.cell)
      if (!c.empty())
        u.insert(unit(c)), cells++;
    for (const auto &c : al.absorbed)
      u.insert(unit(c)), cells++;
    if (u.size() > 1) {
      if (spans++ < 5)
        fprintf(stderr, "ALM %s spans %zu units\n", al.name.c_str(), u.size());
    }
    alm_unit[al.name] = u.empty() ? -3 : *u.begin();
  }
  for (const PackedChain &c : a.whole.chains) {
    std::set<int> u;
    for (const auto &al : c.alms)
      u.insert(alm_unit[al]);
    spans += u.size() > 1;
  }
  for (const PackedLab &l : a.whole.labs) {
    std::set<int> u;
    for (const auto &al : l.alms)
      u.insert(alm_unit[al]);
    spans += u.size() > 1;
  }
  for (const PackedBlock &bl : a.whole.blocks) {
    std::set<int> u;
    for (const auto &r : bl.roles)
      if (r.first.rfind("x.", 0) != 0)
        u.insert(unit(r.second)), cells++;
    spans += u.size() > 1;
  }
  CHECK_EQ(spans, size_t(0));
  printf("d1: %zu ALMs, %zu chains, %zu LABs, %zu blocks; objects spanning a module boundary: %zu\n",
         a.whole.alms.size(), a.whole.chains.size(), a.whole.labs.size(), a.whole.blocks.size(), spans);
  CHECK_EQ(cells, nl.cells.size());
  alm::PackReqs r = alm::load_pack_reqs(nl, a.whole);
  CHECK(r.bad.empty());
  if (!r.bad.empty())
    fprintf(stderr, "illegal ALM: %s\n", r.bad[0].c_str());
}

int main(int argc, char **argv) {
  std::string in = std::string(QCV_TEST_DIR) + "/d1/synthetic.json", perm, mut, mutmod, flat;
  std::vector<std::pair<std::string, size_t>> expect;
  bool local = false;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--permuted" && i + 1 < argc)
      perm = argv[++i];
    else if (a == "--mutated" && i + 2 < argc)
      mut = argv[++i], mutmod = argv[++i];
    else if (a == "--flat" && i + 1 < argc)
      flat = argv[++i];
    else if (a == "--local")
      local = true;
    else if (a == "--expect" && i + 1 < argc) {
      std::string e = argv[++i];
      size_t eq = e.find('=');
      expect.push_back({e.substr(0, eq), size_t(atol(e.c_str() + eq + 1))});
    } else
      in = a;
  }
  for (const std::string &f : {in, perm, mut, flat})
    if (!f.empty() && !exists(f)) {
      printf("d1: %s absent: skipped\n", f.c_str());
      return 77;
    }
  Timer t;
  Netlist nl = read_yosys_json(in);
  printf("d1: %s: %zu cells, %zu kept modules, %zu instances, read in %.2f s\n", in.c_str(), nl.cells.size(),
         nl.modules.size(), nl.modinsts.size(), t.secs());
  CHECK(!nl.modules.empty());
  for (const ModuleDef &m : nl.modules) {
    printf("d1: module %s hash %s x%zu\n", m.name.c_str(), fmt_hex64(m.hash).c_str(), m.instances.size());
    CHECK_EQ(m.hash, m.def->module_hash());
  }
  for (auto &e : expect) {
    int32_t m = nl.find_module(e.first);
    CHECK(m >= 0);
    if (m >= 0)
      CHECK_EQ(nl.modules[m].instances.size(), e.second);
  }
  CHECK_EQ(nl.n_multi_driven, size_t(0));
  check_reader(nl);
  {
    Netlist again = read_yosys_json(in);
    CHECK_EQ(again.hash, nl.hash);
    CHECK(hashes(again) == hashes(nl));
  }
  if (!perm.empty()) {
    Netlist p = read_yosys_json(perm);
    CHECK_EQ(p.hash, nl.hash);
    CHECK(hashes(p) == hashes(nl));
  }
  if (!mut.empty()) {
    Netlist m = read_yosys_json(mut);
    CHECK(m.hash != nl.hash);
    auto a = hashes(nl), b = hashes(m);
    CHECK_EQ(a.size(), b.size());
    CHECK(a.count(mutmod) == 1);
    for (auto &e : a)
      if (e.first == mutmod)
        CHECK(b[e.first] != e.second);
      else
        CHECK_EQ(b[e.first], e.second);
  }
  if (!flat.empty()) {
    Netlist f = read_yosys_json(flat);
    CHECK(f.modules.empty() && f.modinsts.empty());
    for (const Cell &c : f.cells)
      CHECK(c.minst < 0);
  }
  PrepackOptions opt;
  opt.local = local;
  check_pack(nl, opt);
  printf("d1: %s in %.1f s\n", check_failures ? "FAIL" : "ok", t.secs());
  return check_result("d1");
}
