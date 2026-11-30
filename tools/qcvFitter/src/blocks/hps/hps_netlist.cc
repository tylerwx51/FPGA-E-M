// F2c: soc_system in a Yosys netlist (hps_netlist.h, docs/hps.md 5).
#include "blocks/hps/hps_netlist.h"
#include "blocks/hps/hps_map.h"
#include "util/text.h"

#include <algorithm>
#include <dirent.h>
#include <set>
#include <unistd.h>
#include <unordered_set>

namespace qcv {
namespace hps {

namespace {

bool is_soc(const Netlist &nl, const Cell &c) {
  return (c.kind == CellKind::BLACKBOX || c.kind == CellKind::OTHER) && is_soc_system_type(nl.type_name(c));
}

// Net of an output pin of a cell (before finalize: by scanning its pins).
int32_t cell_pin(const Netlist &nl, uint32_t c, const std::string &port, int bit = 0) {
  for (uint32_t i = nl.cells[c].pin_begin; i < nl.cells[c].pin_end; i++)
    if (nl.pins[i].bit == bit && nl.port_names[nl.pins[i].port] == port)
      return nl.pins[i].net;
  return -1;
}

const char *const kWait[2] = {"f2h_sdram0_waitrequest", "f2h_sdram1_waitrequest"};

} // namespace

void rewrite_netlist(Netlist &nl, std::vector<std::string> &notes) {
  int32_t soc = -1;
  for (uint32_t c = 0; c < nl.cells.size(); c++)
    if (is_soc(nl, nl.cells[c])) {
      if (soc >= 0)
        return; // two soc_system cells: asm refuses; leave the netlist as it is
      soc = int32_t(c);
    }
  if (soc < 0)
    return;
  const std::string base = nl.cells[size_t(soc)].name;
  std::unordered_set<std::string> names;
  for (const Net &n : nl.nets)
    names.insert(n.name);
  std::unordered_set<std::string> cnames;
  for (const Cell &c : nl.cells)
    cnames.insert(c.name);
  auto new_net = [&](const std::string &want) {
    std::string s = want;
    for (int k = 1; names.count(s); k++)
      s = want + "$" + std::to_string(k);
    names.insert(s);
    Net n;
    n.name = s;
    nl.nets.push_back(n);
    return int32_t(nl.nets.size() - 1);
  };
  auto new_cell = [&](const std::string &name, const char *type, CellKind kind, int32_t a, int32_t q) {
    if (cnames.count(name))
      throw Error("soc_system rewrite: cell name " + name + " is taken");
    Cell c;
    c.name = name;
    c.type = nl.intern_type(type);
    c.kind = kind;
    c.inst = nl.cells[size_t(soc)].inst;
    c.minst = -1;
    uint32_t ci = uint32_t(nl.cells.size());
    c.pin_begin = uint32_t(nl.pins.size());
    nl.pins.push_back({ci, nl.intern_port("A"), 0, PinDir::IN, a});
    nl.pins.push_back({ci, nl.intern_port("Q"), 0, PinDir::OUT, q});
    c.pin_end = uint32_t(nl.pins.size());
    c.param_begin = c.param_end = uint32_t(nl.params.size());
    nl.cells.push_back(c);
    cnames.insert(name);
  };
  // Readers of a net: every pin on it except the soc_system cell's own.
  auto readers = [&](int32_t net) {
    std::vector<uint32_t> v;
    for (uint32_t i = 0; i < nl.pins.size(); i++)
      if (nl.pins[i].net == net && nl.pins[i].cell != uint32_t(soc))
        v.push_back(i);
    return v;
  };
  auto is_port_net = [&](int32_t net) {
    for (const TopPort &tp : nl.ports)
      for (int32_t n : tp.nets)
        if (n == net)
          return true;
    return false;
  };
  // Moves every reader (pins, top-level ports, kept-module port maps) from a to b.
  auto move_readers = [&](int32_t a, int32_t b, const std::vector<uint32_t> &pins) {
    for (uint32_t i : pins)
      nl.pins[i].net = b;
    for (TopPort &tp : nl.ports)
      for (int32_t &n : tp.nets)
        if (n == a)
          n = b;
    for (ModInstance &I : nl.modinsts)
      for (int32_t &n : I.nets)
        if (n == a)
          n = b;
  };
  // waitrequest: the port inverter and the inverter back.
  for (int k = 0; k < 2; k++) {
    int32_t w = cell_pin(nl, uint32_t(soc), kWait[k]);
    if (w < NET_FIRST_REAL)
      continue;
    std::vector<uint32_t> rd = readers(w);
    if (rd.empty() && !is_port_net(w))
      continue; // unused
    std::string nn = base + "$" + kWait[k] + "$not";
    if (rd.size() == 1 && !is_port_net(w)) {
      const Cell &c = nl.cells[nl.pins[rd[0]].cell];
      if (c.kind == CellKind::NOT && c.name == nn)
        continue; // already in the canonical form
    }
    int32_t r = new_net(base + "$" + kWait[k] + "$cmd_ready");
    int32_t w2 = new_net(nl.nets[size_t(w)].name + "$hps");
    move_readers(w, w2, rd);
    new_cell(nn, "MISTRAL_NOT", CellKind::NOT, w, r);
    new_cell(base + "$" + kWait[k] + "$inv", "MISTRAL_NOT", CellKind::NOT, r, w2);
    notes.push_back("soc_system " + base + ": " + kWait[k] + " is the complement of the routed CMD_READY: " +
                    std::to_string(rd.size()) + " readers now read NOT(NOT(waitrequest)) through " + nn +
                    " (docs/hps.md 5)");
  }
  // h2f_reset_reset_n: a clock buffer in front of its readers.
  int32_t h = cell_pin(nl, uint32_t(soc), "h2f_reset_reset_n");
  if (h >= NET_FIRST_REAL) {
    std::vector<uint32_t> rd = readers(h);
    bool done = rd.size() == 1 && !is_port_net(h) && nl.cells[nl.pins[rd[0]].cell].kind == CellKind::CLKBUF &&
                nl.port_names[nl.pins[rd[0]].port] == "A";
    if (!done && (!rd.empty() || is_port_net(h))) {
      int32_t h2 = new_net(nl.nets[size_t(h)].name + "$gclk");
      move_readers(h, h2, rd);
      new_cell(base + "$h2f_reset$clkbuf", "MISTRAL_CLKBUF", CellKind::CLKBUF, h, h2);
      notes.push_back("soc_system " + base + ": h2f_reset_reset_n reaches the fabric only on a clock mux: " +
                      std::to_string(rd.size()) + " readers now read it through " + base +
                      "$h2f_reset$clkbuf (docs/hps.md 5)");
    }
  }
}

int32_t find_soc_cell(const Netlist &nl, std::string *err) {
  int32_t soc = -1;
  for (uint32_t c = 0; c < nl.cells.size(); c++)
    if (is_soc(nl, nl.cells[c])) {
      if (soc >= 0) {
        if (err)
          *err = "two soc_system cells (" + nl.cells[size_t(soc)].name + ", " + nl.cells[c].name + ")";
        return -1;
      }
      soc = int32_t(c);
    }
  return soc;
}

int32_t port_inverter(const Netlist &nl, uint32_t soc, int k) {
  int32_t w = nl.pin_net(soc, kWait[k]);
  if (w < NET_FIRST_REAL)
    return -1;
  const Net &N = nl.nets[size_t(w)];
  if (N.sink_end - N.sink_begin != 1)
    return -1;
  uint32_t c = nl.pins[nl.sinks[N.sink_begin]].cell;
  if (nl.cells[c].kind != CellKind::NOT || nl.pin_net(c, "A") != w)
    return -1;
  for (const TopPort &tp : nl.ports)
    for (int32_t n : tp.nets)
      if (n == w)
        return -1;
  return int32_t(c);
}

std::vector<uint32_t> ddr_pads(const Netlist &nl, uint32_t soc) {
  std::set<int32_t> mem;
  const Cell &S = nl.cells[soc];
  for (uint32_t i = S.pin_begin; i < S.pin_end; i++)
    if (nl.port_names[nl.pins[i].port].rfind("memory_", 0) == 0 && nl.pins[i].net >= NET_FIRST_REAL)
      mem.insert(nl.pins[i].net);
  std::vector<uint32_t> out;
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    CellKind k = nl.cells[c].kind;
    if (k != CellKind::IB && k != CellKind::OB && k != CellKind::IO)
      continue;
    for (uint32_t i = nl.cells[c].pin_begin; i < nl.cells[c].pin_end; i++)
      if (nl.port_names[nl.pins[i].port] != "PAD" && mem.count(nl.pins[i].net)) {
        out.push_back(c);
        break;
      }
  }
  return out;
}

std::string default_shell_dir() {
  if (const char *e = getenv("QCV_SRC"))
    return std::string(e) + "/shell";
  char b[4096];
  ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
  if (n <= 0)
    return "";
  std::string exe(b, size_t(n));
  return exe.substr(0, exe.rfind('/')) + "/../shell";
}

std::string first_shell_in(const std::string &dir) {
  std::vector<std::string> v;
  if (DIR *d = opendir(dir.c_str())) {
    while (dirent *e = readdir(d)) {
      std::string f = e->d_name;
      if (f.size() > 6 && f.substr(f.size() - 6) == ".shell")
        v.push_back(dir + "/" + f);
    }
    closedir(d);
  }
  std::sort(v.begin(), v.end());
  return v.empty() ? "" : v[0];
}

} // namespace hps
} // namespace qcv
