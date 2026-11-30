// Yosys `write_json` reader (see netlist.h).
//
// Net names: each bit takes its name from the `netnames` entry that covers it
// and ranks best by (visible before hidden, fewer '$', shorter, then
// lexicographic). A multi-bit entry names bit i "name[offset+i]" (reversed
// when `upto`). Bits no entry covers are "$bit<N>" with N the Yosys bit id;
// a name taken twice gets "$b<N>" appended. All of this depends only on the
// JSON content, so names are stable for an unchanged netlist.
#include "netlist/netlist.h"
#include "util/json.h"
#include "util/text.h"

#include <algorithm>
#include <unordered_set>

namespace qcv {

namespace {

struct NetName {
  std::string name;
  bool hidden;
  int offset = 0;
  bool upto = false;
  std::vector<int64_t> bits; // -1 for constants
};

struct Reader {
  JsonCursor &j;
  Netlist &nl;
  std::vector<int32_t> bit_net; // Yosys bit id -> net index (-1 none)
  std::vector<int64_t> net_bit; // net index -> Yosys bit id (-1 constants)

  Reader(JsonCursor &jc, Netlist &n) : j(jc), nl(n), net_bit(n.nets.size(), -1) {}

  int32_t net_of_bit(int64_t b) {
    if (b < 0)
      j.error("negative bit id");
    if (size_t(b) >= bit_net.size())
      bit_net.resize(size_t(b) * 2 + 16, -1);
    int32_t &n = bit_net[size_t(b)];
    if (n < 0) {
      n = int32_t(nl.nets.size());
      nl.nets.emplace_back();
      net_bit.push_back(b);
    }
    return n;
  }

  // One element of a "bits" array: an integer bit id or "0" "1" "x" "z".
  int32_t read_bit() {
    char t = j.peek();
    if (t == 'n')
      return net_of_bit(j.integer());
    if (t == '"') {
      std::string_view s = j.string();
      if (s == "0")
        return NET_CONST0;
      if (s == "1")
        return NET_CONST1;
      if (s == "x")
        return NET_CONSTX;
      if (s == "z")
        return NET_CONSTZ;
      j.error("bad bit value '" + std::string(s) + "'");
    }
    j.error("bad bit value");
  }

  static PinDir dir_of(std::string_view s) {
    if (s == "input")
      return PinDir::IN;
    if (s == "output")
      return PinDir::OUT;
    if (s == "inout")
      return PinDir::INOUT;
    return PinDir::UNKNOWN;
  }

  std::string value_string() {
    char t = j.peek();
    if (t == '"')
      return std::string(j.string());
    if (t == 'n')
      return std::to_string(j.integer());
    j.skip();
    return std::string();
  }

  void read_ports() {
    std::string_view k;
    j.begin_object();
    while (j.next_key(k)) {
      TopPort tp;
      tp.name = std::string(k);
      tp.dir = PinDir::UNKNOWN;
      std::string_view f;
      j.begin_object();
      while (j.next_key(f)) {
        if (f == "direction")
          tp.dir = dir_of(j.string());
        else if (f == "bits") {
          j.begin_array();
          while (j.next_elem())
            tp.nets.push_back(read_bit());
        } else
          j.skip();
      }
      nl.ports.push_back(std::move(tp));
    }
  }

  void read_cells() {
    std::string_view k;
    std::vector<std::pair<uint16_t, PinDir>> dirs;
    std::string hdlname;
    j.begin_object();
    while (j.next_key(k)) {
      Cell c;
      c.name = std::string(k);
      c.kind = CellKind::OTHER;
      c.type = 0;
      c.pin_begin = c.pin_end = uint32_t(nl.pins.size());
      c.param_begin = c.param_end = uint32_t(nl.params.size());
      uint32_t ci = uint32_t(nl.cells.size());
      dirs.clear();
      hdlname.clear();
      bool have_type = false;
      std::string_view f;
      j.begin_object();
      while (j.next_key(f)) {
        if (f == "type") {
          c.type = nl.intern_type(j.string());
          have_type = true;
        } else if (f == "parameters") {
          std::string_view pk;
          j.begin_object();
          while (j.next_key(pk)) {
            uint16_t key = nl.intern_param(pk);
            nl.params.push_back({key, value_string()});
          }
        } else if (f == "attributes") {
          std::string_view ak;
          j.begin_object();
          while (j.next_key(ak)) {
            if (ak == "hdlname")
              hdlname = value_string();
            else
              j.skip();
          }
        } else if (f == "port_directions") {
          std::string_view pk;
          j.begin_object();
          while (j.next_key(pk)) {
            uint16_t port = nl.intern_port(pk);
            dirs.emplace_back(port, dir_of(j.string()));
          }
        } else if (f == "connections") {
          std::string_view pk;
          j.begin_object();
          while (j.next_key(pk)) {
            uint16_t port = nl.intern_port(pk);
            uint16_t bit = 0;
            j.begin_array();
            while (j.next_elem())
              nl.pins.push_back({ci, port, bit++, PinDir::UNKNOWN, read_bit()});
          }
        } else {
          j.skip();
        }
      }
      if (!have_type)
        j.error("cell " + c.name + " has no type");
      c.pin_end = uint32_t(nl.pins.size());
      c.param_end = uint32_t(nl.params.size());
      for (uint32_t i = c.pin_begin; i < c.pin_end; i++)
        for (auto &d : dirs)
          if (d.first == nl.pins[i].port) {
            nl.pins[i].dir = d.second;
            break;
          }
      c.inst = nl.intern_instance(hdlname.empty() ? instance_path_from_name(c.name)
                                                  : instance_path_from_hdlname(hdlname));
      nl.cells.push_back(std::move(c));
    }
  }

  void read_netnames(std::vector<NetName> &out) {
    std::string_view k;
    j.begin_object();
    while (j.next_key(k)) {
      NetName nn;
      nn.name = std::string(k);
      nn.hidden = false;
      std::string_view f;
      j.begin_object();
      while (j.next_key(f)) {
        if (f == "hide_name")
          nn.hidden = j.integer() != 0;
        else if (f == "offset")
          nn.offset = int(j.integer());
        else if (f == "upto")
          nn.upto = j.integer() != 0;
        else if (f == "bits") {
          j.begin_array();
          while (j.next_elem()) {
            if (j.peek() == 'n')
              nn.bits.push_back(j.integer());
            else {
              j.skip();
              nn.bits.push_back(-1);
            }
          }
        } else
          j.skip();
      }
      out.push_back(std::move(nn));
    }
  }

  void name_nets(const std::vector<NetName> &nns) {
    static const char *const cname[] = {"$const0", "$const1", "$constx", "$constz"};
    for (int i = 0; i < NET_FIRST_REAL; i++)
      nl.nets[i].name = cname[i];
    // Best entry per net: index into nns and bit position.
    std::vector<std::pair<int32_t, int32_t>> best(nl.nets.size(), {-1, -1});
    auto dollars = [](const std::string &s) { return std::count(s.begin(), s.end(), '$'); };
    auto better = [&](const NetName &a, const NetName &b) {
      if (a.hidden != b.hidden)
        return !a.hidden;
      auto da = dollars(a.name), db = dollars(b.name);
      if (da != db)
        return da < db;
      if (a.name.size() != b.name.size())
        return a.name.size() < b.name.size();
      return a.name < b.name;
    };
    for (int32_t e = 0; e < int32_t(nns.size()); e++) {
      const NetName &nn = nns[e];
      for (int32_t i = 0; i < int32_t(nn.bits.size()); i++) {
        int64_t b = nn.bits[i];
        if (b < 0 || size_t(b) >= bit_net.size() || bit_net[size_t(b)] < 0)
          continue; // bit not used by any cell or port
        auto &cur = best[bit_net[size_t(b)]];
        if (cur.first < 0 || better(nn, nns[cur.first]))
          cur = {e, i};
      }
    }
    std::unordered_set<std::string> taken;
    taken.reserve(nl.nets.size() * 2);
    for (int i = 0; i < NET_FIRST_REAL; i++)
      taken.insert(nl.nets[i].name);
    for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
      std::string name;
      if (best[n].first < 0) {
        name = "$bit" + std::to_string(net_bit[n]);
      } else {
        const NetName &nn = nns[best[n].first];
        int w = int(nn.bits.size());
        int i = best[n].second;
        if (w == 1 && nn.offset == 0)
          name = nn.name;
        else
          name = nn.name + "[" + std::to_string(nn.offset + (nn.upto ? w - 1 - i : i)) + "]";
      }
      if (!taken.insert(name).second) {
        name += "$b" + std::to_string(net_bit[n]);
        taken.insert(name);
      }
      nl.nets[n].name = std::move(name);
    }
  }
};

struct ModuleInfo {
  std::string name;
  bool top = false, blackbox = false;
  size_t ports = 0, cells = 0, netnames = 0; // value offsets, 0 = absent
};

} // namespace

Netlist read_yosys_json_buffer(const char *data, size_t size, const std::string &fname, const ReadOptions &opt) {
  JsonCursor j(data, size, fname);
  Netlist nl;
  nl.source = fname;
  nl.nets.resize(NET_FIRST_REAL);
  Reader r(j, nl);

  std::vector<ModuleInfo> mods;
  std::string_view k;
  j.begin_object();
  while (j.next_key(k)) {
    if (k != "modules") {
      j.skip();
      continue;
    }
    std::string_view mk;
    j.begin_object();
    while (j.next_key(mk)) {
      ModuleInfo mi;
      mi.name = std::string(mk);
      std::string_view f;
      j.begin_object();
      while (j.next_key(f)) {
        if (f == "attributes") {
          std::string_view ak;
          j.begin_object();
          while (j.next_key(ak)) {
            bool is_top = ak == "top", is_bb = ak == "blackbox";
            std::string v = r.value_string();
            bool set = v.find_first_not_of("0 ") != std::string::npos;
            if (is_top)
              mi.top = set;
            if (is_bb)
              mi.blackbox = set;
          }
        } else if (f == "ports") {
          mi.ports = j.offset();
          j.skip();
        } else if (f == "cells") {
          mi.cells = j.offset();
          j.skip();
        } else if (f == "netnames") {
          mi.netnames = j.offset();
          j.skip();
        } else {
          j.skip();
        }
      }
      mods.push_back(std::move(mi));
    }
  }

  const ModuleInfo *top = nullptr;
  std::unordered_set<std::string> blackboxes;
  for (const auto &m : mods) {
    if (m.blackbox)
      blackboxes.insert(m.name);
    if (!opt.top.empty() ? m.name == opt.top : m.top)
      top = &m;
  }
  if (!top) {
    // No top attribute: take the only module that is not a black box.
    for (const auto &m : mods)
      if (!m.blackbox && opt.top.empty()) {
        if (top)
          fail(fname + ": no module has the top attribute; pass the top module name");
        top = &m;
      }
  }
  if (!top)
    fail(fname + ": top module " + (opt.top.empty() ? std::string("(attribute top)") : opt.top) + " not found");
  nl.top = top->name;

  std::vector<NetName> nns;
  if (top->ports) {
    j.seek(top->ports);
    r.read_ports();
  }
  if (top->cells) {
    j.seek(top->cells);
    r.read_cells();
  }
  if (top->netnames) {
    j.seek(top->netnames);
    r.read_netnames(nns);
  }
  for (Cell &c : nl.cells)
    c.kind = cell_kind_from_type(nl.type_names[c.type], blackboxes.count(nl.type_names[c.type]) != 0);
  r.name_nets(nns);
  nl.finalize();
  return nl;
}

Netlist read_yosys_json(const std::string &path, const ReadOptions &opt) {
  MappedFile f(path);
  return read_yosys_json_buffer(f.data(), f.size(), path, opt);
}

} // namespace qcv
