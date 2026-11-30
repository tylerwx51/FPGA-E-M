// Yosys `write_json` reader (see netlist.h).
//
// Net names: each bit takes its name from the `netnames` entry that covers it
// and ranks best by (visible before hidden, fewer '$', shorter, then
// lexicographic). A multi-bit entry names bit i "name[offset+i]" (reversed
// when `upto`). Bits no entry covers are "$bit<N>" with N the Yosys bit id;
// a name taken twice gets "$b<N>" appended. All of this depends only on the
// JSON content, so names are stable for an unchanged netlist.
#include "netlist/netlist.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/m10k/m10k.h"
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

// D1: an instance of a kept module, read from the parent's cells and expanded
// after the parent has been read and its nets named.
struct PendingInst {
  std::string name, type;
  std::vector<std::pair<std::string, std::vector<int32_t>>> conns; // port -> outer nets per bit
};

struct Reader {
  JsonCursor &j;
  Netlist &nl;
  std::vector<int32_t> bit_net; // Yosys bit id -> net index (-1 none)
  std::vector<int64_t> net_bit; // net index -> Yosys bit id (-1 constants)
  const std::unordered_set<std::string> *defs = nullptr; // D1: module definitions to expand
  std::vector<PendingInst> pending;
  std::unordered_set<std::string> taken; // net names in use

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
      if (defs && defs->count(nl.type_names[c.type])) {
        // D1: instance of a kept module; its pins are not cells' pins
        PendingInst pi;
        pi.name = c.name;
        pi.type = nl.type_names[c.type];
        for (uint32_t i = c.pin_begin; i < uint32_t(nl.pins.size()); i++) {
          const std::string &pn = nl.port_names[nl.pins[i].port];
          if (pi.conns.empty() || pi.conns.back().first != pn)
            pi.conns.push_back({pn, {}});
          auto &v = pi.conns.back().second;
          if (v.size() <= nl.pins[i].bit)
            v.resize(size_t(nl.pins[i].bit) + 1, -1);
          v[nl.pins[i].bit] = nl.pins[i].net;
        }
        nl.pins.resize(c.pin_begin);
        nl.params.resize(c.param_begin);
        pending.push_back(std::move(pi));
        continue;
      }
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

// D1 (docs/modules.md): reads one module of the JSON as a netlist, expanding
// instances of other module definitions in it (kept modules of the
// hierarchical flow) into its cells and nets. Each definition is read once,
// as a netlist of its own (ModuleDef::def), and copied per instance.
struct Loader {
  JsonCursor &j;
  std::string fname;
  std::vector<ModuleInfo> mods;
  std::unordered_set<std::string> blackboxes, defs;
  std::unordered_map<std::string, std::shared_ptr<const Netlist>> cache;
  std::vector<std::string> stack;

  Loader(JsonCursor &jc, const std::string &f) : j(jc), fname(f) {}
  bool rewrites = true; // F2c

  const ModuleInfo &info(const std::string &name) {
    for (const auto &m : mods)
      if (m.name == name)
        return m;
    fail(fname + ": module " + name + " not found");
  }

  std::shared_ptr<const Netlist> def(const std::string &name) {
    auto it = cache.find(name);
    if (it != cache.end())
      return it->second;
    if (std::find(stack.begin(), stack.end(), name) != stack.end())
      fail(fname + ": module " + name + " instantiates itself");
    stack.push_back(name);
    auto d = std::make_shared<Netlist>(read(info(name)));
    stack.pop_back();
    cache[name] = d;
    return d;
  }

  // Union-find over global nets for port feed-throughs (an input and an
  // output port of a module on one net: the two outer nets are one).
  std::vector<int32_t> uf;
  int32_t find(int32_t n) {
    if (n < 0 || size_t(n) >= uf.size())
      return n;
    while (uf[n] != n)
      n = uf[n] = uf[uf[n]];
    return n;
  }

  int32_t module_index(Netlist &nl, const std::shared_ptr<const Netlist> &d) {
    int32_t m = nl.find_module(d->top);
    if (m >= 0)
      return m;
    ModuleDef md;
    md.name = d->top;
    md.hash = d->module_hash();
    md.def = d;
    nl.modules.push_back(std::move(md));
    return int32_t(nl.modules.size() - 1);
  }

  void expand(Netlist &nl, Reader &r, const PendingInst &p, std::vector<std::string> &notes) {
    std::shared_ptr<const Netlist> dp = def(p.type);
    const Netlist &d = *dp;
    int32_t gm = module_index(nl, dp);
    int32_t mi = int32_t(nl.modinsts.size());
    nl.modinsts.emplace_back();
    nl.modules[gm].instances.push_back(mi);
    {
      ModInstance &I = nl.modinsts[mi];
      I.path = p.name;
      I.module = gm;
    }
    nl.intern_instance(p.name);
    // Nested kept instances of the definition, copied with the path prefix.
    int32_t nbase = int32_t(nl.modinsts.size());
    for (const ModInstance &q : d.modinsts) {
      ModInstance c;
      c.path = p.name + "." + q.path;
      c.module = module_index(nl, d.modules[q.module].def);
      c.parent = q.parent < 0 ? mi : nbase + q.parent;
      nl.modules[c.module].instances.push_back(int32_t(nl.modinsts.size()));
      nl.modinsts.push_back(std::move(c));
    }
    auto map_minst = [&](int32_t q) { return q < 0 ? mi : nbase + q; };
    // Local nets: ports bind to the outer nets, the rest are new.
    std::vector<int32_t> lmap(d.nets.size(), -1);
    for (int i = 0; i < NET_FIRST_REAL; i++)
      lmap[i] = i;
    for (const TopPort &tp : d.ports) {
      const std::vector<int32_t> *outer = nullptr;
      for (const auto &c : p.conns)
        if (c.first == tp.name)
          outer = &c.second;
      for (size_t b = 0; b < tp.nets.size(); b++) {
        int32_t ln = tp.nets[b];
        int32_t on = outer && b < outer->size() ? (*outer)[b] : -1;
        if (ln < NET_FIRST_REAL) {
          if (on >= NET_FIRST_REAL)
            notes.push_back("instance " + p.name + " port " + tp.name + "[" + std::to_string(b) +
                            "] is a constant inside " + d.top + "; its outer net has no driver from the instance");
          continue;
        }
        if (on < 0 || (on < NET_FIRST_REAL && tp.dir != PinDir::IN))
          continue; // open, or an output connected to nothing: gets a net of its own
        if (on < NET_FIRST_REAL)
          notes.push_back("instance " + p.name + " input " + tp.name + "[" + std::to_string(b) +
                          "] is tied to a constant (synth/hier.py ties gives it a driver)");
        if (lmap[ln] < 0) {
          lmap[ln] = on;
        } else if (find(lmap[ln]) != find(on)) {
          int32_t a = find(lmap[ln]), c = find(on);
          if (a < NET_FIRST_REAL || c < NET_FIRST_REAL) {
            notes.push_back("instance " + p.name + ": port " + tp.name + " joins a constant and a net; not merged");
            continue;
          }
          if (uf.size() < nl.nets.size()) {
            size_t o = uf.size();
            uf.resize(nl.nets.size());
            for (size_t k = o; k < uf.size(); k++)
              uf[k] = int32_t(k);
          }
          uf[std::max(a, c)] = std::min(a, c);
        }
      }
    }
    for (size_t ln = NET_FIRST_REAL; ln < d.nets.size(); ln++) {
      if (lmap[ln] >= 0)
        continue;
      Net n;
      n.name = p.name + "." + d.nets[ln].name;
      n.minst = map_minst(d.nets[ln].minst);
      if (!r.taken.insert(n.name).second) {
        n.name += "$b" + std::to_string(nl.nets.size());
        r.taken.insert(n.name);
      }
      lmap[ln] = int32_t(nl.nets.size());
      nl.nets.push_back(std::move(n));
    }
    // Cells.
    uint32_t cbase = uint32_t(nl.cells.size());
    std::vector<uint16_t> tmap(d.type_names.size()), pmap(d.port_names.size()), kmap(d.param_names.size());
    for (size_t k = 0; k < d.type_names.size(); k++)
      tmap[k] = nl.intern_type(d.type_names[k]);
    for (size_t k = 0; k < d.port_names.size(); k++)
      pmap[k] = nl.intern_port(d.port_names[k]);
    for (size_t k = 0; k < d.param_names.size(); k++)
      kmap[k] = nl.intern_param(d.param_names[k]);
    for (const Cell &dc : d.cells) {
      Cell c;
      c.name = p.name + "." + dc.name;
      c.type = tmap[dc.type];
      c.kind = dc.kind;
      const std::string &ip = d.instances[dc.inst].path;
      c.inst = nl.intern_instance(ip.empty() ? p.name : p.name + "." + ip);
      c.minst = map_minst(dc.minst);
      uint32_t ci = uint32_t(nl.cells.size());
      c.pin_begin = uint32_t(nl.pins.size());
      for (uint32_t k = dc.pin_begin; k < dc.pin_end; k++) {
        const Pin &dp = d.pins[k];
        nl.pins.push_back({ci, pmap[dp.port], dp.bit, dp.dir, dp.net < 0 ? -1 : lmap[dp.net]});
      }
      c.pin_end = uint32_t(nl.pins.size());
      c.param_begin = uint32_t(nl.params.size());
      for (uint32_t k = dc.param_begin; k < dc.param_end; k++)
        nl.params.push_back({kmap[d.params[k].key], d.params[k].value});
      c.param_end = uint32_t(nl.params.size());
      nl.cells.push_back(std::move(c));
    }
    ModInstance &I = nl.modinsts[mi];
    I.cells.resize(d.cells.size());
    for (size_t k = 0; k < d.cells.size(); k++)
      I.cells[k] = cbase + uint32_t(k);
    I.nets = lmap;
    for (size_t q = 0; q < d.modinsts.size(); q++) {
      ModInstance &Q = nl.modinsts[nbase + q];
      for (uint32_t c : d.modinsts[q].cells)
        Q.cells.push_back(cbase + c);
      for (int32_t n : d.modinsts[q].nets)
        Q.nets.push_back(n < 0 ? -1 : lmap[n]);
    }
  }

  Netlist read(const ModuleInfo &m) {
    Netlist nl;
    nl.source = fname;
    nl.nets.resize(NET_FIRST_REAL);
    nl.top = m.name;
    Reader r(j, nl);
    r.defs = &defs;
    std::vector<NetName> nns;
    if (m.ports) {
      j.seek(m.ports);
      r.read_ports();
    }
    if (m.cells) {
      j.seek(m.cells);
      r.read_cells();
    }
    if (m.netnames) {
      j.seek(m.netnames);
      r.read_netnames(nns);
    }
    for (Cell &c : nl.cells)
      c.kind = cell_kind_from_type(nl.type_names[c.type], blackboxes.count(nl.type_names[c.type]) != 0);
    r.name_nets(nns);
    std::vector<PendingInst> pend = std::move(r.pending);
    std::vector<std::string> notes;
    uf.clear();
    for (const PendingInst &p : pend)
      expand(nl, r, p, notes);
    if (!uf.empty()) {
      // Feed-throughs: one net per merged set.
      for (Pin &p : nl.pins)
        p.net = find(p.net);
      for (TopPort &tp : nl.ports)
        for (int32_t &n : tp.nets)
          n = find(n);
      for (ModInstance &I : nl.modinsts)
        for (int32_t &n : I.nets)
          n = find(n);
      for (size_t n = NET_FIRST_REAL; n < uf.size(); n++)
        if (uf[n] != int32_t(n))
          notes.push_back("net " + nl.nets[n].name + " is the same as " + nl.nets[find(int32_t(n))].name +
                          " (a module port feed-through); it has no pins");
      uf.clear();
    }
    if (rewrites) {
      m10k::tie_constant_data(nl, notes); // F2c: constant-0 M10K write data gets a driver (m10k_ties.cc)
      hps::rewrite_netlist(nl, notes);
    } // F2c: waitrequest inversion, h2f_reset clock buffer (blocks/hps/hps_netlist.h)
    nl.finalize();
    for (auto &n : notes)
      if (nl.issues.size() < 200)
        nl.issues.push_back(n);
    return nl;
  }
};

} // namespace

Netlist read_yosys_json_buffer(const char *data, size_t size, const std::string &fname, const ReadOptions &opt) {
  JsonCursor j(data, size, fname);
  Loader L(j, fname);
  L.rewrites = opt.fitter_rewrites;
  std::vector<ModuleInfo> &mods = L.mods;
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
            std::string v;
            char t = j.peek();
            if (t == '"')
              v = std::string(j.string());
            else if (t == 'n')
              v = std::to_string(j.integer());
            else
              j.skip();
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
  for (const auto &m : mods) {
    if (m.blackbox)
      L.blackboxes.insert(m.name);
    else if (m.cells)
      L.defs.insert(m.name); // D1: a module with a body; its instances are expanded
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
  return L.read(*top);
}

Netlist read_yosys_json(const std::string &path, const ReadOptions &opt) {
  MappedFile f(path);
  return read_yosys_json_buffer(f.data(), f.size(), path, opt);
}

} // namespace qcv
