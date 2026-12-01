// D1 per-module prepack (see modpack.h, docs/modules.md section 4).
#include "prepack/modpack.h"
#include "util/text.h"

#include <cstdio>

namespace qcv {

Netlist extract_cells(const Netlist &nl, const std::vector<uint8_t> &mark, const std::string &top) {
  Netlist s;
  s.top = top;
  s.source = nl.source;
  s.nets.resize(NET_FIRST_REAL);
  for (int i = 0; i < NET_FIRST_REAL; i++)
    s.nets[i].name = nl.nets[i].name;
  std::vector<int32_t> nmap(nl.nets.size(), -1);
  for (int i = 0; i < NET_FIRST_REAL; i++)
    nmap[i] = i;
  auto net = [&](int32_t n) -> int32_t {
    if (n < 0)
      return -1;
    if (nmap[n] < 0) {
      nmap[n] = int32_t(s.nets.size());
      Net x;
      x.name = nl.nets[n].name;
      x.minst = nl.nets[n].minst;
      s.nets.push_back(std::move(x));
    }
    return nmap[n];
  };
  for (uint32_t ci = 0; ci < nl.cells.size(); ci++) {
    if (!mark[ci])
      continue;
    const Cell &c = nl.cells[ci];
    Cell d;
    d.name = c.name;
    d.type = s.intern_type(nl.type_names[c.type]);
    d.kind = c.kind;
    d.inst = s.intern_instance(nl.instances[c.inst].path);
    d.minst = c.minst;
    uint32_t di = uint32_t(s.cells.size());
    d.pin_begin = uint32_t(s.pins.size());
    for (uint32_t k = c.pin_begin; k < c.pin_end; k++) {
      const Pin &p = nl.pins[k];
      s.pins.push_back({di, s.intern_port(nl.port_names[p.port]), p.bit, p.dir, net(p.net)});
    }
    d.pin_end = uint32_t(s.pins.size());
    d.param_begin = uint32_t(s.params.size());
    for (uint32_t k = c.param_begin; k < c.param_end; k++)
      s.params.push_back({s.intern_param(nl.param_names[nl.params[k].key]), nl.params[k].value});
    d.param_end = uint32_t(s.params.size());
    s.cells.push_back(std::move(d));
  }
  // Original top-level ports that touch the extracted cells.
  std::vector<uint8_t> is_port(nl.nets.size(), 0);
  for (const TopPort &tp : nl.ports) {
    bool touch = false;
    for (int32_t n : tp.nets)
      touch |= n >= NET_FIRST_REAL && nmap[n] >= 0;
    if (!touch)
      continue;
    TopPort q;
    q.name = tp.name;
    q.dir = tp.dir;
    for (int32_t n : tp.nets) {
      q.nets.push_back(net(n));
      if (n >= 0)
        is_port[n] = 1;
    }
    s.ports.push_back(std::move(q));
  }
  // Boundary nets: one port bit each.
  for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
    if (nmap[n] < 0 || is_port[n])
      continue;
    const Net &N = nl.nets[n];
    bool driven_out = N.dkind == DriverKind::CELL && !mark[nl.pins[N.driver].cell];
    bool sink_out = false;
    for (uint32_t k = N.sink_begin; k < N.sink_end && !sink_out; k++)
      sink_out = !mark[nl.pins[nl.sinks[k]].cell];
    if (!driven_out && !sink_out)
      continue;
    TopPort q;
    q.name = "$qcv$boundary$" + N.name;
    q.dir = driven_out ? PinDir::IN : PinDir::OUT;
    q.nets.push_back(nmap[n]);
    s.ports.push_back(std::move(q));
  }
  s.finalize();
  return s;
}

PackedNetlist replicate_pack(const Netlist &nl, const Netlist &def, const PackedNetlist &local, int32_t inst) {
  const ModInstance &I = nl.modinsts[inst];
  auto cell = [&](const std::string &ln) -> std::string {
    if (ln.empty())
      return ln;
    int32_t c = def.find_cell(ln);
    if (c < 0)
      throw Error("replicate_pack: " + def.top + " has no cell " + ln);
    return nl.cells[I.cells[c]].name;
  };
  auto net = [&](const std::string &ln) -> std::string {
    if (ln == "-" || ln.empty())
      return ln;
    int32_t n = def.find_net(ln);
    if (n < 0)
      throw Error("replicate_pack: " + def.top + " has no net " + ln);
    if (n < NET_FIRST_REAL)
      return ln;
    int32_t g = I.nets[n];
    if (g < NET_FIRST_REAL)
      throw Error("replicate_pack: net " + ln + " of instance " + I.path +
                  " is a constant there (an instance port tied to a constant; synth/hier.py ties gives it a driver)");
    return nl.nets[g].name;
  };
  auto obj = [&](const std::string &n) { return I.path + "." + n; };
  PackedNetlist o;
  o.header = local.header;
  o.header.netlist = fmt_hex64(nl.hash);
  o.header.meta.clear();
  for (const PackedAlm &a : local.alms) {
    PackedAlm b = a;
    b.name = obj(a.name);
    for (auto &c : b.cell)
      c = cell(c);
    for (auto &v : b.in)
      for (auto &n : v)
        n = net(n);
    for (auto &c : b.absorbed)
      c = cell(c);
    for (auto &kv : b.ext)
      if (kv.first == "x.tout" || kv.first == "x.bout")
        kv.second = escape_name(net(unescape_name(kv.second)));
    o.alms.push_back(std::move(b));
  }
  for (const PackedChain &c : local.chains) {
    PackedChain d;
    d.name = obj(c.name);
    for (auto &a : c.alms)
      d.alms.push_back(obj(a));
    o.chains.push_back(std::move(d));
  }
  for (const PackedLab &l : local.labs) {
    PackedLab d = l;
    d.name = obj(l.name);
    for (auto &a : d.alms)
      a = obj(a);
    o.labs.push_back(std::move(d));
  }
  for (const PackedBlock &b : local.blocks) {
    PackedBlock d = b;
    d.name = obj(b.name);
    for (auto &r : d.roles)
      if (r.first.rfind("x.", 0) != 0)
        r.second = cell(r.second);
    o.blocks.push_back(std::move(d));
  }
  return o;
}

static void append(PackedNetlist &to, PackedNetlist &&from) {
  for (auto &a : from.alms)
    to.alms.push_back(std::move(a));
  for (auto &c : from.chains)
    to.chains.push_back(std::move(c));
  for (auto &l : from.labs)
    to.labs.push_back(std::move(l));
  for (auto &b : from.blocks)
    to.blocks.push_back(std::move(b));
}

HierPack prepack_modules(const Netlist &nl, const PrepackOptions &opt) {
  HierPack R;
  R.cells = nl.cells.size();
  std::vector<std::vector<int32_t>> roots(nl.modules.size());
  for (size_t i = 0; i < nl.modinsts.size(); i++)
    if (nl.modinsts[i].parent < 0)
      roots[nl.modinsts[i].module].push_back(int32_t(i));
  // Every input bit of every root instance must be a real net.
  for (size_t m = 0; m < nl.modules.size(); m++) {
    const Netlist &def = *nl.modules[m].def;
    for (int32_t i : roots[m])
      for (const TopPort &tp : def.ports)
        for (size_t b = 0; b < tp.nets.size(); b++) {
          int32_t ln = tp.nets[b];
          if (ln >= NET_FIRST_REAL && nl.modinsts[i].nets[ln] < NET_FIRST_REAL)
            throw Error("prepack: instance " + nl.modinsts[i].path + " port " + tp.name + "[" + std::to_string(b) +
                        "] is tied to a constant; run synth/hier.py ties (synth/run.sh does) so it has a driver");
        }
  }
  // Glue.
  std::vector<uint8_t> mark(nl.cells.size(), 0);
  for (size_t c = 0; c < nl.cells.size(); c++)
    mark[c] = nl.cells[c].minst < 0;
  Netlist glue = extract_cells(nl, mark, nl.top);
  PackedNetlist gp = prepack(glue, opt, R.glue);
  R.glue_alms = gp.alms.size();
  R.whole.header = gp.header;
  R.whole.header.netlist = fmt_hex64(nl.hash);
  append(R.whole, std::move(gp));
  // Modules, once each, replicated in instance order.
  for (size_t m = 0; m < nl.modules.size(); m++) {
    if (roots[m].empty())
      continue;
    ModulePack mp;
    mp.module = int32_t(m);
    mp.instances = roots[m];
    PrepackOptions mopt = opt; // A1: modules may be packed with their own locality
    if (opt.module_local >= 0)
      mopt.local = opt.module_local != 0;
    mp.pack = prepack(*nl.modules[m].def, mopt, mp.st);
    mp.pack.header.netlist = fmt_hex64(nl.modules[m].hash);
    R.modules.push_back(std::move(mp));
  }
  for (size_t i = 0; i < nl.modinsts.size(); i++) {
    if (nl.modinsts[i].parent >= 0)
      continue;
    for (const ModulePack &mp : R.modules)
      if (mp.module == nl.modinsts[i].module) {
        R.module_alms += mp.pack.alms.size();
        append(R.whole, replicate_pack(nl, *nl.modules[mp.module].def, mp.pack, int32_t(i)));
      }
  }
  return R;
}

std::string HierPack::text() const {
  std::string o;
  char buf[512];
  snprintf(buf, sizeof buf, "modules   %zu kept modules packed once each; glue %zu ALMs, module instances %zu ALMs, total %zu\n",
           modules.size(), glue_alms, module_alms, glue_alms + module_alms);
  o += buf;
  for (const ModulePack &mp : modules) {
    size_t blocks = mp.pack.blocks.size();
    snprintf(buf, sizeof buf, "  module  %s: %zu ALMs, %zu chains, %zu MLAB LABs, %zu blocks per instance; x%zu instances\n",
             mp.pack.header.netlist.c_str(), mp.pack.alms.size(), mp.pack.chains.size(), mp.pack.labs.size(), blocks,
             mp.instances.size());
    o += buf;
  }
  return o;
}

std::string write_module_pack(const Netlist &nl, const ModulePack &mp) {
  PackedNetlist p = mp.pack;
  const ModuleDef &md = nl.modules[mp.module];
  p.header.scope.clear();
  p.header.meta.clear();
  p.header.meta.push_back({"module", escape_name(md.name)});
  p.header.meta.push_back({"module-hash", fmt_hex64(md.hash)});
  p.header.meta.push_back({"design-netlist", fmt_hex64(nl.hash)});
  p.header.meta.push_back({"instances", std::to_string(mp.instances.size())});
  p.header.meta.push_back({"names", "module-local: cells and objects are <instance path>.<name>; port nets map through the instance's port map"});
  return write_pack(p);
}

std::string write_port_map(const Netlist &nl, int32_t module) {
  const ModuleDef &md = nl.modules[module];
  const Netlist &def = *md.def;
  std::string o = "# qcvfitter port map (D1): module-local port net -> global net, per instance\n";
  o += "module " + escape_name(md.name) + " " + fmt_hex64(md.hash) + "\n";
  for (int32_t i : md.instances) {
    const ModInstance &I = nl.modinsts[i];
    o += "inst " + escape_name(I.path) + "\n";
    for (const TopPort &tp : def.ports)
      for (int32_t ln : tp.nets) {
        int32_t g = ln >= 0 ? I.nets[ln] : -1;
        o += std::string("port ") + (tp.dir == PinDir::IN ? "in " : tp.dir == PinDir::OUT ? "out " : "inout ") +
             escape_name(def.nets[ln].name) + " " + (g >= 0 ? escape_name(nl.nets[g].name) : "-") + "\n";
      }
  }
  return o;
}

} // namespace qcv
