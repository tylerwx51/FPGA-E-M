// Design D steps of `qcvfitter build --tiles` (flow.h, docs/tiles.md 5).
#include "tile/flow.h"

#include "alm/alm.h"
#include "constraints/constraints.h"
#include "prepack/modpack.h"
#include "route/check.h"
#include "route/router.h"
#include "util/text.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <set>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

namespace qcv::tile {

namespace {

bool exists(const std::string &p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0;
}

std::string self_exe() {
  char b[4096];
  ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
  if (n <= 0)
    throw Error("cannot find the qcvfitter binary (/proc/self/exe)");
  b[n] = 0;
  return b;
}

std::string safe(const std::string &s) {
  std::string o;
  for (char c : s)
    o += (isalnum((unsigned char)c) || c == '_' || c == '-') ? c : '_';
  return o;
}

struct ClassJob {
  int cls;
  std::string key, dir;
  bool hit = false;
  int rc = 0;
  double secs = 0;
  TileResult res;
};

// Per class: members' shifts, the representative, the cache key and entry.
std::vector<ClassJob> class_jobs(const Floorplan &fp, const BuildOptions &o) {
  std::string lk = fp.layout_key();
  std::vector<ClassJob> jobs;
  for (const FpClass &c : fp.classes) {
    std::vector<int> dys;
    for (int m : c.members)
      dys.push_back(fp.insts[size_t(m)].dy);
    const FpModule &M = fp.modules[size_t(c.module)];
    ClassJob j;
    j.cls = c.id;
    j.key = tile_key(M.need.hash, c.rep, dys, lk, o.fit);
    j.dir = o.cache + "/" + safe(M.need.name) + "-" + j.key;
    jobs.push_back(j);
  }
  return jobs;
}

std::string fit_args_text(const BuildOptions &o) {
  char b[256];
  snprintf(b, sizeof b, "--seed %d --lab-inputs %d --max-iters %d --period %.0f --budget %.3f --module-local %s",
           o.fit.seed, o.fit.lab_inputs, o.fit.max_iters, o.fit.period_ps, o.fit.budget, o.module_local > 0 ? "on" : "off");
  return b;
}

std::vector<Rect> tile_rects(const Floorplan &fp) {
  std::vector<Rect> r;
  for (const FpInst &i : fp.insts)
    if (i.cls >= 0)
      r.push_back(i.rect);
  return r;
}

} // namespace

bool parse_option(const std::string &a, const std::string &v, BuildOptions &o) {
  if (a == "--tile-cache")
    o.cache = v;
  else if (a == "--tile-fill")
    o.floor.fill = std::stod(v);
  else if (a == "--tile-max")
    o.floor.max_tiles = std::stoi(v);
  else if (a == "--tile-only")
    o.floor.only.push_back(v);
  else if (a == "--tile-min-rows")
    o.floor.min_rows = std::stoi(v);
  else if (a == "--tile-lab-inputs")
    o.fit.lab_inputs = std::stoi(v);
  else if (a == "--tile-min-instances")
    o.floor.min_instances = std::stoi(v);
  else if (a == "--tile-jobs")
    o.jobs = std::max(1, std::stoi(v));
  else if (a == "--tile-period")
    o.fit.period_ps = std::stod(v) * 1000;
  else if (a == "--tile-seed")
    o.fit.seed = std::stoi(v);
  else if (a == "--tile-iters")
    o.fit.max_iters = std::stoi(v);
  else if (a == "--tile-module-local")
    o.module_local = v == "on" ? 1 : 0;
  else
    return false;
  return true;
}

int prepare(const std::string &json, const std::string &qsfp, const std::string &P, const BuildOptions &o0) {
  BuildOptions o = o0;
  if (o.module_local < 0)
    o.module_local = o.glue_local;
  if (o.fit.lab_inputs <= 0)
    o.fit.lab_inputs = alm::default_ext_inputs();
  Timer total;
  std::string rep = "qcvfitter build --tiles: tile report\n";
  char b[1024];
  Netlist nl = read_yosys_json(json);
  if (nl.modules.empty())
    printf("tiles: the netlist has no kept modules (synthesize with QCV_HIER=1): everything is glue\n");
  Qsf qsf;
  if (!qsfp.empty())
    qsf = read_qsf(qsfp);

  // 1. pack
  Timer t1;
  DesignPack dp = pack_design(nl, qsfp.empty() ? nullptr : &qsf, o.glue_local, o.module_local != 0);
  write_file(P + ".pack", write_pack(dp.whole));
  mkdir((P + ".pack.modules").c_str(), 0755);
  for (auto &m : dp.modules) {
    PackedNetlist p = m.second;
    p.header.meta.push_back({"module", escape_name(nl.modules[size_t(m.first)].name)});
    write_file(P + ".pack.modules/" + safe(nl.modules[size_t(m.first)].name) + ".pack", write_pack(p));
    write_file(P + ".pack.modules/" + safe(nl.modules[size_t(m.first)].name) + ".ports", write_port_map(nl, m.first));
  }
  printf("%s", dp.text.c_str());
  snprintf(b, sizeof b, "pack %.2f s: %zu ALMs (glue --local %s, modules --local %s)\n", t1.secs(), dp.whole.alms.size(),
           o.glue_local ? "on" : "off", o.module_local > 0 ? "on" : "off");
  rep += b;

  // 2. floorplan
  Device dev;
  Timer t2;
  RegionCheck rc(dev.cv());
  std::vector<std::pair<int32_t, const PackedNetlist *>> mp;
  for (auto &m : dp.modules)
    mp.push_back({m.first, &m.second});
  Floorplan fp = make_floorplan(dev, rc, nl, mp, o.floor);
  printf("%s", fp.text().c_str());
  snprintf(b, sizeof b, "floorplan %.2f s (region check index %.2f s): %zu classes\n", t2.secs(), rc.build_secs,
           fp.classes.size());
  rep += b;
  rep += fp.text();

  // 3. tile fits: cache, else one subprocess per class (o.jobs at a time)
  std::vector<ClassJob> jobs = class_jobs(fp, o);
  mkdir(o.cache.c_str(), 0755);
  std::string self = o.self.empty() ? self_exe() : o.self;
  write_file(P + ".floorplan", write_floorplan(fp)); // the subprocesses read it
  Timer t3;
  std::vector<size_t> todo;
  for (size_t i = 0; i < jobs.size(); i++) {
    if (exists(jobs[i].dir + "/tile.info")) {
      TileResult t = read_tile(jobs[i].dir);
      if (t.key == jobs[i].key) {
        jobs[i].hit = true;
        jobs[i].res = std::move(t);
        continue;
      }
    }
    todo.push_back(i);
  }
  printf("tiles: %zu classes, %zu from the cache, %zu to fit (%d at a time)\n", jobs.size(), jobs.size() - todo.size(),
         todo.size(), o.jobs);
  fflush(stdout);
  {
    std::map<pid_t, std::pair<size_t, Timer>> running;
    size_t next = 0;
    while (next < todo.size() || !running.empty()) {
      while (next < todo.size() && int(running.size()) < o.jobs) {
        ClassJob &j = jobs[todo[next++]];
        mkdir(j.dir.c_str(), 0755);
        std::vector<std::string> args = {self, "tile", "fit", json, "--floorplan", P + ".floorplan", "--class",
                                         std::to_string(j.cls), "--key", j.key, "-o", j.dir, "--threads", "1"};
        std::string extra = fit_args_text(o);
        for (auto &x : split(extra, ' '))
          args.push_back(std::string(x));
        std::string log = j.dir + "/fit.log";
        pid_t pid = fork();
        if (pid == 0) {
          FILE *f = freopen(log.c_str(), "w", stdout);
          (void)f;
          dup2(fileno(stdout), 2);
          std::vector<char *> av;
          for (auto &a : args)
            av.push_back(a.data());
          av.push_back(nullptr);
          execv(self.c_str(), av.data());
          _exit(127);
        }
        if (pid < 0)
          throw Error("fork failed");
        running.emplace(pid, std::make_pair(todo[next - 1], Timer()));
      }
      int st = 0;
      pid_t pid = waitpid(-1, &st, 0);
      if (pid < 0)
        break;
      auto it = running.find(pid);
      if (it == running.end())
        continue;
      ClassJob &j = jobs[it->second.first];
      j.secs = it->second.second.secs();
      j.rc = WIFEXITED(st) ? WEXITSTATUS(st) : 128;
      running.erase(it);
      printf("tiles: class %d fitted in %.1f s, rc %d\n", j.cls, j.secs, j.rc);
      fflush(stdout);
      if (exists(j.dir + "/tile.info"))
        j.res = read_tile(j.dir);
    }
  }
  snprintf(b, sizeof b, "tile fits %.2f s\n", t3.secs());
  rep += b;
  // Classes without a routed tile go back to the glue.
  size_t dropped = 0;
  for (ClassJob &j : jobs) {
    const FpClass &c = fp.classes[size_t(j.cls)];
    std::string info;
    for (const char *k : {"alms", "labs_used", "hpwl", "place_s", "route_s", "route_iters", "route_nodes", "bpins_in",
                          "bpins_out", "sta_wns_ps", "sta_failing", "total_s"}) {
      auto it = j.res.info.find(k);
      if (it != j.res.info.end())
        info += std::string(" ") + k + "=" + it->second;
    }
    snprintf(b, sizeof b, "class %d (%s, %zu members, rep %d..%d x %d..%d): %s%s%s\n", j.cls,
             fp.modules[size_t(c.module)].need.name.c_str(), c.members.size(), c.rep.x0, c.rep.x1, c.rep.y0, c.rep.y1,
             j.hit ? "cache hit" : j.res.ok ? "fitted" : "FAILED", info.c_str(),
             j.res.ok ? "" : (": " + j.res.error).c_str());
    rep += b;
    printf("%s", b);
    if (!j.res.ok) {
      for (int m : c.members)
        fp.insts[size_t(m)].cls = -1;
      dropped += c.members.size();
    }
  }
  if (dropped) {
    snprintf(b, sizeof b, "%zu instances whose class did not fit are fitted with the glue\n", dropped);
    rep += b;
    fp.notes.push_back(b);
    set_glue(fp, dev.width(), dev.height());
  }
  write_file(P + ".floorplan", write_floorplan(fp));
  write_file(P + ".floorplan.svg", floorplan_svg(dev, fp));
  {
    std::string m = "# class -> tile cache entry (read by the routing step)\n";
    for (const ClassJob &j : jobs)
      if (j.res.ok)
        m += "class " + std::to_string(j.cls) + " " + escape_name(j.dir) + " " + j.key + "\n";
    write_file(P + ".tiles", m);
  }

  // 4. stamp: placements locked, verified
  Timer t4;
  route::Context ctx(dev.cv(), dev.model(), o.threads, false);
  PlaceFile fx;
  fx.header.kind = "place";
  fx.header.netlist = fmt_hex64(nl.hash);
  Region glue{"glue", fp.glue}, tiles{"tiles", tile_rects(fp)};
  fx.constraints.regions = {glue};
  if (!tiles.rects.empty())
    fx.constraints.regions.push_back(tiles);
  fx.constraints.default_region = "glue";
  size_t nodes = 0, edges = 0, pins = 0, sites = 0, bad = 0, stamped = 0;
  for (const ClassJob &j : jobs) {
    if (!j.res.ok)
      continue;
    const FpClass &c = fp.classes[size_t(j.cls)];
    const Netlist &def = *nl.modules[size_t(nl.find_module(fp.modules[size_t(c.module)].need.name))].def;
    for (int m : c.members) {
      Stamp s = stamp_tile(dev, nl, def, j.res, fp.insts[size_t(m)], m, ctx);
      for (Placement &p : s.place) {
        p.region = "tiles";
        fx.objs.push_back(std::move(p));
      }
      nodes += s.rep.nodes;
      edges += s.rep.edges;
      pins += s.rep.pins;
      sites += s.rep.sites;
      for (auto &e : s.rep.errors) {
        bad++;
        rep += "stamp error: " + e + "\n";
        fprintf(stderr, "tiles: stamp error: %s\n", e.c_str());
      }
      stamped++;
    }
  }
  write_file(P + ".fixed.place", write_place(fx));
  snprintf(b, sizeof b,
           "stamp %.2f s: %zu instances; verified %zu nodes, %zu edges, %zu pins, %zu sites at their targets; %zu "
           "errors%s\n",
           t4.secs(), stamped, nodes, edges, pins, sites, bad, bad ? " (those nets are rerouted by the glue router)" : "");
  rep += b;
  printf("%s", b);
  snprintf(b, sizeof b, "prepare total %.2f s\n", total.secs());
  rep += b;
  write_file(P + ".tiles.txt", rep);
  return 0;
}

int route(const std::string &json, const std::string &P, const BuildOptions &o) {
  Timer total;
  Netlist nl = read_yosys_json(json);
  PackedNetlist pk = read_pack(P + ".pack");
  PlaceFile pl = read_place(P + ".place");
  Floorplan fp = read_floorplan(P + ".floorplan");
  bind_floorplan(fp, nl);
  Device dev;
  route::Context ctx(dev.cv(), dev.model(), o.threads, true);
  std::vector<Stamp> stamps;
  std::string m = read_file(P + ".tiles");
  LineReader lr(m, P + ".tiles");
  size_t bad = 0;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (t[0] != "class" || t.size() < 4)
      continue;
    int cls = int(to_int(lr, t[1]));
    TileResult tr = read_tile(unescape_name(t[2]));
    if (!tr.ok || tr.key != std::string(t[3]))
      throw Error("tile cache entry " + unescape_name(t[2]) + " changed since the build's prepare step");
    const FpClass &c = fp.classes[size_t(cls)];
    const Netlist &def = *nl.modules[size_t(nl.find_module(fp.modules[size_t(c.module)].need.name))].def;
    for (int mb : c.members) {
      if (fp.insts[size_t(mb)].cls < 0)
        continue;
      stamps.push_back(stamp_tile(dev, nl, def, tr, fp.insts[size_t(mb)], mb, ctx));
      bad += stamps.back().rep.errors.size();
    }
  }
  GlueResult g = route_glue(dev, ctx, nl, pk, pl, fp, stamps, o.threads, o.max_iters, true);
  for (const auto &p : g.problems)
    fprintf(stderr, "route (tiles): %s\n", p.c_str());
  printf("route (tiles): %zu stamped instances (%zu stamp errors, %zu nets repaired), %zu glue nets, %zu locked tile "
         "trees, %zu boundary pins; %d iterations, %zu routing nodes (%zu in the glue problem); %s, %.2f s\n",
         stamps.size(), bad, g.repaired, g.glue_nets, g.tile_nets, g.boundary_nets, g.iterations, g.nodes, g.glue_nodes,
         g.ok ? "converged" : "FAILED", g.secs);
  if (!g.ok)
    return 1;
  write_file(P + ".route", write_route(g.route));
  route::CheckOptions co;
  co.permute_alm = true;
  Timer tc;
  route::CheckReport rep = route::check_route(dev.cv(), g.reference, read_route(P + ".route"), co);
  printf("route check: %s (%.2f s)\n", rep.summary().c_str(), tc.secs());
  for (const auto &e : rep.errors)
    printf("  %s\n", e.c_str());
  printf("route (tiles): total %.2f s, peak %.0f MiB\n", total.secs(), peak_rss_mib());
  return rep.ok ? 0 : 1;
}

} // namespace qcv::tile
