// qcvfitter place: ALM-level placer (work package K3). docs/placer.md.
//
//   qcvfitter place <netlist.json> <in.pack> -o <out.place> [options]
//   qcvfitter place --check <x.place> <netlist.json> <in.pack> [check options]
//   qcvfitter place --measure <x.place> <netlist.json> <in.pack>
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "formats/sta.h"
#include "netlist/netlist.h"
#include "place/placer.h"
#include "alm/alm.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>

namespace qcv {

namespace {

const char *usage =
    "qcvfitter place <netlist.json> <in.pack> -o <out.place> [options]\n"
    "  --seed N                 random seed (default 1)\n"
    "  --mode e1|e2             e1: cluster LABs first, move whole LABs; e2: ALM moves (default)\n"
    "  --chain-head 0|0,5|any   chain heads at ALM 0 only, also ALM 5 (default), also initialiser heads anywhere\n"
    "  --chain-spare empty|fill other ALMs may not / may (default) share a chain's LABs\n"
    "  --chain-bypass on|off    chains may use the LAB/MLAB carry bypass (default on)\n"
    "  --e1-fill N              E1 clustering target ALMs per LAB (default 10)\n"
    "  --qsf f                  pin locations and I/O standards\n"
    "  --lab-inputs N --strict-inputs   LAB input limit and count as qcvfitter build (docs/flow.md 3.2)\n"
    "  --pins quartus.pin       take pin locations from a Quartus .pin file (fixed)\n"
    "  --io-banks 3B,4A,...     banks allowed for pads without a location\n"
    "  --fixed in.place         fixed objects (L), partial placement, regions\n"
    "  --origin X,Y             origin for a relative --fixed file\n"
    "  --refine                 objects placed in --fixed without L are starting points, not kept\n"
    "  --unfit-pack             the pack comes from unfit: derive chains, tolerate model-rejected ALMs\n"
    "  --region X0,Y0,X1,Y1     confine ALMs, M10K and DSP blocks (repeat for a union)\n"
    "  --only PREFIX            place only objects whose first cell starts with PREFIX (repeatable)\n"
    "  --exclude PREFIX         leave objects whose first cell starts with PREFIX unplaced (repeatable)\n"
    "  --skip-type T,...        leave blocks of these types unplaced (types without modelled sites)\n"
    "  --sta f                  net criticalities (else the built-in estimate)\n"
    "  --cong f                 router feedback: 'tile X Y V' / 'node NAME [V]' / 'lab X Y inputs|alms|dinputs|dalms N' lines\n"
    "  --caps-out f             write the per-tile caps in force ('lab' lines of --cong, resolved)\n"
    "  --inner F --t0 F --t0-acc F --rlim F --timing-weight F --crit-exp F --star-weight F --star-fanout N --cong-weight F --cong-target F --lab-swap F --qp-rounds N --qp-growth F --qp-hier\n"
    "  --global best|mincut|qp  start: both, the one with the lower HPWL (default); min-cut global placement; quadratic\n"
    "  --gp-leaf N --gp-slack F --gp-fill F --gp-min-fill F   min-cut leaf area, fill slack, maximum and minimum fill\n"
    "  --quench-only            greedy pass only (with --fixed --refine)\n"
    "  --out-origin X,Y         write the result relative to this origin\n"
    "  --report f               report and per-temperature table\n"
    "  --no-check               skip the independent legality check of the result\n"
    "  --quiet\n"
    "qcvfitter place --check <x.place> <netlist.json> <in.pack> [--fixed f] [--origin X,Y] [--region ...]\n"
    "                [--only P] [--chain-head 0,5] [--chain-spare empty] [--chain-bypass on] [--unfit-pack] [--partial]\n"
    "qcvfitter place --measure <x.place> <netlist.json> <in.pack>";

bool parse_xy(const std::string &s, int &x, int &y) {
  auto v = split(s, ',');
  int64_t a, b;
  if (v.size() != 2 || !parse_int(v[0], a) || !parse_int(v[1], b))
    return false;
  x = int(a), y = int(b);
  return true;
}

} // namespace

int cmd_place(int argc, char **argv) {
  std::string json, packf, out, qsff, staf, fixedf, pinsf, checkf, measuref, outorig, origin, capsf;
  place::Options opt;
  // Command defaults (docs/placer.md 1): chain spares filled, heads at ALM 0
  // or 5, carry bypass, timing weight 4; the library's Options keep the K3
  // experiment baseline (E2).
  opt.chain_fill = true;
  opt.chain_mid = true;
  opt.chain_bypass = true;
  opt.timing_weight = 4.0;
  place::Inputs in;
  bool no_check = false, partial = false;
  std::string list; // backing store for split() views
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("place: " + a + " needs a value");
      return argv[++i];
    };
    auto num = [&]() { return std::stod(val()); };
    if (a == "-o")
      out = val();
    else if (a == "--seed")
      opt.seed = std::stoull(val());
    else if (a == "--mode") {
      std::string v = val();
      if (v != "e1" && v != "e2")
        throw Error("place: --mode e1|e2");
      opt.e1 = v == "e1";
    } else if (a == "--chain-head") {
      std::string v = val();
      if (v != "0" && v != "0,5" && v != "any")
        throw Error("place: --chain-head 0|0,5|any");
      opt.chain_mid = v != "0";
      opt.chain_any = v == "any";
    } else if (a == "--chain-bypass") {
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("place: --chain-bypass on|off");
      opt.chain_bypass = v == "on";
    } else if (a == "--chain-spare") {
      std::string v = val();
      if (v != "empty" && v != "fill")
        throw Error("place: --chain-spare empty|fill");
      opt.chain_fill = v == "fill";
    } else if (a == "--e1-fill")
      opt.e1_fill = int(num());
    else if (a == "--qsf")
      qsff = val();
    else if (a == "--lab-inputs")
      alm::set_default_ext_inputs(int(num())); // as qcvfitter build (docs/flow.md 3.2)
    else if (a == "--strict-inputs")
      alm::set_local_drives_only(true);        // only FFx1 outputs feed their own LAB without a TD
    else if (a == "--pins")
      pinsf = val();
    else if (a == "--io-banks") {
      for (auto s : split(list = val(), ','))
        in.io_banks.emplace_back(s);
    } else if (a == "--fixed")
      fixedf = val();
    else if (a == "--origin")
      origin = val();
    else if (a == "--refine")
      opt.refine = true;
    else if (a == "--unfit-pack")
      opt.unfit_pack = true;
    else if (a == "--region") {
      auto v = split(val(), ',');
      int64_t c[4];
      if (v.size() != 4 || !parse_int(v[0], c[0]) || !parse_int(v[1], c[1]) || !parse_int(v[2], c[2]) ||
          !parse_int(v[3], c[3]))
        throw Error("place: --region X0,Y0,X1,Y1");
      in.region.push_back({int(c[0]), int(c[1]), int(c[2]), int(c[3])});
    } else if (a == "--only") {
      in.only.push_back(val());
    } else if (a == "--exclude") {
      in.exclude.push_back(val());
    } else if (a == "--skip-type") {
      for (auto s : split(list = val(), ','))
        in.skip_types.emplace_back(s);
    }
    else if (a == "--sta")
      staf = val();
    else if (a == "--cong")
      in.cong_file = val();
    else if (a == "--caps-out")
      capsf = val();
    else if (a == "--inner")
      opt.inner = num();
    else if (a == "--t0")
      opt.t0_scale = num();
    else if (a == "--qp-rounds")
      opt.qp_rounds = int(num());
    else if (a == "--qp-growth")
      opt.qp_growth = num();
    else if (a == "--qp-hier")
      opt.qp_hier = true;
    else if (a == "--global") {
      std::string v = val();
      if (v != "mincut" && v != "qp" && v != "best")
        throw Error("place: --global best|mincut|qp");
      opt.global = v == "mincut" ? 1 : v == "qp" ? 0 : 2;
    } else if (a == "--gp-leaf")
      opt.gp_leaf = int(num());
    else if (a == "--gp-slack")
      opt.gp_slack = num();
    else if (a == "--gp-fill")
      opt.gp_fill = num();
    else if (a == "--gp-min-fill")
      opt.gp_min_fill = num();
    else if (a == "--t0-acc")
      opt.t0_acc = num();
    else if (a == "--rlim")
      opt.rlim0 = num();
    else if (a == "--timing-weight")
      opt.timing_weight = num();
    else if (a == "--crit-exp")
      opt.crit_exp = num();
    else if (a == "--star-weight")
      opt.star_weight = num();
    else if (a == "--star-fanout")
      opt.star_fanout = int(num());
    else if (a == "--cong-weight")
      opt.cong_weight = num();
    else if (a == "--cong-target")
      opt.cong_target = num();
    else if (a == "--lab-swap")
      opt.lab_swap_prob = num();
    else if (a == "--threads")
      opt.threads = int(num());
    else if (a == "--quench-only")
      opt.quench_only = true;
    else if (a == "--out-origin")
      outorig = val();
    else if (a == "--report")
      opt.report = val();
    else if (a == "--no-check")
      no_check = true;
    else if (a == "--partial")
      partial = true;
    else if (a == "--quiet")
      opt.verbose = false;
    else if (a == "--check")
      checkf = val();
    else if (a == "--measure")
      measuref = val();
    else if (a[0] != '-' && json.empty())
      json = a;
    else if (a[0] != '-' && packf.empty())
      packf = a;
    else {
      fprintf(stderr, "usage: %s\n", usage);
      return 1;
    }
  }
  if (json.empty() || packf.empty() || (out.empty() && checkf.empty() && measuref.empty())) {
    fprintf(stderr, "usage: %s\n", usage);
    return 1;
  }
  Timer t;
  Netlist nl = read_yosys_json(json);
  PackedNetlist pack = read_pack(packf);
  Device dev;
  double t_read = t.secs();

  PlaceFile fixed;
  bool have_fixed = !fixedf.empty();
  if (have_fixed) {
    fixed = read_place(fixedf);
    std::string e = check_netlist_hash(fixed.header, nl.hash);
    if (!e.empty())
      throw Error("place: " + fixedf + ": " + e);
    if (fixed.header.relative) {
      int ox, oy;
      if (origin.empty() || !parse_xy(origin, ox, oy))
        throw Error("place: " + fixedf + " is relative; give --origin X,Y");
      fixed.translate(ox, oy);
      fixed.header.relative = false;
    }
  }
  place::CheckOptions co;
  co.chain_mid = opt.chain_mid;
  co.chain_any = opt.chain_any;
  co.chain_bypass = opt.chain_bypass;
  co.unfit_pack = opt.unfit_pack;
  co.chain_fill_rule = !opt.chain_fill;
  co.only = in.only;
  co.skip_types = in.skip_types;
  co.exclude = in.exclude;
  co.region = in.region;
  co.constraints = have_fixed ? &fixed : nullptr;
  co.require_all = !partial;

  if (!measuref.empty()) {
    PlaceFile pl = read_place(measuref);
    place::WlStats w = place::measure(dev, nl, pack, pl);
    printf("measure   %d nets: hpwl %.0f, fanout-corrected %.1f; %d nets with unplaced pins\n", w.nets, w.hpwl, w.wl,
           w.missing);
    return 0;
  }
  if (!checkf.empty()) {
    PlaceFile pl = read_place(checkf);
    if (pl.header.relative) {
      int ox, oy;
      if (origin.empty() || !parse_xy(origin, ox, oy))
        throw Error("place: " + checkf + " is relative; give --origin X,Y");
      pl.translate(ox, oy);
      pl.header.relative = false;
    }
    place::CheckReport r = place::check(dev, nl, pack, pl, co);
    printf("%s", r.text().c_str());
    return r.errors.empty() ? 0 : 3;
  }

  Qsf qsf;
  if (!qsff.empty()) {
    qsf = read_qsf(qsff);
    in.qsf = &qsf;
  }
  StaFile sta;
  if (!staf.empty()) {
    sta = read_sta(staf);
    in.sta = &sta;
  }
  if (!pinsf.empty())
    in.pin_fix = place::read_quartus_pin(pinsf);
  if (have_fixed)
    in.init = &fixed;

  place::Result r = place::run(dev, nl, pack, in, opt);
  PlaceFile &pf = r.place;
  pf.header.meta.push_back({"source", escape_name(packf)});
  if (!outorig.empty()) {
    int ox, oy;
    if (!parse_xy(outorig, ox, oy))
      throw Error("place: --out-origin X,Y");
    PlaceFile rel = pf;
    rel.translate(-ox, -oy);
    rel.header.relative = true;
    rel.header.has_anchor = true;
    rel.header.anchor_x = ox;
    rel.header.anchor_y = oy;
    write_file(out, write_place(rel));
  } else {
    write_file(out, write_place(pf));
  }
  printf("%s", r.text().c_str());
  if (!capsf.empty())
    write_file(capsf, r.caps);
  printf("time      read %.2f s (netlist, pack, device)\n", t_read);
  if (no_check)
    return 0;
  Timer tc;
  place::CheckReport cr = place::check(dev, nl, pack, pf, co);
  printf("%s", cr.text().c_str());
  printf("time      check %.2f s; peak RSS %.0f MiB\n", tc.secs(), peak_rss_mib());
  return cr.errors.empty() ? 0 : 3;
}

} // namespace qcv
