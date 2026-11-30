// qcvfitter rbf2route <in.rbf> -o <out.route> [--model M] [--check]
// Development helper: the routing of an existing (uncompressed) bitstream,
// e.g. a Quartus fit read as reference data, written as a .route file.
// Uses qfit's PhysNetlist extraction. Physical nets have no netlist names:
// each is named "$phys:" + its root node, and the header says netlist "-".
// --check reads the file back and compares it with the bitstream.
#include "cmd/commands.h"
#include "device/device.h"
#include "formats/route.h"
#include "physnet.h"

#include <cstdio>
#include <unordered_map>

namespace qcv {

int cmd_rbf2route(int argc, char **argv) {
  std::string in, out, model = DEFAULT_MODEL;
  bool check = false;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-o" && i + 1 < argc)
      out = argv[++i];
    else if (a == "--model" && i + 1 < argc)
      model = argv[++i];
    else if (a == "--check")
      check = true;
    else if (in.empty() && a[0] != '-')
      in = a;
    else
      in.clear(), out.clear(), i = argc;
  }
  if (in.empty() || out.empty()) {
    fprintf(stderr, "usage: qcvfitter rbf2route <in.rbf> -o <out.route> [--model M] [--check]\n");
    return 1;
  }
  Timer t;
  Device dev(model);
  std::string rbf = read_file(in);
  dev.cv().rbf_load(rbf.data(), uint32_t(rbf.size()));
  qfit::PhysNetlist pn;
  pn.extract(dev.cv());
  double t_load = t.secs();

  // Parents from the active links (each node has at most one source).
  std::unordered_map<rnode_t, rnode_t> src;
  for (const auto &l : dev.cv().route_all_active_links())
    src[l.second] = l.first;

  RouteFile rf;
  rf.header.device = model;
  rf.header.meta.push_back({"source", escape_name(in)});
  for (const auto &n : pn.nets) {
    RoutedNet rn;
    rn.name = "$phys:" + rnode_name(n.driver);
    // Order the tree so every parent comes first (wires are in DFS order
    // from the root already; keep that, map parents to indices).
    std::unordered_map<rnode_t, int32_t> idx;
    for (rnode_t w : n.wires) {
      auto it = src.find(w);
      int32_t p = -1;
      if (w != n.driver && it != src.end()) {
        auto pi = idx.find(it->second);
        p = pi == idx.end() ? -1 : pi->second;
      }
      idx[w] = rn.add(Node::from(w), p);
    }
    for (pnode_t p : n.sink_ports)
      if (p)
        rn.pins.push_back(PortNode::from(p));
    rf.nets.push_back(std::move(rn));
  }
  Timer tw;
  std::string text = write_route(rf);
  write_file(out, text);
  double t_write = tw.secs();
  size_t pins = 0;
  for (const auto &n : rf.nets)
    pins += n.pins.size();
  printf("%zu nets, %zu routing nodes, %zu sink pins; load+extract %.2f s, write %.2f s (%.1f MB)\n", rf.nets.size(),
         rf.node_count(), pins, t_load, t_write, text.size() / 1e6);
  if (check) {
    Timer tr;
    RouteFile back = read_route(out);
    double t_read = tr.secs();
    size_t bad = 0;
    if (back.nets.size() != rf.nets.size())
      bad++;
    for (size_t i = 0; i < back.nets.size() && i < rf.nets.size(); i++) {
      const auto &a = back.nets[i], &b = rf.nets[i];
      if (a.name != b.name || a.nodes != b.nodes || a.parent != b.parent || a.pins.size() != b.pins.size())
        bad++;
      for (size_t k = 0; k < a.nodes.size(); k++)
        if (a.nodes[k].rnode() != pn.nets[i].wires[k])
          bad++;
      for (size_t k = 0; k < a.parent.size(); k++) // every non-root edge is an active link of the bitstream
        if (a.parent[k] >= 0 && src[a.nodes[k].rnode()] != a.nodes[size_t(a.parent[k])].rnode())
          bad++;
    }
    printf("read back in %.2f s: %zu mismatches\n", t_read, bad);
    return bad ? 1 : 0;
  }
  return 0;
}

} // namespace qcv
