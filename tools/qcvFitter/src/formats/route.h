// Routing (.route): per net, a tree of Mistral routing nodes and the block
// input ports it serves. May be partial and relative to a tile origin.
//
//   net NAME [L] [region=R]
//   NODE PARENT|-          one line per routing node, after its parent; "-" = a root
//   pin PORTNODE           block input this net reaches, e.g. LAB.12.30.3:A
//
// The pin lines carry the router's choice of physical inputs, which is how
// LUT input permutations are recorded: the ALM's logical input that the net
// feeds is on the physical port named here.
#pragma once

#include "formats/common.h"

#include <string>
#include <vector>

namespace qcv {

struct RoutedNet {
  std::string name;
  bool locked = false;
  std::string region;           // `region=NAME` on the net line: confine the net's nodes ("" = default-region)
  std::vector<Node> nodes;      // tree in file order, every parent before its children
  std::vector<int32_t> parent;  // index into nodes, -1 for a root
  std::vector<PortNode> pins;   // sinks: block input ports reached

  // Adds a node under parent index p (-1 root); returns its index.
  int32_t add(const Node &n, int32_t p) {
    nodes.push_back(n);
    parent.push_back(p);
    return int32_t(nodes.size() - 1);
  }
};

struct RouteFile {
  Header header;
  Constraints constraints;      // bpin lines; regions if the router got them
  std::vector<RoutedNet> nets;

  void translate(int dx, int dy);
  size_t node_count() const;
};

RouteFile read_route(const std::string &path);
RouteFile parse_route(std::string_view text, const std::string &file);
std::string write_route(const RouteFile &r);

} // namespace qcv
