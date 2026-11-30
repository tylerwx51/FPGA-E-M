#include "formats/route.h"

#include <map>

namespace qcv {

RouteFile parse_route(std::string_view text, const std::string &file) {
  RouteFile r;
  LineReader lr(text, file);
  read_magic(lr, r.header, "route");
  RoutedNet *cur = nullptr;
  std::map<Node, int32_t> idx; // node -> index within the current net
  while (lr.next()) {
    const auto &t = lr.tok();
    if (t[0] == "net") {
      if (t.size() < 2 || t.size() > 4)
        lr.error("net <name> [L] [region=<name>]");
      r.nets.emplace_back();
      cur = &r.nets.back();
      cur->name = unescape_name(t[1]);
      for (size_t k = 2; k < t.size(); k++) {
        if (t[k] == "L" && !cur->locked)
          cur->locked = true;
        else if (t[k].substr(0, 7) == "region=" && t[k].size() > 7 && cur->region.empty())
          cur->region = unescape_name(t[k].substr(7));
        else
          lr.error("unknown net flag '" + std::string(t[k]) + "'");
      }
      idx.clear();
      continue;
    }
    if (t[0] == "pin") {
      if (!cur)
        lr.error("pin outside a net");
      if (t.size() != 2)
        lr.error("pin <BT.x.y[.bi]:PORT[.pi]>");
      PortNode p;
      if (!parse_portnode(t[1], p))
        lr.error("bad port '" + std::string(t[1]) + "'");
      cur->pins.push_back(p);
      continue;
    }
    if (!cur) {
      if (read_header_line(lr, r.header) || read_constraint_line(lr, r.constraints))
        continue;
      lr.error("unknown line '" + std::string(t[0]) + "'");
    }
    // A node line: NODE PARENT|-
    if (t.size() != 2)
      lr.error("expected '<node> <parent>|-' or a keyword, got '" + std::string(t[0]) + "'");
    Node n;
    if (!parse_node(t[0], n))
      lr.error("bad routing node '" + std::string(t[0]) + "'");
    int32_t p = -1;
    if (t[1] != "-") {
      Node pn;
      if (!parse_node(t[1], pn))
        lr.error("bad routing node '" + std::string(t[1]) + "'");
      auto it = idx.find(pn);
      if (it == idx.end())
        lr.error("parent " + std::string(t[1]) + " not seen earlier in this net");
      p = it->second;
    }
    if (!idx.emplace(n, int32_t(cur->nodes.size())).second)
      lr.error("node " + std::string(t[0]) + " appears twice in net " + cur->name);
    cur->add(n, p);
  }
  return r;
}

RouteFile read_route(const std::string &path) {
  std::string s = read_file(path);
  return parse_route(s, path);
}

std::string write_route(const RouteFile &r) {
  std::string o;
  o.reserve(r.node_count() * 36 + r.nets.size() * 64 + 4096);
  Header h = r.header;
  h.kind = "route";
  write_header(o, h);
  write_constraints(o, r.constraints);
  for (const RoutedNet &n : r.nets) {
    o += "net ";
    append_escaped(o, n.name);
    if (n.locked)
      o += " L";
    if (!n.region.empty()) {
      o += " region=";
      append_escaped(o, n.region);
    }
    o += '\n';
    for (size_t i = 0; i < n.nodes.size(); i++) {
      o += node_name(n.nodes[i]);
      o += ' ';
      if (n.parent[i] < 0)
        o += '-';
      else
        o += node_name(n.nodes[size_t(n.parent[i])]);
      o += '\n';
    }
    for (const PortNode &p : n.pins) {
      o += "pin ";
      o += portnode_name(p);
      o += '\n';
    }
  }
  return o;
}

void RouteFile::translate(int dx, int dy) {
  for (RoutedNet &n : nets) {
    for (Node &x : n.nodes) {
      x.x += dx;
      x.y += dy;
    }
    for (PortNode &p : n.pins) {
      p.x += dx;
      p.y += dy;
    }
  }
  for (Region &g : constraints.regions)
    for (Rect &q : g.rects) {
      q.x0 += dx;
      q.x1 += dx;
      q.y0 += dy;
      q.y1 += dy;
    }
  for (BoundaryPin &b : constraints.bpins) {
    b.node.x += dx;
    b.node.y += dy;
  }
}

size_t RouteFile::node_count() const {
  size_t n = 0;
  for (const RoutedNet &x : nets)
    n += x.nodes.size();
  return n;
}

} // namespace qcv
