#include "formats/common.h"

namespace qcv {

rnode_t Node::rnode(int ox, int oy) const {
  int ax = x + ox, ay = y + oy;
  if (ax < 0 || ax > 127 || ay < 0 || ay > 127 || z < 0 || z > 1023 || type == CV::NONE)
    return 0;
  return CV::rnode(type, uint32_t(ax), uint32_t(ay), uint32_t(z));
}

Node Node::from(rnode_t rn, int ox, int oy) {
  Node n;
  n.type = CV::rn2t(rn);
  n.x = int(CV::rn2x(rn)) - ox;
  n.y = int(CV::rn2y(rn)) - oy;
  n.z = int(CV::rn2z(rn));
  return n;
}

std::string node_name(const Node &n) {
  std::string o = CV::rnode_type_names[n.type];
  o += '.';
  o += std::to_string(n.x);
  o += '.';
  o += std::to_string(n.y);
  o += '.';
  o += std::to_string(n.z);
  return o;
}

bool parse_node(std::string_view s, Node &out) {
  RelNode r;
  if (!parse_rel_rnode(s, r) || r.type == CV::NONE)
    return false;
  out.type = r.type;
  out.x = r.x;
  out.y = r.y;
  out.z = r.z;
  return true;
}

pnode_t PortNode::pnode(int ox, int oy) const {
  return CV::pnode(bt, uint32_t(x + ox), uint32_t(y + oy), port.pt, int8_t(bindex), int16_t(port.index));
}

PortNode PortNode::from(pnode_t pn, int ox, int oy) {
  PortNode p;
  p.bt = CV::pn2bt(pn);
  p.x = int(CV::pn2x(pn)) - ox;
  p.y = int(CV::pn2y(pn)) - oy;
  p.bindex = CV::pn2bi(pn);
  p.port.pt = CV::pn2pt(pn);
  p.port.index = CV::pn2pi(pn);
  return p;
}

std::string portnode_name(const PortNode &p) {
  std::string o = CV::block_type_names[p.bt];
  o += '.';
  o += std::to_string(p.x);
  o += '.';
  o += std::to_string(p.y);
  if (p.bindex >= 0) {
    o += '.';
    o += std::to_string(p.bindex);
  }
  o += ':';
  o += port_name(p.port);
  return o;
}

bool parse_portnode(std::string_view s, PortNode &out) {
  size_t c = s.find(':');
  if (c == std::string_view::npos)
    return false;
  if (!parse_port(s.substr(c + 1), out.port))
    return false;
  auto parts = split(s.substr(0, c), '.');
  if (parts.size() != 3 && parts.size() != 4)
    return false;
  if (!block_type_from_name(parts[0], out.bt))
    return false;
  int64_t v;
  if (!parse_int(parts[1], v))
    return false;
  out.x = int(v);
  if (!parse_int(parts[2], v))
    return false;
  out.y = int(v);
  out.bindex = -1;
  if (parts.size() == 4) {
    if (!parse_int(parts[3], v) || v < 0 || v > 127)
      return false;
    out.bindex = int(v);
  }
  return true;
}

const Region *Constraints::region(const std::string &name) const {
  for (const Region &r : regions)
    if (r.name == name)
      return &r;
  return nullptr;
}

Region &Constraints::add_region(const std::string &name) {
  for (Region &r : regions)
    if (r.name == name)
      return r;
  regions.push_back({name, {}});
  return regions.back();
}

void write_header(std::string &o, const Header &h) {
  o += "qcv-" + h.kind + " " + std::to_string(h.version) + "\n";
  o += "netlist " + h.netlist + "\n";
  if (!h.device.empty())
    o += "device " + h.device + "\n";
  if (h.relative) {
    o += "origin rel";
    if (h.has_anchor)
      o += " " + std::to_string(h.anchor_x) + " " + std::to_string(h.anchor_y);
    o += "\n";
  } else {
    o += "origin abs\n";
  }
  if (!h.scope.empty()) {
    o += "scope ";
    append_escaped(o, h.scope);
    o += "\n";
  }
  for (const auto &m : h.meta) {
    o += "meta ";
    append_escaped(o, m.first);
    o += " " + m.second + "\n";
  }
}

void read_magic(LineReader &lr, Header &h, const char *kind) {
  if (!lr.next())
    lr.error(std::string("empty file, expected qcv-") + kind);
  const auto &t = lr.tok();
  std::string want = std::string("qcv-") + kind;
  if (t[0] != want || t.size() != 2)
    lr.error("expected '" + want + " <version>' as the first line");
  h.kind = kind;
  h.version = int(to_int(lr, t[1]));
  if (h.version != FORMAT_VERSION)
    lr.error("unsupported version " + std::to_string(h.version));
}

bool read_header_line(LineReader &lr, Header &h) {
  const auto &t = lr.tok();
  if (t[0] == "netlist") {
    if (t.size() != 2)
      lr.error("netlist <hash|->");
    h.netlist = std::string(t[1]);
    return true;
  }
  if (t[0] == "device") {
    if (t.size() != 2)
      lr.error("device <model>");
    h.device = std::string(t[1]);
    return true;
  }
  if (t[0] == "origin") {
    if (t.size() == 2 && t[1] == "abs") {
      h.relative = false;
    } else if (t.size() >= 2 && t[1] == "rel" && (t.size() == 2 || t.size() == 4)) {
      h.relative = true;
      h.has_anchor = t.size() == 4;
      if (h.has_anchor) {
        h.anchor_x = int(to_int(lr, t[2]));
        h.anchor_y = int(to_int(lr, t[3]));
      }
    } else {
      lr.error("origin abs | origin rel [x y]");
    }
    return true;
  }
  if (t[0] == "scope") {
    if (t.size() != 2)
      lr.error("scope <instance path>");
    h.scope = unescape_name(t[1]);
    return true;
  }
  if (t[0] == "meta") {
    if (t.size() < 2)
      lr.error("meta <key> [value...]");
    std::string v;
    for (size_t i = 2; i < t.size(); i++) {
      if (i > 2)
        v += ' ';
      v += t[i];
    }
    h.meta.emplace_back(unescape_name(t[1]), v);
    return true;
  }
  return false;
}

bool read_constraint_line(LineReader &lr, Constraints &c) {
  const auto &t = lr.tok();
  if (t[0] == "region") {
    if (t.size() != 6)
      lr.error("region <name> <x0> <y0> <x1> <y1>");
    Rect r{int(to_int(lr, t[2])), int(to_int(lr, t[3])), int(to_int(lr, t[4])), int(to_int(lr, t[5]))};
    if (r.x1 < r.x0 || r.y1 < r.y0)
      lr.error("empty region rectangle");
    c.add_region(unescape_name(t[1])).rects.push_back(r);
    return true;
  }
  if (t[0] == "default-region") {
    if (t.size() != 2)
      lr.error("default-region <name>");
    c.default_region = unescape_name(t[1]);
    return true;
  }
  if (t[0] == "bpin") {
    if (t.size() != 4 && t.size() != 5)
      lr.error("bpin <net> <node> in|out [L]");
    BoundaryPin b;
    b.net = unescape_name(t[1]);
    if (!parse_node(t[2], b.node))
      lr.error("bad routing node '" + std::string(t[2]) + "'");
    if (t[3] == "out")
      b.out = true;
    else if (t[3] != "in")
      lr.error("bpin direction must be in or out");
    if (t.size() == 5) {
      if (t[4] != "L")
        lr.error("unknown bpin flag '" + std::string(t[4]) + "'");
      b.locked = true;
    }
    c.bpins.push_back(std::move(b));
    return true;
  }
  return false;
}

void write_constraints(std::string &o, const Constraints &c) {
  for (const Region &r : c.regions)
    for (const Rect &q : r.rects) {
      o += "region ";
      append_escaped(o, r.name);
      o += " " + std::to_string(q.x0) + " " + std::to_string(q.y0) + " " + std::to_string(q.x1) + " " +
           std::to_string(q.y1) + "\n";
    }
  if (!c.default_region.empty()) {
    o += "default-region ";
    append_escaped(o, c.default_region);
    o += "\n";
  }
  for (const BoundaryPin &b : c.bpins) {
    o += "bpin ";
    append_escaped(o, b.net);
    o += " " + node_name(b.node) + (b.out ? " out" : " in") + (b.locked ? " L" : "") + "\n";
  }
}

std::string check_netlist_hash(const Header &h, uint64_t netlist_hash) {
  if (h.netlist == "-" || h.netlist == fmt_hex64(netlist_hash))
    return std::string();
  return "file is for netlist " + h.netlist + ", loaded netlist is " + fmt_hex64(netlist_hash);
}

} // namespace qcv
