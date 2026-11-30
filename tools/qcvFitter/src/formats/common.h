// Parts shared by the stage files (.pack, .place, .route, .sta): the header,
// coordinates that may be relative to a tile origin, regions and boundary
// pins. Grammar and rules: docs/formats.md.
#pragma once

#include "device/device.h"
#include "util/text.h"

#include <string>
#include <vector>

namespace qcv {

constexpr int FORMAT_VERSION = 1;

struct Header {
  std::string kind;           // "pack", "place", "route", "sta" (first line: qcv-<kind> <version>)
  int version = FORMAT_VERSION;
  std::string netlist = "-";  // hash of the netlist (16 hex digits) or "-"
  std::string device;         // device model, "" if not stated
  bool relative = false;      // `origin rel`: coordinates are offsets from a tile origin
  bool has_anchor = false;    // `origin rel X Y`: where the tile was taken from (informational)
  int anchor_x = 0, anchor_y = 0;
  std::string scope;          // `scope P`: object/net names are relative to instance path P ("" = full names)
  std::vector<std::pair<std::string, std::string>> meta; // `meta key value...`: free-form, kept verbatim

  // Full name of a name stored in this file (applies the scope).
  std::string full_name(const std::string &n) const { return scope.empty() ? n : scope + "." + n; }
};

// Coordinates as written: absolute, or relative to the origin when
// Header::relative. Signed, so a relative file may hold negative offsets.
struct Node {                 // a routing node
  CV::rnode_type_t type = CV::NONE;
  int x = 0, y = 0, z = 0;
  bool operator==(const Node &o) const { return type == o.type && x == o.x && y == o.y && z == o.z; }
  bool operator!=(const Node &o) const { return !(*this == o); }
  bool operator<(const Node &o) const {
    return type != o.type ? type < o.type : x != o.x ? x < o.x : y != o.y ? y < o.y : z < o.z;
  }
  // Absolute rnode after adding (ox, oy); 0 if off the device's coordinate range.
  rnode_t rnode(int ox = 0, int oy = 0) const;
  static Node from(rnode_t rn, int ox = 0, int oy = 0); // stores rn minus (ox, oy)
};
std::string node_name(const Node &n);
bool parse_node(std::string_view s, Node &out);

struct PortNode {             // a block port: Mistral pnode, "BT.x.y[.bi]:PORT[.pi]"
  block_type_t bt = CV::BNONE;
  int x = 0, y = 0;
  int bindex = -1;            // ALM index for LAB/MLAB ALM ports, pad index for GPIO, -1 for block-wide ports
  PortRef port{CV::port_type_t(0), -1};
  bool operator==(const PortNode &o) const {
    return bt == o.bt && x == o.x && y == o.y && bindex == o.bindex && port.pt == o.port.pt &&
           port.index == o.port.index;
  }
  bool operator!=(const PortNode &o) const { return !(*this == o); }
  pnode_t pnode(int ox = 0, int oy = 0) const;
  static PortNode from(pnode_t pn, int ox = 0, int oy = 0);
};
std::string portnode_name(const PortNode &p);
bool parse_portnode(std::string_view s, PortNode &out);

struct Rect {
  int x0, y0, x1, y1;         // inclusive tile rectangle
  bool contains(int x, int y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
  bool operator==(const Rect &o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1; }
};

// `region NAME x0 y0 x1 y1`: lines with the same name form a union of rectangles.
struct Region {
  std::string name;
  std::vector<Rect> rects;
  bool contains(int x, int y) const {
    for (const Rect &r : rects)
      if (r.contains(x, y))
        return true;
    return false;
  }
};

// `bpin NET NODE in|out [L]`: a net crossing the region boundary enters
// (in) or leaves (out) the region through routing node NODE.
struct BoundaryPin {
  std::string net;
  Node node;
  bool out = false;
  bool locked = false;
  bool operator==(const BoundaryPin &o) const {
    return net == o.net && node == o.node && out == o.out && locked == o.locked;
  }
};

struct Constraints {
  std::vector<Region> regions;
  std::string default_region;  // `default-region NAME`: applies to objects without their own
  std::vector<BoundaryPin> bpins;
  const Region *region(const std::string &name) const;
  Region &add_region(const std::string &name);
};

// Header lines first, then body lines; these helpers do the shared parts.
void write_header(std::string &o, const Header &h);
// Parses the first line (qcv-<kind> <version>) and checks the kind.
void read_magic(LineReader &lr, Header &h, const char *kind);
// Handles netlist/device/origin/scope/meta lines; false if not a header line.
bool read_header_line(LineReader &lr, Header &h);
// Handles region/default-region/bpin lines; false if not one of them.
bool read_constraint_line(LineReader &lr, Constraints &c);
void write_constraints(std::string &o, const Constraints &c);

// Checks a file's netlist hash against the loaded netlist ("-" always passes).
// Returns an empty string when they match, otherwise a message.
std::string check_netlist_hash(const Header &h, uint64_t netlist_hash);

} // namespace qcv
