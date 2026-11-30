#include "formats/place.h"

#include <algorithm>

namespace qcv {

PlaceFile parse_place(std::string_view text, const std::string &file) {
  PlaceFile p;
  LineReader lr(text, file);
  read_magic(lr, p.header, "place");
  std::string_view k, v;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (read_header_line(lr, p.header) || read_constraint_line(lr, p.constraints))
      continue;
    if (t[0] != "obj")
      lr.error("unknown line '" + std::string(t[0]) + "'");
    if (t.size() < 3)
      lr.error("obj <name> <site>|- [L] [region=R]");
    Placement pl;
    pl.obj = unescape_name(t[1]);
    if (t[2] != "-") {
      if (!parse_site(t[2], pl.site))
        lr.error("bad site '" + std::string(t[2]) + "'");
      pl.placed = true;
    }
    for (size_t i = 3; i < t.size(); i++) {
      if (t[i] == "L")
        pl.locked = true;
      else if (split_kv(t[i], k, v) && k == "region")
        pl.region = unescape_name(v);
      else
        lr.error("unknown flag '" + std::string(t[i]) + "'");
    }
    p.objs.push_back(std::move(pl));
  }
  return p;
}

PlaceFile read_place(const std::string &path) {
  std::string s = read_file(path);
  return parse_place(s, path);
}

std::string write_place(const PlaceFile &p) {
  std::string o;
  o.reserve(p.objs.size() * 80 + 4096);
  Header h = p.header;
  h.kind = "place";
  write_header(o, h);
  write_constraints(o, p.constraints);
  for (const Placement &pl : p.objs) {
    o += "obj ";
    append_escaped(o, pl.obj);
    o += ' ';
    o += pl.placed ? site_name(pl.site) : std::string("-");
    if (pl.locked)
      o += " L";
    if (!pl.region.empty()) {
      o += " region=";
      append_escaped(o, pl.region);
    }
    o += '\n';
  }
  return o;
}

void PlaceFile::translate(int dx, int dy) {
  for (Placement &pl : objs)
    if (pl.placed) {
      pl.site.x += dx;
      pl.site.y += dy;
    }
  for (Region &r : constraints.regions)
    for (Rect &q : r.rects) {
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

const Placement *PlaceFile::find(const std::string &obj) const {
  if (index_.size() != objs.size()) {
    index_.clear();
    for (size_t i = 0; i < objs.size(); i++)
      index_.emplace_back(objs[i].obj, i);
    std::sort(index_.begin(), index_.end());
  }
  auto it = std::lower_bound(index_.begin(), index_.end(), std::make_pair(obj, size_t(0)));
  if (it == index_.end() || it->first != obj)
    return nullptr;
  return &objs[it->second];
}

} // namespace qcv
