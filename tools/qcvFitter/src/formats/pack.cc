#include "formats/pack.h"

#include <unordered_set>

namespace qcv {

const char *const alm_slot_names[SLOT_COUNT] = {"lut6",    "t.lut",  "b.lut",  "t.arith", "b.arith", "t.mlab",
                                                "b.mlab",  "t.ff0",  "t.ff1",  "b.ff0",   "b.ff1"};

void append_list(std::string &o, const std::vector<std::string> &items) {
  for (size_t i = 0; i < items.size(); i++) {
    if (i)
      o += ',';
    std::string e = escape_name(items[i]);
    for (char c : e) {
      if (c == ',')
        o += "%2C";
      else
        o += c;
    }
  }
}

std::vector<std::string> parse_list(std::string_view token) {
  std::vector<std::string> r;
  if (token.empty())
    return r;
  for (auto item : split(token, ','))
    r.push_back(item == "-" ? std::string("-") : unescape_name(item));
  return r;
}

static bool is_hex(std::string_view s) {
  if (s.empty() || s.size() > 16)
    return false;
  for (char c : s)
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')))
      return false;
  return true;
}

const std::string *PackedAlm::get_ext(const std::string &key) const {
  for (const auto &e : ext)
    if (e.first == key)
      return &e.second;
  return nullptr;
}

const std::string *PackedBlock::get(const std::string &role) const {
  for (const auto &e : roles)
    if (e.first == role)
      return &e.second;
  return nullptr;
}

PackedNetlist parse_pack(std::string_view text, const std::string &file) {
  PackedNetlist p;
  LineReader lr(text, file);
  read_magic(lr, p.header, "pack");
  std::string_view k, v;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (read_header_line(lr, p.header))
      continue;
    if (t[0] == "alm") {
      if (t.size() < 2)
        lr.error("alm <name> key=cell...");
      PackedAlm a;
      a.name = unescape_name(t[1]);
      for (size_t i = 2; i < t.size(); i++) {
        if (!split_kv(t[i], k, v))
          lr.error("expected key=value, got '" + std::string(t[i]) + "'");
        int slot = -1;
        for (int s = 0; s < SLOT_COUNT; s++)
          if (k == alm_slot_names[s])
            slot = s;
        if (slot >= 0) {
          if (!a.cell[slot].empty())
            lr.error("slot " + std::string(k) + " given twice");
          a.cell[slot] = unescape_name(v);
        } else if (k == "t.mask" || k == "b.mask") {
          if (!is_hex(v))
            lr.error("mask must be 1..16 hex digits");
          a.mask[k[0] == 'b'] = std::string(v);
        } else if (k == "t.in" || k == "b.in") {
          a.in[k[0] == 'b'] = parse_list(v);
        } else if (k == "absorbed") {
          a.absorbed = parse_list(v);
        } else if (k.substr(0, 2) == "x.") {
          a.ext.emplace_back(std::string(k), std::string(v));
        } else {
          lr.error("unknown ALM key '" + std::string(k) + "' (extensions start with x.)");
        }
      }
      p.alms.push_back(std::move(a));
    } else if (t[0] == "chain") {
      if (t.size() < 3)
        lr.error("chain <name> <alm>...");
      PackedChain c;
      c.name = unescape_name(t[1]);
      for (size_t i = 2; i < t.size(); i++)
        c.alms.push_back(unescape_name(t[i]));
      p.chains.push_back(std::move(c));
    } else if (t[0] == "lab") {
      if (t.size() < 3)
        lr.error("lab <name> [mlab] <alm>...");
      PackedLab l;
      l.name = unescape_name(t[1]);
      size_t i = 2;
      if (t[2] == "mlab") {
        l.mlab = true;
        i = 3;
      }
      for (; i < t.size(); i++)
        l.alms.push_back(unescape_name(t[i]));
      p.labs.push_back(std::move(l));
    } else if (t[0] == "block") {
      if (t.size() < 3)
        lr.error("block <name> <type> role=cell...");
      PackedBlock b;
      b.name = unescape_name(t[1]);
      b.type = std::string(t[2]);
      block_type_t bt;
      if (!block_type_from_name(b.type, bt))
        lr.error("unknown block type '" + b.type + "'");
      for (size_t i = 3; i < t.size(); i++) {
        if (!split_kv(t[i], k, v))
          lr.error("expected role=cell, got '" + std::string(t[i]) + "'");
        b.roles.emplace_back(std::string(k), unescape_name(v));
      }
      p.blocks.push_back(std::move(b));
    } else {
      lr.error("unknown line '" + std::string(t[0]) + "'");
    }
  }
  return p;
}

PackedNetlist read_pack(const std::string &path) {
  std::string s = read_file(path);
  return parse_pack(s, path);
}

std::string write_pack(const PackedNetlist &p) {
  std::string o;
  o.reserve(p.alms.size() * 160 + 4096);
  Header h = p.header;
  h.kind = "pack";
  write_header(o, h);
  for (const PackedAlm &a : p.alms) {
    o += "alm ";
    append_escaped(o, a.name);
    for (int s = 0; s < SLOT_COUNT; s++)
      if (!a.cell[s].empty()) {
        o += ' ';
        o += alm_slot_names[s];
        o += '=';
        append_escaped(o, a.cell[s]);
      }
    for (int h = 0; h < 2; h++)
      if (!a.mask[h].empty()) {
        o += h ? " b.mask=" : " t.mask=";
        o += a.mask[h];
      }
    for (int h = 0; h < 2; h++)
      if (!a.in[h].empty()) {
        o += h ? " b.in=" : " t.in=";
        append_list(o, a.in[h]);
      }
    if (!a.absorbed.empty()) {
      o += " absorbed=";
      append_list(o, a.absorbed);
    }
    for (const auto &e : a.ext) {
      o += ' ';
      o += e.first;
      o += '=';
      o += e.second;
    }
    o += '\n';
  }
  for (const PackedChain &c : p.chains) {
    o += "chain ";
    append_escaped(o, c.name);
    for (const auto &a : c.alms) {
      o += ' ';
      append_escaped(o, a);
    }
    o += '\n';
  }
  for (const PackedLab &l : p.labs) {
    o += "lab ";
    append_escaped(o, l.name);
    if (l.mlab)
      o += " mlab";
    for (const auto &a : l.alms) {
      o += ' ';
      append_escaped(o, a);
    }
    o += '\n';
  }
  for (const PackedBlock &b : p.blocks) {
    o += "block ";
    append_escaped(o, b.name);
    o += ' ';
    o += b.type;
    for (const auto &r : b.roles) {
      o += ' ';
      o += r.first;
      o += '=';
      append_escaped(o, r.second);
    }
    o += '\n';
  }
  return o;
}

std::vector<std::string> PackedNetlist::validate() const {
  std::vector<std::string> err;
  std::unordered_set<std::string> names, cells, alm_names, in_chain;
  auto name = [&](const std::string &n) {
    if (n.empty())
      err.push_back("object with an empty name");
    else if (!names.insert(n).second)
      err.push_back("duplicate object name " + n);
  };
  auto cell = [&](const std::string &obj, const std::string &c) {
    if (!c.empty() && !cells.insert(c).second)
      err.push_back("cell " + c + " used twice (again in " + obj + ")");
  };
  for (const PackedAlm &a : alms) {
    name(a.name);
    alm_names.insert(a.name);
    for (int s = 0; s < SLOT_COUNT; s++)
      cell(a.name, a.cell[s]);
    for (const auto &c : a.absorbed)
      cell(a.name, c);
    bool lut6 = !a.cell[SLOT_LUT6].empty();
    for (int h = 0; h < 2; h++) {
      int n = !a.cell[SLOT_T_LUT + h].empty() + !a.cell[SLOT_T_ARITH + h].empty() + !a.cell[SLOT_T_MLAB + h].empty();
      if (n > 1 || (lut6 && n))
        err.push_back("ALM " + a.name + ": more than one function in the " + (h ? "bottom" : "top") + " half");
    }
  }
  for (const PackedChain &c : chains) {
    name(c.name);
    for (const auto &a : c.alms) {
      if (!alm_names.count(a))
        err.push_back("chain " + c.name + ": unknown ALM " + a);
      if (!in_chain.insert(a).second)
        err.push_back("ALM " + a + " is in more than one chain (or twice in one)");
    }
  }
  for (const PackedLab &l : labs) {
    name(l.name);
    if (l.alms.size() > size_t(ALMS_PER_LAB))
      err.push_back("lab " + l.name + " has more than " + std::to_string(ALMS_PER_LAB) + " ALMs");
    for (const auto &a : l.alms)
      if (!alm_names.count(a))
        err.push_back("lab " + l.name + ": unknown ALM " + a);
  }
  for (const PackedBlock &b : blocks) {
    name(b.name);
    for (const auto &r : b.roles)
      if (r.first.substr(0, 2) != "x.")
        cell(b.name, r.second);
  }
  return err;
}

} // namespace qcv
