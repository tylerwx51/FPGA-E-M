#include "asm/lnetlist.h"
#include "util/text.h"

#include <algorithm>

namespace qcv {

void LNetlist::Cell::conn(const std::string &port, int32_t net, bool out, int bit) {
  for (auto &p : ports)
    if (p.name == port) {
      if (int(p.bits.size()) <= bit)
        p.bits.resize(size_t(bit) + 1, CX);
      p.bits[size_t(bit)] = net;
      return;
    }
  Port p;
  p.name = port;
  p.out = out;
  p.bits.assign(size_t(bit) + 1, CX);
  p.bits[size_t(bit)] = net;
  ports.push_back(std::move(p));
}

void LNetlist::Cell::param_bits(const std::string &key, uint64_t value, int width) {
  std::string s;
  for (int i = width - 1; i >= 0; i--)
    s += ((value >> i) & 1) ? '1' : '0';
  params.push_back({key, s});
}

int32_t LNetlist::add_net(const std::string &name) {
  auto it = net_by_name.find(name);
  if (it != net_by_name.end())
    fail("unfit: duplicate net name " + name);
  int32_t id = int32_t(net_names.size());
  net_names.push_back(name);
  net_by_name[name] = id;
  return id;
}

LNetlist::Cell &LNetlist::add_cell(const std::string &name, const std::string &type) {
  cells.emplace_back();
  cells.back().name = name;
  cells.back().type = type;
  return cells.back();
}

void LNetlist::port_bit(const std::string &base, int dir, int bit, int32_t net) {
  for (auto &p : ports)
    if (p.name == base) {
      if (int(p.bits.size()) <= bit)
        p.bits.resize(size_t(bit) + 1, CX);
      p.bits[size_t(bit)] = net;
      return;
    }
  TopPort p;
  p.name = base;
  p.dir = dir;
  p.bits.assign(size_t(bit) + 1, CX);
  p.bits[size_t(bit)] = net;
  ports.push_back(std::move(p));
}

void LNetlist::finalize_port_names() {
  for (const auto &p : ports)
    for (size_t i = 0; i < p.bits.size(); i++) {
      int32_t n = p.bits[i];
      if (n <= CX)
        continue;
      std::string want = p.bits.size() == 1 ? p.name : p.name + "[" + std::to_string(i) + "]";
      if (net_names[size_t(n)] == want)
        continue;
      net_by_name.erase(net_names[size_t(n)]);
      net_names[size_t(n)] = want;
      net_by_name[want] = n;
    }
}

std::pair<std::string, int> split_bit_name(const std::string &s) {
  if (s.size() > 3 && s.back() == ']') {
    auto lb = s.rfind('[');
    if (lb != std::string::npos && lb > 0) {
      int64_t v;
      if (parse_int(std::string_view(s).substr(lb + 1, s.size() - lb - 2), v) && v >= 0)
        return {s.substr(0, lb), int(v)};
    }
  }
  return {s, -1};
}

namespace {

void jstr(std::string &o, const std::string &s) {
  o += '"';
  for (char c : s) {
    unsigned char u = static_cast<unsigned char>(c);
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if (u < 0x20) {
      char b[8];
      snprintf(b, sizeof b, "\\u%04x", u);
      o += b;
    } else
      o += c;
  }
  o += '"';
}

void jbits(std::string &o, const std::vector<int32_t> &bits) {
  o += '[';
  for (size_t i = 0; i < bits.size(); i++) {
    if (i)
      o += ", ";
    int32_t b = bits[i];
    if (b == LNetlist::C0)
      o += "\"0\"";
    else if (b == LNetlist::C1)
      o += "\"1\"";
    else if (b == LNetlist::CX)
      o += "\"x\"";
    else
      o += std::to_string(b - 1); // Yosys bit ids start at 2; net 3 -> bit 2
  }
  o += ']';
}

} // namespace

std::string LNetlist::to_json() const {
  std::string o;
  o.reserve(256 + cells.size() * 400);
  o += "{\n  \"creator\": \"qcvfitter unfit\",\n  \"modules\": {\n    ";
  jstr(o, top);
  o += ": {\n      \"attributes\": { \"top\": \"00000000000000000000000000000001\" },\n      \"ports\": {";
  for (size_t i = 0; i < ports.size(); i++) {
    o += i ? ",\n        " : "\n        ";
    jstr(o, ports[i].name);
    o += ": { \"direction\": ";
    o += ports[i].dir == 0 ? "\"input\"" : ports[i].dir == 1 ? "\"output\"" : "\"inout\"";
    o += ", \"bits\": ";
    jbits(o, ports[i].bits);
    o += " }";
  }
  o += "\n      },\n      \"cells\": {";
  for (size_t i = 0; i < cells.size(); i++) {
    const Cell &c = cells[i];
    o += i ? ",\n        " : "\n        ";
    jstr(o, c.name);
    o += ": {\n          \"hide_name\": 0,\n          \"type\": ";
    jstr(o, c.type);
    o += ",\n          \"parameters\": {";
    for (size_t k = 0; k < c.params.size(); k++) {
      o += k ? ", " : " ";
      jstr(o, c.params[k].first);
      o += ": ";
      jstr(o, c.params[k].second);
    }
    o += " },\n          \"attributes\": { },\n          \"port_directions\": {";
    for (size_t k = 0; k < c.ports.size(); k++) {
      o += k ? ", " : " ";
      jstr(o, c.ports[k].name);
      o += c.ports[k].out ? ": \"output\"" : c.ports[k].inout ? ": \"inout\"" : ": \"input\"";
    }
    o += " },\n          \"connections\": {";
    for (size_t k = 0; k < c.ports.size(); k++) {
      o += k ? ", " : " ";
      jstr(o, c.ports[k].name);
      o += ": ";
      jbits(o, c.ports[k].bits);
    }
    o += " }\n        }";
  }
  o += "\n      },\n      \"netnames\": {";
  bool first = true;
  std::vector<bool> in_port(net_names.size(), false);
  for (const auto &p : ports) {
    o += first ? "\n        " : ",\n        ";
    first = false;
    jstr(o, p.name);
    o += ": { \"hide_name\": 0, \"bits\": ";
    jbits(o, p.bits);
    o += " }";
    for (int32_t b : p.bits)
      if (b > CX)
        in_port[size_t(b)] = true;
  }
  for (size_t n = 3; n < net_names.size(); n++) {
    if (in_port[n])
      continue;
    o += first ? "\n        " : ",\n        ";
    first = false;
    jstr(o, net_names[n]);
    o += ": { \"hide_name\": ";
    o += net_names[n][0] == '$' ? "1" : "0";
    o += ", \"bits\": [" + std::to_string(n - 1) + "] }";
  }
  o += "\n      }\n    }\n  }\n}\n";
  return o;
}

} // namespace qcv
