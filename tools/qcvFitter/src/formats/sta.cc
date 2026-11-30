#include "formats/sta.h"

#include <cmath>
#include <cstdio>

namespace qcv {

static int64_t ps(const LineReader &lr, std::string_view s) {
  if (s == "inf")
    return SLACK_INF;
  return to_int(lr, s);
}

static void put_ps(std::string &o, int64_t v) {
  if (v == SLACK_INF)
    o += "inf";
  else
    o += std::to_string(v);
}

static float crit(const LineReader &lr, std::string_view s) {
  double v = to_double(lr, s);
  if (v < 0 || v > 1)
    lr.error("criticality must be in [0, 1]");
  return float(v);
}

static void put_crit(std::string &o, float c) {
  // Four decimals: what the cost functions need, and stable on round trip.
  char b[16];
  snprintf(b, sizeof b, "%.4f", double(c));
  o += b;
}

StaFile parse_sta(std::string_view text, const std::string &file) {
  StaFile s;
  LineReader lr(text, file);
  read_magic(lr, s.header, "sta");
  StaPath *path = nullptr;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (read_header_line(lr, s.header))
      continue;
    auto need = [&](size_t n, const char *usage) {
      if (t.size() != n)
        lr.error(std::string("usage: ") + usage);
    };
    if (t[0] == "clock") {
      need(3, "clock <name> <period_ps>");
      s.clocks.push_back({unescape_name(t[1]), to_int(lr, t[2])});
    } else if (t[0] == "summary") {
      need(6, "summary <clock> <wns_ps> <tns_ps> <endpoints> <failing>");
      s.summaries.push_back({unescape_name(t[1]), ps(lr, t[2]), to_int(lr, t[3]), to_int(lr, t[4]), to_int(lr, t[5])});
    } else if (t[0] == "net") {
      need(4, "net <name> <slack_ps> <crit>");
      s.nets.push_back({unescape_name(t[1]), ps(lr, t[2]), crit(lr, t[3])});
    } else if (t[0] == "conn") {
      need(7, "conn <net> <cell> <port> <bit> <slack_ps> <crit>");
      s.conns.push_back({unescape_name(t[1]), unescape_name(t[2]), unescape_name(t[3]), int(to_int(lr, t[4])),
                         ps(lr, t[5]), crit(lr, t[6])});
    } else if (t[0] == "path") {
      need(6, "path <id> <slack_ps> <launch_clock> <capture_clock> <required_ps>");
      StaPath p;
      p.id = int(to_int(lr, t[1]));
      p.slack_ps = ps(lr, t[2]);
      p.launch = unescape_name(t[3]);
      p.capture = unescape_name(t[4]);
      p.required_ps = to_int(lr, t[5]);
      s.paths.push_back(std::move(p));
      path = &s.paths.back();
    } else if (t[0] == "pt") {
      need(7, "pt <cell> <port> <bit> <arrival_ps> <incr_ps> <net>|-");
      if (!path)
        lr.error("pt before any path");
      StaPoint q;
      q.cell = unescape_name(t[1]);
      q.port = unescape_name(t[2]);
      q.bit = int(to_int(lr, t[3]));
      q.arrival_ps = to_int(lr, t[4]);
      q.incr_ps = to_int(lr, t[5]);
      if (t[6] != "-")
        q.net = unescape_name(t[6]);
      path->points.push_back(std::move(q));
    } else {
      lr.error("unknown line '" + std::string(t[0]) + "'");
    }
  }
  return s;
}

StaFile read_sta(const std::string &path) {
  std::string s = read_file(path);
  return parse_sta(s, path);
}

std::string write_sta(const StaFile &s) {
  std::string o;
  o.reserve(s.nets.size() * 64 + s.conns.size() * 128 + 4096);
  Header h = s.header;
  h.kind = "sta";
  write_header(o, h);
  for (const StaClock &c : s.clocks) {
    o += "clock ";
    append_escaped(o, c.name);
    o += ' ' + std::to_string(c.period_ps) + '\n';
  }
  for (const StaSummary &m : s.summaries) {
    o += "summary ";
    append_escaped(o, m.clock);
    o += ' ';
    put_ps(o, m.wns_ps);
    o += ' ' + std::to_string(m.tns_ps) + ' ' + std::to_string(m.endpoints) + ' ' + std::to_string(m.failing) + '\n';
  }
  for (const StaNet &n : s.nets) {
    o += "net ";
    append_escaped(o, n.name);
    o += ' ';
    put_ps(o, n.slack_ps);
    o += ' ';
    put_crit(o, n.crit);
    o += '\n';
  }
  for (const StaConn &c : s.conns) {
    o += "conn ";
    append_escaped(o, c.net);
    o += ' ';
    append_escaped(o, c.cell);
    o += ' ';
    append_escaped(o, c.port);
    o += ' ' + std::to_string(c.bit) + ' ';
    put_ps(o, c.slack_ps);
    o += ' ';
    put_crit(o, c.crit);
    o += '\n';
  }
  for (const StaPath &p : s.paths) {
    o += "path " + std::to_string(p.id) + ' ';
    put_ps(o, p.slack_ps);
    o += ' ';
    append_escaped(o, p.launch);
    o += ' ';
    append_escaped(o, p.capture);
    o += ' ' + std::to_string(p.required_ps) + '\n';
    for (const StaPoint &q : p.points) {
      o += "pt ";
      append_escaped(o, q.cell);
      o += ' ';
      append_escaped(o, q.port);
      o += ' ' + std::to_string(q.bit) + ' ' + std::to_string(q.arrival_ps) + ' ' + std::to_string(q.incr_ps) + ' ';
      if (q.net.empty())
        o += '-';
      else
        append_escaped(o, q.net);
      o += '\n';
    }
  }
  return o;
}

} // namespace qcv
