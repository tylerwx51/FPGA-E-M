#include "constraints/constraints.h"
#include "util/text.h"

namespace qcv {

static std::string cmd_text(const TclCommand &c) {
  std::string s;
  for (const auto &w : c.words) {
    if (!s.empty())
      s += ' ';
    if (w.kind == TclWord::QUOTED)
      s += '"' + w.text + '"';
    else if (w.kind == TclWord::BRACED)
      s += '{' + w.text + '}';
    else if (w.kind == TclWord::COMMAND)
      s += '[' + w.text + ']';
    else
      s += w.text;
  }
  return s;
}

Qsf parse_qsf(const std::string &text, const std::string &file) {
  Qsf q;
  q.file = file;
  for (const TclCommand &c : tcl_parse(text, file)) {
    std::string cmd = c.name();
    bool glob = cmd == "set_global_assignment", inst = cmd == "set_instance_assignment",
         loc = cmd == "set_location_assignment";
    if (!glob && !inst && !loc) {
      q.unknown.push_back(file + ":" + std::to_string(c.line) + ": " + cmd_text(c));
      continue;
    }
    QsfAssignment a;
    a.line = c.line;
    std::vector<std::string> pos;
    bool bad = false;
    for (size_t i = 1; i < c.words.size(); i++) {
      const std::string &w = c.words[i].text;
      auto arg = [&](std::string &dst) {
        if (i + 1 >= c.words.size())
          bad = true;
        else
          dst = c.words[++i].text;
      };
      if (c.words[i].kind == TclWord::BARE && w == "-name")
        arg(a.name);
      else if (c.words[i].kind == TclWord::BARE && w == "-to")
        arg(a.to);
      else if (c.words[i].kind == TclWord::BARE && w == "-from")
        arg(a.from);
      else if (c.words[i].kind == TclWord::BARE && w == "-entity")
        arg(a.entity);
      else if (c.words[i].kind == TclWord::BARE && w == "-section_id")
        arg(a.section);
      else if (c.words[i].kind == TclWord::BARE && w == "-tag")
        arg(a.tag);
      else if (c.words[i].kind == TclWord::BARE && w.size() > 1 && w[0] == '-' && !(w[1] >= '0' && w[1] <= '9'))
        bad = true; // unknown option
      else
        pos.push_back(w);
    }
    if (loc) {
      a.name = "LOCATION";
      if (pos.size() != 1 || a.to.empty())
        bad = true;
      else
        a.value = pos[0];
    } else {
      if (pos.size() != 1 || a.name.empty())
        bad = true;
      else
        a.value = pos[0];
    }
    if (bad) {
      q.unknown.push_back(file + ":" + std::to_string(c.line) + ": " + cmd_text(c));
      continue;
    }
    if (glob) {
      if (a.name == "FAMILY")
        q.family = a.value;
      else if (a.name == "DEVICE")
        q.device = a.value;
      else if (a.name == "TOP_LEVEL_ENTITY")
        q.top = a.value;
      q.globals.push_back(std::move(a));
    } else if (inst) {
      q.instances.push_back(std::move(a));
    } else {
      q.locations.push_back(std::move(a));
    }
  }
  return q;
}

Qsf read_qsf(const std::string &path) { return parse_qsf(read_file(path), path); }

std::vector<std::string> Qsf::global(const std::string &name) const {
  std::vector<std::string> r;
  for (const auto &a : globals)
    if (a.name == name)
      r.push_back(a.value);
  return r;
}

static bool has_wild(const std::string &s) { return s.find_first_of("*?") != std::string::npos; }

std::string Qsf::location(const std::string &port_bit) const {
  std::string exact, wild;
  for (const auto &a : locations) {
    if (a.to == port_bit)
      exact = a.value;
    else if (has_wild(a.to) && glob_match(a.to, port_bit))
      wild = a.value;
  }
  return exact.empty() ? wild : exact;
}

std::map<std::string, std::string> Qsf::assignments(const std::string &target) const {
  std::map<std::string, std::string> r;
  // Wildcard matches first, exact matches override them.
  for (int pass = 0; pass < 2; pass++)
    for (const auto &a : instances) {
      bool exact = a.to == target;
      bool wild = !exact && has_wild(a.to) && glob_match(a.to, target);
      if ((pass == 0 && wild) || (pass == 1 && exact))
        r[a.name] = a.value;
    }
  return r;
}

} // namespace qcv
