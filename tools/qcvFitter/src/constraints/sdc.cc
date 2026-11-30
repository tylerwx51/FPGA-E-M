#include "constraints/constraints.h"
#include "util/text.h"

#include <cstdlib>
#include <set>

namespace qcv {

namespace {

// Options of one command after splitting: flags, valued options (possibly
// repeated) and positional words.
struct Args {
  std::set<std::string> flags;
  std::vector<std::pair<std::string, const TclWord *>> opts;
  std::vector<const TclWord *> pos;
  std::string error;
  bool flag(const char *f) const { return flags.count(f) != 0; }
  const TclWord *opt(const char *o) const {
    for (auto &e : opts)
      if (e.first == o)
        return e.second;
    return nullptr;
  }
};

Args split_args(const TclCommand &c, const std::set<std::string> &flags, const std::set<std::string> &valued) {
  Args a;
  for (size_t i = 1; i < c.words.size(); i++) {
    const TclWord &w = c.words[i];
    bool is_opt = w.kind == TclWord::BARE && w.text.size() > 1 && w.text[0] == '-' &&
                  !(w.text[1] >= '0' && w.text[1] <= '9') && w.text[1] != '.';
    if (!is_opt) {
      a.pos.push_back(&w);
      continue;
    }
    if (flags.count(w.text)) {
      a.flags.insert(w.text);
    } else if (valued.count(w.text)) {
      if (i + 1 >= c.words.size()) {
        a.error = "option " + w.text + " needs a value";
        return a;
      }
      a.opts.emplace_back(w.text, &c.words[++i]);
    } else {
      a.error = "unknown option " + w.text;
      return a;
    }
  }
  return a;
}

SdcCollection collection(const TclWord &w) {
  SdcCollection c;
  if (w.kind == TclWord::COMMAND && w.sub.size() == 1) {
    const TclCommand &s = w.sub[0];
    c.kind = s.name();
    for (size_t i = 1; i < s.words.size(); i++) {
      const TclWord &x = s.words[i];
      if (x.kind == TclWord::BARE && x.text.size() > 1 && x.text[0] == '-')
        c.options.push_back(x.text);
      else
        for (auto &p : tcl_list(x.text))
          c.patterns.push_back(p);
    }
    return c;
  }
  c.patterns = tcl_list(w.text);
  return c;
}

bool number(const TclWord &w, double &v) {
  const char *s = w.text.c_str();
  char *e = nullptr;
  v = strtod(s, &e);
  return !w.text.empty() && e && *e == 0;
}

std::string text_of(const TclCommand &c) {
  std::string s;
  for (const auto &w : c.words) {
    if (!s.empty())
      s += ' ';
    if (w.kind == TclWord::BRACED)
      s += '{' + w.text + '}';
    else if (w.kind == TclWord::COMMAND)
      s += '[' + w.text + ']';
    else if (w.kind == TclWord::QUOTED)
      s += '"' + w.text + '"';
    else
      s += w.text;
  }
  return s;
}

void add_paths(const Args &a, std::vector<SdcCollection> &from, std::vector<SdcCollection> &to,
               std::vector<SdcCollection> *through) {
  for (auto &o : a.opts) {
    if (o.first == "-from" || o.first == "-rise_from" || o.first == "-fall_from")
      from.push_back(collection(*o.second));
    else if (o.first == "-to" || o.first == "-rise_to" || o.first == "-fall_to")
      to.push_back(collection(*o.second));
    else if (through && o.first == "-through")
      through->push_back(collection(*o.second));
  }
}

} // namespace

Sdc parse_sdc(const std::string &text, const std::string &file) {
  Sdc d;
  d.file = file;
  for (const TclCommand &c : tcl_parse(text, file)) {
    std::string cmd = c.name();
    std::string err;
    auto where = [&]() { return file + ":" + std::to_string(c.line) + ": "; };
    if (cmd == "create_clock") {
      Args a = split_args(c, {"-add"}, {"-name", "-period", "-waveform"});
      SdcClock k;
      k.line = c.line;
      k.add = a.flag("-add");
      if (auto w = a.opt("-name"))
        k.name = w->text;
      auto p = a.opt("-period");
      if (!p || !number(*p, k.period_ns))
        err = "missing or bad -period";
      if (auto w = a.opt("-waveform"))
        for (auto &e : tcl_list(w->text))
          k.waveform.push_back(atof(e.c_str()));
      if (a.pos.size() > 1)
        err = "more than one target";
      if (a.pos.size() == 1)
        k.targets = collection(*a.pos[0]);
      if (k.name.empty() && !k.targets.patterns.empty())
        k.name = k.targets.patterns[0];
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.clocks.push_back(std::move(k));
    } else if (cmd == "create_generated_clock") {
      Args a = split_args(c, {"-add", "-invert"},
                          {"-name", "-source", "-master_clock", "-multiply_by", "-divide_by", "-phase",
                           "-duty_cycle", "-offset"});
      SdcGeneratedClock g;
      g.line = c.line;
      g.invert = a.flag("-invert");
      if (auto w = a.opt("-name"))
        g.name = w->text;
      if (auto w = a.opt("-source"))
        g.source = collection(*w);
      else
        err = "missing -source";
      if (auto w = a.opt("-master_clock"))
        g.master = w->text;
      if (auto w = a.opt("-multiply_by"))
        g.multiply_by = atoi(w->text.c_str());
      if (auto w = a.opt("-divide_by"))
        g.divide_by = atoi(w->text.c_str());
      if (auto w = a.opt("-phase"))
        g.phase = atof(w->text.c_str());
      if (auto w = a.opt("-duty_cycle"))
        g.duty_cycle = atof(w->text.c_str());
      if (a.pos.size() == 1)
        g.targets = collection(*a.pos[0]);
      else
        err = "expected one target";
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.generated.push_back(std::move(g));
    } else if (cmd == "derive_pll_clocks") {
      Args a = split_args(c, {"-create_base_clocks", "-use_net_name", "-use_tan_name"}, {});
      err = a.error;
      if (err.empty() && !a.pos.empty())
        err = "unexpected arguments";
      if (err.empty())
        d.derive_pll_clocks = true;
    } else if (cmd == "derive_clock_uncertainty") {
      Args a = split_args(c, {"-add", "-overwrite"}, {});
      err = a.error;
      if (err.empty() && !a.pos.empty())
        err = "unexpected arguments";
      if (err.empty())
        d.derive_clock_uncertainty = true;
    } else if (cmd == "set_clock_groups") {
      Args a = split_args(c, {"-asynchronous", "-exclusive", "-physically_exclusive", "-logically_exclusive"},
                          {"-group", "-name"});
      SdcClockGroups g;
      g.line = c.line;
      if (a.flag("-exclusive") || a.flag("-logically_exclusive"))
        g.kind = SdcClockGroups::EXCLUSIVE;
      else if (a.flag("-physically_exclusive"))
        g.kind = SdcClockGroups::PHYSICALLY_EXCLUSIVE;
      else if (!a.flag("-asynchronous"))
        err = "no group kind (-asynchronous/-exclusive)";
      for (auto &o : a.opts)
        if (o.first == "-group")
          g.groups.push_back(collection(*o.second));
      if (g.groups.empty())
        err = "no -group";
      if (!a.pos.empty())
        err = "unexpected arguments";
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.groups.push_back(std::move(g));
    } else if (cmd == "set_false_path" || cmd == "set_multicycle_path" || cmd == "set_max_delay" ||
               cmd == "set_min_delay") {
      Args a = split_args(c, {"-setup", "-hold", "-start", "-end"},
                          {"-from", "-to", "-through", "-rise_from", "-fall_from", "-rise_to", "-fall_to"});
      SdcException x;
      x.line = c.line;
      x.kind = cmd == "set_false_path"        ? SdcException::FALSE_PATH
               : cmd == "set_multicycle_path" ? SdcException::MULTICYCLE
               : cmd == "set_max_delay"       ? SdcException::MAX_DELAY
                                              : SdcException::MIN_DELAY;
      x.setup = a.flag("-setup");
      x.hold = a.flag("-hold");
      x.start = a.flag("-start");
      x.end = a.flag("-end");
      x.rise_from = a.opt("-rise_from") != nullptr;
      x.fall_from = a.opt("-fall_from") != nullptr;
      add_paths(a, x.from, x.to, &x.through);
      if (x.kind == SdcException::FALSE_PATH) {
        if (!a.pos.empty())
          err = "unexpected arguments";
      } else if (a.pos.size() != 1 || !number(*a.pos[0], x.value)) {
        err = "expected one numeric value";
      }
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.exceptions.push_back(std::move(x));
    } else if (cmd == "set_input_delay" || cmd == "set_output_delay") {
      Args a = split_args(c, {"-max", "-min", "-add_delay", "-clock_fall", "-rise", "-fall"},
                          {"-clock", "-reference_pin"});
      SdcIoDelay io;
      io.line = c.line;
      io.input = cmd == "set_input_delay";
      io.min = a.flag("-min");
      io.max = a.flag("-max");
      io.add = a.flag("-add_delay");
      io.clock_fall = a.flag("-clock_fall");
      if (auto w = a.opt("-clock")) {
        auto cl = collection(*w).patterns;
        io.clock = cl.empty() ? std::string() : cl[0];
      }
      if (a.pos.size() != 2 || !number(*a.pos[0], io.delay_ns))
        err = "expected a delay and targets";
      else
        io.targets = collection(*a.pos[1]);
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.io_delays.push_back(std::move(io));
    } else if (cmd == "set_clock_uncertainty") {
      Args a = split_args(c, {"-setup", "-hold", "-add"},
                          {"-from", "-to", "-rise_from", "-fall_from", "-rise_to", "-fall_to"});
      SdcUncertainty u;
      u.line = c.line;
      u.setup = a.flag("-setup");
      u.hold = a.flag("-hold");
      add_paths(a, u.from, u.to, nullptr);
      if (a.pos.empty() || !number(*a.pos[0], u.value_ns))
        err = "expected a value";
      if (!a.error.empty())
        err = a.error;
      if (err.empty())
        d.uncertainties.push_back(std::move(u));
    } else {
      err = "unknown command";
    }
    if (!err.empty())
      d.unknown.push_back(where() + text_of(c) + "   (" + err + ")");
  }
  return d;
}

Sdc read_sdc(const std::string &path) { return parse_sdc(read_file(path), path); }

} // namespace qcv
