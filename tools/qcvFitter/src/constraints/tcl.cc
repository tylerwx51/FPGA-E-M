#include "constraints/tcl.h"
#include "util/text.h"

namespace qcv {

namespace {

struct P {
  std::string_view s;
  size_t i = 0;
  size_t line;
  const std::string &file;
  P(std::string_view src, const std::string &f, size_t l) : s(src), line(l), file(f) {}

  bool end() const { return i >= s.size(); }
  char c() const { return s[i]; }
  void adv() {
    if (s[i] == '\n')
      line++;
    i++;
  }
  // Skips spaces and backslash-newlines inside a command.
  void blanks() {
    while (!end()) {
      if (c() == ' ' || c() == '\t' || c() == '\r')
        adv();
      else if (c() == '\\' && i + 1 < s.size() && s[i + 1] == '\n') {
        adv();
        adv();
      } else
        break;
    }
  }
  // Text up to the matching close bracket, handling nesting (and, for '[',
  // braces and quotes inside).
  std::string matched(char open, char close) {
    size_t start_line = line;
    adv(); // open
    int depth = 1;
    std::string out;
    while (!end()) {
      char ch = c();
      if (ch == '\\' && i + 1 < s.size()) {
        out += ch;
        adv();
        out += c();
        adv();
        continue;
      }
      if (ch == open)
        depth++;
      else if (ch == close) {
        if (--depth == 0) {
          adv();
          return out;
        }
      }
      out += ch;
      adv();
    }
    fail_at(file, start_line, std::string("unterminated '") + open + "'");
  }

  std::vector<TclCommand> commands(char terminator) {
    std::vector<TclCommand> cmds;
    while (true) {
      // Between commands: whitespace, newlines, ';' and comments.
      while (!end() && (c() == ' ' || c() == '\t' || c() == '\r' || c() == '\n' || c() == ';'))
        adv();
      if (end() || (terminator && c() == terminator))
        return cmds;
      if (c() == '#') {
        while (!end() && c() != '\n') {
          if (c() == '\\' && i + 1 < s.size() && s[i + 1] == '\n')
            adv();
          adv();
        }
        continue;
      }
      TclCommand cmd;
      cmd.line = line;
      while (true) {
        blanks();
        if (end() || c() == '\n' || c() == ';' || (terminator && c() == terminator))
          break;
        TclWord w;
        if (c() == '{') {
          w.kind = TclWord::BRACED;
          w.text = matched('{', '}');
        } else if (c() == '"') {
          w.kind = TclWord::QUOTED;
          size_t start_line = line;
          adv();
          while (!end() && c() != '"') {
            if (c() == '\\' && i + 1 < s.size()) {
              adv();
              if (c() != '\n')
                w.text += c();
              adv();
              continue;
            }
            w.text += c();
            adv();
          }
          if (end())
            fail_at(file, start_line, "unterminated quote");
          adv();
        } else if (c() == '[') {
          w.kind = TclWord::COMMAND;
          size_t l0 = line;
          w.text = matched('[', ']');
          w.sub = tcl_parse(w.text, file, l0);
        } else {
          while (!end() && c() != ' ' && c() != '\t' && c() != '\r' && c() != '\n' && c() != ';' &&
                 !(terminator && c() == terminator)) {
            if (c() == '\\' && i + 1 < s.size() && s[i + 1] == '\n')
              break;
            w.text += c();
            adv();
          }
        }
        cmd.words.push_back(std::move(w));
      }
      if (!cmd.words.empty())
        cmds.push_back(std::move(cmd));
    }
  }
};

} // namespace

std::vector<TclCommand> tcl_parse(std::string_view src, const std::string &file, size_t first_line) {
  P p(src, file, first_line);
  return p.commands(0);
}

std::vector<std::string> tcl_list(std::string_view s) {
  std::vector<std::string> r;
  size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r'))
      i++;
    if (i >= s.size())
      break;
    if (s[i] == '{') {
      int d = 1;
      size_t st = ++i;
      while (i < s.size() && d) {
        if (s[i] == '{')
          d++;
        else if (s[i] == '}')
          d--;
        i++;
      }
      r.emplace_back(s.substr(st, i - st - 1));
    } else if (s[i] == '"') {
      size_t st = ++i;
      while (i < s.size() && s[i] != '"')
        i++;
      r.emplace_back(s.substr(st, i - st));
      i++;
    } else {
      size_t st = i;
      while (i < s.size() && s[i] != ' ' && s[i] != '\t' && s[i] != '\n' && s[i] != '\r')
        i++;
      r.emplace_back(s.substr(st, i - st));
    }
  }
  return r;
}

bool glob_match(std::string_view p, std::string_view s) {
  size_t pi = 0, si = 0, star = std::string_view::npos, mark = 0;
  while (si < s.size()) {
    if (pi < p.size() && (p[pi] == '?' || p[pi] == s[si])) {
      pi++;
      si++;
    } else if (pi < p.size() && p[pi] == '*') {
      star = pi++;
      mark = si;
    } else if (star != std::string_view::npos) {
      pi = star + 1;
      si = ++mark;
    } else {
      return false;
    }
  }
  while (pi < p.size() && p[pi] == '*')
    pi++;
  return pi == p.size();
}

} // namespace qcv
