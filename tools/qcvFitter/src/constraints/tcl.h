// Minimal Tcl command splitter for .qsf and .sdc files: commands, words,
// "quoted" and {braced} words, [nested commands] at the start of a word,
// comments, ';' and backslash-newline. No variables or evaluation. Brackets
// inside a bare word are literal (Quartus writes `-to KEY[0]`).
#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace qcv {

struct TclCommand;

struct TclWord {
  enum Kind { BARE, QUOTED, BRACED, COMMAND } kind = BARE;
  std::string text;                  // contents without the quotes/braces/brackets
  std::vector<TclCommand> sub;       // COMMAND: the parsed inner command(s)
};

struct TclCommand {
  std::vector<TclWord> words;
  size_t line = 0;
  std::string name() const { return words.empty() ? std::string() : words[0].text; }
};

std::vector<TclCommand> tcl_parse(std::string_view src, const std::string &file, size_t first_line = 1);
// Splits a Tcl list (the contents of a braced word) into its elements.
std::vector<std::string> tcl_list(std::string_view s);
// Quartus-style wildcard match: '*' and '?' are wildcards, everything else
// (including '[' and ']') is literal.
bool glob_match(std::string_view pattern, std::string_view s);

} // namespace qcv
