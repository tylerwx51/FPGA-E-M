// Pull parser for JSON over an in-memory buffer (usually a mapped file).
// No DOM: the caller walks objects and arrays and skips what it does not
// need, which is what makes the 300 MB Yosys netlist load in about a second.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace qcv {

class JsonCursor {
public:
  JsonCursor(const char *p, size_t n, std::string file) : b_(p), p_(p), e_(p + n), file_(std::move(file)) {}

  // Type of the next value: '{', '[', '"', 'n' (number), 't', 'f', 'z' (null), 0 at end.
  char peek();
  // Objects: begin_object(), then while (next_key(k)) { ...read or skip value... }
  void begin_object();
  bool next_key(std::string_view &key);
  // Arrays: begin_array(), then while (next_elem()) { ...read value... }
  void begin_array();
  bool next_elem();
  // Strings: the view is valid until the next string() call (it points into
  // the buffer unless the string has escapes).
  std::string_view string();
  int64_t integer();
  bool boolean();
  void null();
  void skip();                       // any value
  size_t offset() const { return size_t(p_ - b_); }
  void seek(size_t off) { p_ = b_ + off; first_ = false; }
  [[noreturn]] void error(const std::string &msg) const;

private:
  void ws() {
    while (p_ < e_ && (*p_ == ' ' || *p_ == '\n' || *p_ == '\t' || *p_ == '\r'))
      p_++;
  }
  void expect(char c);
  void skip_string();
  const char *b_, *p_, *e_;
  std::string file_;
  std::string scratch_;
  bool first_ = false;               // just after '{' or '['
};

} // namespace qcv
