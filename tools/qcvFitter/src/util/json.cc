#include "util/json.h"
#include "util/text.h"

#include <cstring>

namespace qcv {

void JsonCursor::error(const std::string &msg) const {
  size_t line = 1;
  for (const char *q = b_; q < p_ && q < e_; q++)
    line += *q == '\n';
  fail_at(file_, line, "JSON: " + msg);
}

char JsonCursor::peek() {
  ws();
  if (p_ >= e_)
    return 0;
  char c = *p_;
  if (c == '-' || (c >= '0' && c <= '9'))
    return 'n';
  if (c == 'n')
    return 'z';
  return c;
}

void JsonCursor::expect(char c) {
  ws();
  if (p_ >= e_ || *p_ != c)
    error(std::string("expected '") + c + "'");
  p_++;
}

void JsonCursor::begin_object() {
  expect('{');
  first_ = true;
}

bool JsonCursor::next_key(std::string_view &key) {
  ws();
  if (p_ < e_ && *p_ == '}') {
    p_++;
    first_ = false;
    return false;
  }
  if (!first_)
    expect(',');
  first_ = false;
  key = string();
  expect(':');
  return true;
}

void JsonCursor::begin_array() {
  expect('[');
  first_ = true;
}

bool JsonCursor::next_elem() {
  ws();
  if (p_ < e_ && *p_ == ']') {
    p_++;
    first_ = false;
    return false;
  }
  if (!first_)
    expect(',');
  first_ = false;
  return true;
}

std::string_view JsonCursor::string() {
  expect('"');
  const char *s = p_;
  // Fast path: no escapes.
  while (p_ < e_ && *p_ != '"' && *p_ != '\\')
    p_++;
  if (p_ >= e_)
    error("unterminated string");
  if (*p_ == '"') {
    std::string_view v(s, size_t(p_ - s));
    p_++;
    return v;
  }
  scratch_.assign(s, size_t(p_ - s));
  while (p_ < e_ && *p_ != '"') {
    if (*p_ != '\\') {
      scratch_ += *p_++;
      continue;
    }
    p_++;
    if (p_ >= e_)
      break;
    char c = *p_++;
    switch (c) {
    case 'n': scratch_ += '\n'; break;
    case 't': scratch_ += '\t'; break;
    case 'r': scratch_ += '\r'; break;
    case 'b': scratch_ += '\b'; break;
    case 'f': scratch_ += '\f'; break;
    case 'u': {
      if (e_ - p_ < 4)
        error("bad \\u escape");
      unsigned v = 0;
      for (int i = 0; i < 4; i++) {
        char h = *p_++;
        v = v * 16 + unsigned(h >= 'a' ? h - 'a' + 10 : h >= 'A' ? h - 'A' + 10 : h - '0');
      }
      if (v < 0x80) {
        scratch_ += char(v);
      } else if (v < 0x800) {
        scratch_ += char(0xc0 | (v >> 6));
        scratch_ += char(0x80 | (v & 0x3f));
      } else {
        scratch_ += char(0xe0 | (v >> 12));
        scratch_ += char(0x80 | ((v >> 6) & 0x3f));
        scratch_ += char(0x80 | (v & 0x3f));
      }
      break;
    }
    default: scratch_ += c; break; // \" \\ \/
    }
  }
  if (p_ >= e_)
    error("unterminated string");
  p_++;
  return scratch_;
}

int64_t JsonCursor::integer() {
  ws();
  bool neg = false;
  if (p_ < e_ && *p_ == '-') {
    neg = true;
    p_++;
  }
  if (p_ >= e_ || *p_ < '0' || *p_ > '9')
    error("expected a number");
  int64_t v = 0;
  while (p_ < e_ && *p_ >= '0' && *p_ <= '9')
    v = v * 10 + (*p_++ - '0');
  // Fractions and exponents are not used by Yosys; skip them if present.
  while (p_ < e_ && (*p_ == '.' || *p_ == 'e' || *p_ == 'E' || *p_ == '+' || *p_ == '-' ||
                     (*p_ >= '0' && *p_ <= '9')))
    p_++;
  return neg ? -v : v;
}

bool JsonCursor::boolean() {
  ws();
  if (e_ - p_ >= 4 && !memcmp(p_, "true", 4)) {
    p_ += 4;
    return true;
  }
  if (e_ - p_ >= 5 && !memcmp(p_, "false", 5)) {
    p_ += 5;
    return false;
  }
  error("expected true or false");
}

void JsonCursor::null() {
  ws();
  if (e_ - p_ >= 4 && !memcmp(p_, "null", 4)) {
    p_ += 4;
    return;
  }
  error("expected null");
}

void JsonCursor::skip_string() {
  p_++; // opening quote
  while (true) {
    const char *q = static_cast<const char *>(memchr(p_, '"', size_t(e_ - p_)));
    if (!q)
      error("unterminated string");
    // Count the backslashes before the quote.
    const char *r = q;
    while (r > p_ && r[-1] == '\\')
      r--;
    p_ = q + 1;
    if (((q - r) & 1) == 0)
      return;
  }
}

void JsonCursor::skip() {
  ws();
  if (p_ >= e_)
    error("unexpected end of input");
  char c = *p_;
  if (c == '"') {
    skip_string();
    first_ = false;
    return;
  }
  if (c == '{' || c == '[') {
    int depth = 0;
    while (p_ < e_) {
      char d = *p_;
      if (d == '"') {
        skip_string();
        continue;
      }
      if (d == '{' || d == '[')
        depth++;
      else if (d == '}' || d == ']') {
        depth--;
        if (depth == 0) {
          p_++;
          first_ = false;
          return;
        }
      }
      p_++;
    }
    error("unterminated object or array");
  }
  // number, true, false, null
  while (p_ < e_ && *p_ != ',' && *p_ != '}' && *p_ != ']' && *p_ != ' ' && *p_ != '\n' && *p_ != '\t' &&
         *p_ != '\r')
    p_++;
  first_ = false;
}

} // namespace qcv
