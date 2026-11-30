#include "util/text.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

namespace qcv {

void fail(const std::string &msg) { throw Error(msg); }

void fail_at(const std::string &file, size_t line, const std::string &msg) {
  throw Error(file + ":" + std::to_string(line) + ": " + msg);
}

std::string read_file(const std::string &path) {
  FILE *f = fopen(path.c_str(), "rb");
  if (!f)
    fail(path + ": " + strerror(errno));
  std::string s;
  fseek(f, 0, SEEK_END);
  long n = ftell(f);
  fseek(f, 0, SEEK_SET);
  if (n > 0) {
    s.resize(size_t(n));
    if (fread(&s[0], 1, s.size(), f) != s.size()) {
      fclose(f);
      fail(path + ": short read");
    }
  }
  fclose(f);
  return s;
}

void write_file(const std::string &path, const std::string &data) {
  FILE *f = fopen(path.c_str(), "wb");
  if (!f)
    fail(path + ": " + strerror(errno));
  if (fwrite(data.data(), 1, data.size(), f) != data.size()) {
    fclose(f);
    fail(path + ": write failed");
  }
  if (fclose(f) != 0)
    fail(path + ": write failed");
}

MappedFile::MappedFile(const std::string &path) {
  int fd = open(path.c_str(), O_RDONLY);
  if (fd < 0)
    fail(path + ": " + strerror(errno));
  struct stat st;
  if (fstat(fd, &st) == 0 && st.st_size > 0) {
    void *p = mmap(nullptr, size_t(st.st_size), PROT_READ, MAP_PRIVATE, fd, 0);
    if (p != MAP_FAILED) {
      madvise(p, size_t(st.st_size), MADV_SEQUENTIAL);
      data_ = static_cast<const char *>(p);
      size_ = size_t(st.st_size);
      mapped_ = true;
    }
  }
  close(fd);
  if (!mapped_) {
    fallback_ = read_file(path);
    data_ = fallback_.data();
    size_ = fallback_.size();
  }
}

MappedFile::~MappedFile() {
  if (mapped_)
    munmap(const_cast<char *>(data_), size_);
}

bool LineReader::next() {
  while (pos_ < buf_.size()) {
    size_t e = buf_.find('\n', pos_);
    if (e == std::string_view::npos)
      e = buf_.size();
    std::string_view l = buf_.substr(pos_, e - pos_);
    pos_ = e + 1;
    line_++;
    tok_.clear();
    size_t i = 0;
    while (i < l.size()) {
      while (i < l.size() && (l[i] == ' ' || l[i] == '\t' || l[i] == '\r'))
        i++;
      size_t s = i;
      while (i < l.size() && l[i] != ' ' && l[i] != '\t' && l[i] != '\r')
        i++;
      if (i > s)
        tok_.push_back(l.substr(s, i - s));
    }
    if (tok_.empty() || tok_[0][0] == '#')
      continue;
    return true;
  }
  return false;
}

static const char hexd[] = "0123456789ABCDEF";

void append_escaped(std::string &out, std::string_view s) {
  if (s == "-") {
    out += "%2D";
    return;
  }
  if (s.empty()) {
    out += "%";  // never produced for real names; keeps the token non-empty
    return;
  }
  for (unsigned char c : s) {
    if (c <= 0x20 || c == 0x7f || c == '%') {
      out += '%';
      out += hexd[c >> 4];
      out += hexd[c & 15];
    } else {
      out += char(c);
    }
  }
}

std::string escape_name(std::string_view s) {
  std::string o;
  o.reserve(s.size());
  append_escaped(o, s);
  return o;
}

static int hexval(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  return -1;
}

std::string unescape_name(std::string_view s) {
  if (s == "%")
    return std::string();
  if (s.find('%') == std::string_view::npos)
    return std::string(s);
  std::string o;
  o.reserve(s.size());
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '%' && i + 2 < s.size() && hexval(s[i + 1]) >= 0 && hexval(s[i + 2]) >= 0) {
      o += char(hexval(s[i + 1]) * 16 + hexval(s[i + 2]));
      i += 2;
    } else {
      o += s[i];
    }
  }
  return o;
}

bool parse_int(std::string_view s, int64_t &v) {
  if (s.empty())
    return false;
  size_t i = 0;
  bool neg = false;
  if (s[0] == '-' || s[0] == '+') {
    neg = s[0] == '-';
    i = 1;
    if (s.size() == 1)
      return false;
  }
  int64_t r = 0;
  for (; i < s.size(); i++) {
    if (s[i] < '0' || s[i] > '9')
      return false;
    r = r * 10 + (s[i] - '0');
  }
  v = neg ? -r : r;
  return true;
}

int64_t to_int(const LineReader &lr, std::string_view s) {
  int64_t v;
  if (!parse_int(s, v))
    lr.error("expected an integer, got '" + std::string(s) + "'");
  return v;
}

double to_double(const LineReader &lr, std::string_view s) {
  std::string t(s);
  char *e = nullptr;
  double v = strtod(t.c_str(), &e);
  if (t.empty() || *e)
    lr.error("expected a number, got '" + t + "'");
  return v;
}

bool split_kv(std::string_view t, std::string_view &k, std::string_view &v) {
  size_t e = t.find('=');
  if (e == std::string_view::npos)
    return false;
  k = t.substr(0, e);
  v = t.substr(e + 1);
  return true;
}

std::vector<std::string_view> split(std::string_view s, char sep) {
  std::vector<std::string_view> r;
  size_t p = 0;
  while (true) {
    size_t e = s.find(sep, p);
    if (e == std::string_view::npos) {
      r.push_back(s.substr(p));
      return r;
    }
    r.push_back(s.substr(p, e - p));
    p = e + 1;
  }
}

std::string fmt_hex64(uint64_t v) {
  char b[17];
  snprintf(b, sizeof b, "%016llx", (unsigned long long)v);
  return b;
}

double peak_rss_mib() {
  struct rusage ru;
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_maxrss / 1024.0;
}

} // namespace qcv
