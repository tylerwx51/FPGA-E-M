// Small text helpers shared by every reader and writer: whole-file I/O, a
// line/token splitter, name escaping, number parsing, timing and memory.
#pragma once

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace qcv {

// Error with a file:line prefix where known. Readers throw it; commands catch
// it in main() and print it.
struct Error : std::runtime_error {
  using std::runtime_error::runtime_error;
};
[[noreturn]] void fail(const std::string &msg);
[[noreturn]] void fail_at(const std::string &file, size_t line, const std::string &msg);

// Read a whole file (throws Error). For very large inputs see MappedFile.
std::string read_file(const std::string &path);
void write_file(const std::string &path, const std::string &data);

// Read-only memory map of a file (falls back to reading it).
class MappedFile {
public:
  explicit MappedFile(const std::string &path);
  ~MappedFile();
  MappedFile(const MappedFile &) = delete;
  MappedFile &operator=(const MappedFile &) = delete;
  const char *data() const { return data_; }
  size_t size() const { return size_; }

private:
  const char *data_ = nullptr;
  size_t size_ = 0;
  bool mapped_ = false;
  std::string fallback_;
};

// Iterates the lines of a buffer and splits each into whitespace-separated
// tokens. Blank lines and lines whose first token starts with '#' are skipped.
class LineReader {
public:
  LineReader(std::string_view buf, std::string file) : buf_(buf), file_(std::move(file)) {}
  bool next();                       // false at end of input
  const std::vector<std::string_view> &tok() const { return tok_; }
  size_t line() const { return line_; }
  const std::string &file() const { return file_; }
  [[noreturn]] void error(const std::string &msg) const { fail_at(file_, line_, msg); }

private:
  std::string_view buf_;
  std::string file_;
  size_t pos_ = 0, line_ = 0;
  std::vector<std::string_view> tok_;
};

// Names in the text formats are single tokens: bytes <= 0x20, 0x7f and '%'
// are written as %XX, and a name that is exactly "-" is written "%2D"
// ("-" means "none" in the formats).
std::string escape_name(std::string_view s);
std::string unescape_name(std::string_view s);
void append_escaped(std::string &out, std::string_view s);

bool parse_int(std::string_view s, int64_t &v);
int64_t to_int(const LineReader &lr, std::string_view s);
double to_double(const LineReader &lr, std::string_view s);

// Splits "k=v" into k and v; false if there is no '='.
bool split_kv(std::string_view t, std::string_view &k, std::string_view &v);
std::vector<std::string_view> split(std::string_view s, char sep);

std::string fmt_hex64(uint64_t v);

// FNV-1a, 64 bit.
struct Hasher {
  uint64_t h = 0xcbf29ce484222325ull;
  void add(std::string_view s) {
    for (unsigned char c : s) {
      h ^= c;
      h *= 0x100000001b3ull;
    }
    add_byte(0xff); // separator
  }
  void add_byte(uint8_t c) {
    h ^= c;
    h *= 0x100000001b3ull;
  }
  void add_u64(uint64_t v) {
    for (int i = 0; i < 8; i++)
      add_byte(uint8_t(v >> (8 * i)));
  }
};

struct Timer {
  std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
  double secs() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }
};
// Peak resident set size of this process in MiB.
double peak_rss_mib();

} // namespace qcv
