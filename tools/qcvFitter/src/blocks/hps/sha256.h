// SHA-256 (FIPS 180-4), for the shell image's provenance and key.
#pragma once
#include <string>
#include <string_view>

namespace qcv {
namespace hps {

std::string sha256_hex(std::string_view data);
// sha256 of a file's contents, "" if it cannot be read.
std::string sha256_file(const std::string &path);

} // namespace hps
} // namespace qcv
