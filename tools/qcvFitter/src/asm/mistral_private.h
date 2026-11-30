// Access to Mistral's private tables and configuration arrays (cram, pram,
// oram, the bmux/rmux tables), the way gates/G3/shellbits.cc reads them.
// Mistral keeps them private and qcvFitter does not change Mistral, so this
// header must be the FIRST include of a .cc file that needs them: it opens
// cyclonev.h with `private` defined as `public`; the include guard keeps
// later includes (device.h) from seeing it again. The class layout is the same.
#pragma once
#ifdef MISTRAL_CYCLONEV_H
#error "src/asm/mistral_private.h must be included before cyclonev.h / device.h"
#endif
#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include "mistral-analogsim.h"
#define private public
#include "cyclonev.h"
#undef private
