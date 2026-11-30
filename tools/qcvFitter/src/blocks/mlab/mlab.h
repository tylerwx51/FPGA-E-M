// B2: MLAB memory. A LAB in memory mode (an MLAB tile whose 20 ALM halves
// are all in RAM mode) is up to 20 Yosys MISTRAL_MLAB cells (32 x 1, write
// on a clock edge, asynchronous read) that share one write port, plus
// optional read-data registers in the same ALMs. This file is the physical
// model (which pins and settings carry what), the codec between cells and the
// LAB's settings, the netlist and stage hooks, and the packing rule.
// Evidence and limits: docs/mlab.md.
//
// Net ids belong to the caller's netlist. For an input: NOPIN = unrouted
// (an unrouted ALM input reads logical 1), K0 / K1 = constants, else a net.
#pragma once
#include "asm/labcodec.h"
#include "device/device.h"

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {
struct Netlist;
struct LNetlist;
struct PackedAlm;
struct PackedNetlist;
struct PlaceFile;
struct UnfitStats;

namespace mlab {

constexpr int32_t NOPIN = -1, K0 = 0, K1 = 1;
constexpr int WORDS = 32, ABITS = 5;

// ---- physical model (docs/mlab.md section 2) ------------------------------------
// Write address bit i arrives on pin F1 of ALM waddr_alm[i] (LAB-wide).
extern const int waddr_alm[ABITS];   // {2, 3, 7, 6, 1}
// Read address bit i is ALM pin raddr_pin[i] of each ALM (both halves).
extern const int raddr_pin[ABITS];   // {A, B, C, D, F0}
// Write data: E0 (top half), E1 (bottom). Write enable: DATAIN.2 (the enable
// of clock line 0). Write clock: clock line 0, from CLKIN.0 or CLKIN.1.
// Read data: the half's comb output on FFx0 / FFx1 / FFx1L (xDFFk = nlut).
// Read register: top FF0 (FFT0) / bottom FF1 (FFB1, FFB1L), clock line 2.
// Write-data registers: top FF1 / bottom FF0 (clock line 0), not usable.
// Contents: the mask bit read for word w of half h (stored LUT_MASK order
// after lab::mlab_unpermute); the read value is the complement of the bit.
int content_bit(int half, int word);

// ---- the memory LAB ------------------------------------------------------------
struct Bit {                   // one ALM half = one MISTRAL_MLAB (32 x 1)
  bool used = false;
  int32_t wdata = NOPIN;       // A1DATA
  int32_t rdata = NOPIN;       // B1DATA (NOPIN: not used outside the ALM)
  uint32_t init = 0;           // contents: word w at bit w
  int32_t rreg = NOPIN;        // read register's Q (top FF0 / bottom FF1), NOPIN if none
};
struct MemLab {
  int32_t clk = NOPIN;         // write clock (and read register clock)
  int32_t we = NOPIN;          // write enable, active high; K1 = always
  int32_t waddr[ABITS] = {NOPIN, NOPIN, NOPIN, NOPIN, NOPIN};
  int32_t raddr[ALMS_PER_LAB][ABITS];
  Bit bit[ALMS_PER_LAB][2];
  MemLab();
  bool alm_used(int a) const { return bit[a][0].used || bit[a][1].used; }
  int bits_used() const;
};

// Settings of one LAB: (mux, midx) -> value. midx -1 = LAB-wide. Values:
// bmux_type_t (MT_MUX), number (MT_NUM), 0/1 (MT_BOOL), stored bits (MT_RAM).
using Settings = std::map<std::pair<int, int>, uint64_t>;
Settings read_settings(const CV &cv, pos_t pos, bool nondefault_only = true);
bool write_settings(CV &cv, pos_t pos, const Settings &s, std::string *err = nullptr);
std::string setting_text(const std::pair<int, int> &k, uint64_t v);

// A LAB whose settings put it in memory mode (all 20 halves RAM, RAM_DIS
// clear): the ones unfit gives to this package.
bool is_memory_lab(const CV &cv, pos_t pos);

// Settings of a memory LAB with the router's pins P (P.pin, P.out, P.din,
// P.cin). Checks that every pin carries what the model says. `extrapolated`
// lists features no Quartus bitstream showed (docs/mlab.md section 4).
bool encode(const MemLab &m, const lab::LabPins &P, Settings &out, std::string &err,
            std::vector<std::string> *extrapolated = nullptr);
// The memory LAB from its non-default settings and pins. `src(a, h, what)`
// gives the net of an ALM source (what 0 = comb read data, 1 = FF0, 2 = FF1).
// False (and why) unless encode() of the result gives exactly `actual`.
bool decode(const Settings &actual, const lab::LabPins &P, const std::function<int32_t(int, int, int)> &src,
            MemLab &m, std::string &why);
// Logical differences (empty when equal).
std::vector<std::string> compare(const MemLab &a, const MemLab &b);

// ---- netlist and .pack --------------------------------------------------------
// The memory LAB of ALMs placed in one MLAB (slot t.mlab/b.mlab cells and
// read registers in t.ff0/b.ff1). Folds constants: an address bit tied to 0
// on the write port and on every read port is left unrouted (it reads 1) and
// the contents move to match (word w to w ^ bit).
bool from_pack(const Netlist &nl, const std::vector<std::pair<int, const PackedAlm *>> &alms, MemLab &m,
               std::string &err);
// Cells of a MISTRAL_MLAB (INIT parameter only when non-zero, see
// qcv_mlab_sim.v) and its read register, into an unfit netlist.
void add_to_lnetlist(const MemLab &m, int alm, int half, const std::string &base, LNetlist &nl);

// How a cell pin reaches the LAB (for the router): ports of the MLAB tile at
// pos; `choice` = exactly one of them (CLK1: CLKIN.0 or CLKIN.1).
struct PinUse {
  std::string pin;
  int bit;
  bool output = false, choice = false;
  std::vector<pnode_t> ports;
};
std::vector<PinUse> pin_uses(pos_t pos, int alm, int half, bool read_reg);

// ---- stage hooks ----------------------------------------------------------------
// unfit: the memory LAB at pos as cells (netlist, .pack ALMs, `lab mlab`
// line, placement). P: nets on its pins; extra: any other port in use (must
// be empty). False (and why): the caller keeps it opaque.
bool unfit_lab(const CV &cv, pos_t pos, const lab::LabPins &P, const std::vector<std::pair<pnode_t, int32_t>> &extra,
               const std::function<int32_t(int, int, int)> &src, LNetlist &nl, PackedNetlist &pk, PlaceFile &pl,
               UnfitStats &st, std::string &why);
// unfit fallback: the LAB's pins as opaque-cell ports (inputs, outputs).
void pins_as_ports(pos_t pos, const lab::LabPins &P, std::vector<std::pair<pnode_t, int32_t>> &in,
                   std::vector<std::pair<pnode_t, int32_t>> &out);
// asm: if the ALMs placed in this LAB hold MLAB cells, encodes the LAB (and
// its memory-mode bit) and returns true; false = not a memory LAB.
bool asm_lab(CV &cv, const Netlist &nl, block_type_t bt, pos_t pos,
             const std::vector<std::pair<int, const PackedAlm *>> &alms,
             const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
             std::vector<std::string> &errors, std::vector<std::string> &warnings);

} // namespace mlab
} // namespace qcv
