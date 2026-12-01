// qcvFitter area passes for Yosys (work package A1, docs/area.md).
//
// Loaded by synth/flow.sh (`plugin -i`), built on demand by flow.sh with
// `yosys-config --build`. Every pass is an exact netlist rewrite: the
// synthesized netlist computes what it computed before, cycle for cycle, from
// power-up on wherever the RTL defines a power-up value (sections below say
// what each pass requires).
//
// Run inside synth_intel_alm's map_ffs step, after `techmap` and before
// `dfflegalize` (registers are Yosys fine-grained FF cells, init values still
// attached):
//   qcv_dsp_sclr      operand registers of multipliers: sync reset into D logic,
//                     so prepack can absorb the register into the DSP block
//   qcv_ff_truepol    sync-set registers whose output cannot absorb an inverter:
//                     set into D logic, so dfflegalize does not store them inverted
//   qcv_m10k_outreg   MISTRAL_M10K + the registers on its read data -> QCV_M10K
//                     with its output register (and clock enable)
// After LUT mapping:
//   qcv_arith_fold    LUTs that only feed adder operands -> the adder's own LUTs

#include "kernel/yosys.h"
#include "kernel/sigtools.h"
#include "kernel/ff.h"
#include "kernel/ffinit.h"

USING_YOSYS_NAMESPACE
PRIVATE_NAMESPACE_BEGIN

// Names that are not in Yosys's static id table: 0.71 interns names per design
// (design->twines()), so they are looked up in the design being processed.
static Design *qcv_design = nullptr;
#define QID(s) (qcv_design->twines().add(std::string_view("\\" #s)))

// Sinks of every bit of a module (sigmapped): cell input pins, and whether a
// module output port or a kept wire reads it.
struct SinkIndex {
	SigMap sigmap;
	dict<SigBit, std::vector<std::pair<Cell *, IdString>>> sinks;
	dict<SigBit, std::pair<Cell *, IdString>> driver;
	pool<SigBit> external;

	void build(Module *m)
	{
		sigmap.set(m);
		sinks.clear();
		driver.clear();
		external.clear();
		for (auto w : m->wires())
			if (w->port_output || w->get_bool_attribute(ID::keep))
				for (auto b : sigmap(SigSpec(w)))
					if (b.wire)
						external.insert(b);
		for (auto c : m->cells())
			for (auto &conn : c->connections()) {
				bool out = c->output(conn.first), in = c->input(conn.first);
				if (!out && !in) // unknown cell: both
					out = in = true;
				for (auto b : sigmap(conn.second)) {
					if (!b.wire)
						continue;
					if (in)
						sinks[b].push_back({c, conn.first});
					if (out)
						driver[b] = {c, conn.first};
				}
			}
	}
	const std::vector<std::pair<Cell *, IdString>> &of(SigBit b)
	{
		static const std::vector<std::pair<Cell *, IdString>> none;
		auto it = sinks.find(sigmap(b));
		return it == sinks.end() ? none : it->second;
	}
	bool ext(SigBit b) { return external.count(sigmap(b)) > 0; }
};

// Test-only mutations (tests/a1): QCV_A1_MUTATE=<kind> makes one pass wrong on
// purpose, so the tests can show that their check catches a wrong absorption.
bool mutate(const char *kind)
{
	const char *m = getenv("QCV_A1_MUTATE");
	if (!m || strcmp(m, kind))
		return false;
	log_warning("QCV_A1_MUTATE=%s: this netlist is deliberately wrong (test only)\n", kind);
	return true;
}

bool is_mul(Cell *c)
{
	return c->type.in(QID(MISTRAL_MUL18X18), QID(MISTRAL_MUL27X27), QID(MISTRAL_MUL9X9));
}
bool is_ff(Cell *c) { return RTLIL::builtin_ff_cell_types().count(c->type) > 0; }

// ---------------------------------------------------------------------------
struct QcvDspSclrPass : public Pass {
	QcvDspSclrPass() : Pass("qcv_dsp_sclr", "qcvFitter: sync resets of multiplier operand registers into logic") {}
	void help() override
	{
		log("\n");
		log("    qcv_dsp_sclr [selection]\n");
		log("\n");
		log("For every operand (A or B) of a MISTRAL_MUL* cell whose every non-constant bit\n");
		log("comes straight from a register that feeds nothing but multiplier operands, all\n");
		log("on one clock and one enable, without asynchronous controls: the registers'\n");
		log("synchronous resets become logic in front of D (FfData::unmap_srst, exact).\n");
		log("A DSP input register has no synchronous clear; without it prepack can absorb\n");
		log("the register into the block (docs/dsp.md section 5). Run on fine-grained FFs\n");
		log("before dfflegalize. Power-up values are unchanged.\n");
		log("\n");
	}
	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing QCV_DSP_SCLR pass.\n");
		extra_args(args, 1, design);
		qcv_design = design;
		int ops = 0, regs = 0, refused = 0, nolut = 0;
		for (auto m : design->selected_modules()) {
			SinkIndex ix;
			ix.build(m);
			FfInitVals initvals(&ix.sigmap, m);
			pool<Cell *> todo;
			for (auto c : m->selected_cells()) {
				if (!is_mul(c))
					continue;
				for (auto port : {ID::A, ID::B}) {
					if (!c->hasPort(port))
						continue;
					pool<Cell *> ffs;
					bool ok = true, any_srst = false;
					SigSpec clk, ce;
					bool have = false, pol_ce = true;
					const bool any_d = getenv("QCV_DSPSCLR_ANY_D") != nullptr; // measurements: also D not from logic
					for (auto b : ix.sigmap(c->getPort(port))) {
						if (!b.wire)
							continue;
						auto it = ix.driver.find(b);
						if (it == ix.driver.end() || !is_ff(it->second.first)) {
							ok = false;
							break;
						}
						ffs.insert(it->second.first);
					}
					for (auto f : ffs) {
						if (!ok)
							break;
						FfData ff(&initvals, f);
						if (!ff.has_clk || ff.has_arst || ff.has_sr || ff.has_aload || ff.has_gclk) {
							ok = false;
							break;
						}
						SigSpec fce = ff.has_ce ? ix.sigmap(ff.sig_ce) : SigSpec(State::S1);
						bool fpol = ff.has_ce ? ff.pol_ce : true;
						if (!have) {
							clk = ix.sigmap(ff.sig_clk), ce = fce, pol_ce = fpol, have = true;
						} else if (ix.sigmap(ff.sig_clk) != clk || fce != ce || fpol != pol_ce) {
							ok = false;
							break;
						}
						// every reader of Q is a multiplier operand pin
						for (auto q : ff.sig_q) {
							if (ix.ext(q)) {
								ok = false;
								break;
							}
							for (auto &s : ix.of(q))
								if (!is_mul(s.first) || !s.second.in(ID::A, ID::B))
									ok = false;
						}
						any_srst |= ff.has_srst;
						// The clear must merge into logic that is there anyway: D from a gate
						// (ABC packs the AND into its LUT). From a RAM, a register or a port
						// it would be a new LUT per bit, which costs more ALM space than the
						// register it frees (docs/area.md, measured on fdtd2d).
						if (ff.has_srst && !any_d)
							for (auto d : ix.sigmap(ff.sig_d)) {
								auto it = ix.driver.find(d);
								bool gate = it != ix.driver.end() && it->second.first->type.begins_with("$_") &&
									    !is_ff(it->second.first);
								if (!gate && d.wire) {
									ok = false;
									nolut++;
									break;
								}
							}
					}
					if (!ok) {
						refused++;
						continue;
					}
					if (any_srst) {
						ops++;
						for (auto f : ffs)
							todo.insert(f);
					}
				}
			}
			for (auto f : todo) {
				FfData ff(&initvals, f);
				if (!ff.has_srst)
					continue;
				if (mutate("dsp-sclr")) { // wrong: the clear is dropped
					ff.has_srst = false;
					ff.emit();
					regs++;
					continue;
				}
				ff.unmap_srst();
				ff.emit();
				regs++;
			}
		}
		log("qcv_dsp_sclr: %d operands, %d registers rewritten; %d operands not eligible (%d: D not from logic)\n", ops, regs, refused, nolut);
	}
} QcvDspSclrPass;

// ---------------------------------------------------------------------------
// A sink that takes an inverted input for free: a gate (ABC folds it into the
// LUT) or an adder input (prepack folds it into the adder's LUT).
bool absorbs_inversion(Cell *c, IdString port)
{
	if (is_ff(c))
		return false;
	std::string t = c->type.str();
	if (t.size() > 2 && t[0] == '$' && t[1] == '_')
		return true;
	if (c->type == QID(MISTRAL_ALUT_ARITH) && port.in(ID::A, ID::B, ID::C, QID(D0), QID(D1)))
		return true;
	return false;
}

struct QcvFfTruepolPass : public Pass {
	QcvFfTruepolPass() : Pass("qcv_ff_truepol", "qcvFitter: keep sync-set registers in true polarity where it saves an inverter") {}
	void help() override
	{
		log("\n");
		log("    qcv_ff_truepol [selection]\n");
		log("\n");
		log("dfflegalize for synth_intel_alm allows a synchronous reset to 0 only; a\n");
		log("register reset to 1 is stored inverted, with an inverter after it. Where any\n");
		log("reader of such a register cannot absorb that inverter (a register's D, a RAM or\n");
		log("multiplier input, a module port), the inverter costs a LUT. For those bits the\n");
		log("synchronous reset becomes logic in front of D (FfData::unmap_srst, exact; the\n");
		log("register keeps its init value, so its power-up value is unchanged).\n");
		log("\n");
	}
	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing QCV_FF_TRUEPOL pass.\n");
		extra_args(args, 1, design);
		qcv_design = design;
		int regs = 0;
		for (auto m : design->selected_modules()) {
			SinkIndex ix;
			ix.build(m);
			FfInitVals initvals(&ix.sigmap, m);
			std::vector<Cell *> todo;
			for (auto c : m->selected_cells()) {
				if (!is_ff(c))
					continue;
				FfData ff(&initvals, c);
				if (!ff.has_srst || ff.has_arst || ff.has_sr || ff.has_aload)
					continue;
				bool set1 = false;
				for (auto s : ff.val_srst)
					set1 |= s == State::S1;
				if (!set1)
					continue;
				bool need = false;
				for (auto q : ff.sig_q) {
					if (ix.ext(q))
						need = true;
					for (auto &s : ix.of(q))
						if (!absorbs_inversion(s.first, s.second))
							need = true;
				}
				if (need)
					todo.push_back(c);
			}
			for (auto c : todo) {
				FfData ff(&initvals, c);
				if (mutate("truepol")) // wrong: the set becomes a clear
					ff.val_srst = Const(State::S0, GetSize(ff.val_srst));
				ff.unmap_srst();
				ff.emit();
				regs++;
			}
		}
		log("qcv_ff_truepol: %d registers rewritten\n", regs);
	}
} QcvFfTruepolPass;

// ---------------------------------------------------------------------------
int m10k_abits(int dbits)
{
	switch (dbits) {
	case 2: return 12;
	case 5: return 11;
	case 10: return 10;
	case 20: return 9;
	case 40: return 8;
	}
	return -1;
}

struct QcvM10kOutregPass : public Pass {
	QcvM10kOutregPass() : Pass("qcv_m10k_outreg", "qcvFitter: registers on M10K read data into the block's output register") {}
	void help() override
	{
		log("\n");
		log("    qcv_m10k_outreg [selection]\n");
		log("\n");
		log("A MISTRAL_M10K whose every read data bit feeds exactly one register (or\n");
		log("nothing) becomes a QCV_M10K with OUTREG 1, the registers removed, when:\n");
		log("  - the registers are on the block's clock (rising edge), without resets,\n");
		log("    loads or init values, all with one enable e;\n");
		log("  - e is constant 1 (no CE), or e is the block's read enable (B1EN) and its\n");
		log("    write enable (block writes exactly when e): then CE = e gates the\n");
		log("    write, the read and the output register together, which is what the\n");
		log("    three did separately;\n");
		log("  - the encoder has the configuration (docs/m10k.md 4.3): SDP below 40 bits\n");
		log("    with or without CE, SDP 40 bits without CE, ROM without CE and read enable.\n");
		log("Read-during-write is unchanged (the output register follows the read latch).\n");
		log("The block's output register powers up as an ALM register does in the model\n");
		log("(0); on silicon it is not known, so registers with an init value are left alone.\n");
		log("\n");
	}
	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing QCV_M10K_OUTREG pass.\n");
		extra_args(args, 1, design);
		qcv_design = design;
		int blocks = 0, regs = 0, withce = 0;
		dict<std::string, int> why;
		for (auto m : design->selected_modules()) {
			SinkIndex ix;
			ix.build(m);
			FfInitVals initvals(&ix.sigmap, m);
			std::vector<Cell *> rams;
			for (auto c : m->selected_cells())
				if (c->type == QID(MISTRAL_M10K))
					rams.push_back(c);
			for (auto c : rams) {
				int dbits = c->getParam(QID(CFG_DBITS)).as_int();
				int abits = c->getParam(QID(CFG_ABITS)).as_int();
				auto refuse = [&](const char *r) { why[r]++; };
				if (m10k_abits(dbits) != abits) {
					refuse("width");
					continue;
				}
				SigSpec rd = c->getPort(QID(B1DATA));
				std::vector<Cell *> ffs(rd.size(), nullptr);
				bool ok = true, have = false;
				SigBit e;
				for (int i = 0; i < rd.size() && ok; i++) {
					SigBit b = ix.sigmap(rd[i]);
					if (ix.ext(b)) {
						ok = false;
						refuse("read data leaves the module");
						break;
					}
					auto &s = ix.of(b);
					if (s.empty())
						continue;
					if (s.size() != 1 || !is_ff(s[0].first) || s[0].second != ID::D) {
						ok = false;
						refuse("read data not only into one register");
						break;
					}
					Cell *f = s[0].first;
					FfData ff(&initvals, f);
					if (!ff.has_clk || !ff.pol_clk || ff.has_srst || ff.has_arst || ff.has_sr || ff.has_aload ||
					    ff.has_gclk || ff.width != 1) {
						ok = false;
						refuse("register with reset, load or other clock form");
						break;
					}
					if (ix.sigmap(ff.sig_clk) != ix.sigmap(c->getPort(QID(CLK1)))) {
						ok = false;
						refuse("register on another clock");
						break;
					}
					if (ff.val_init[0] != State::Sx) {
						ok = false;
						refuse("register with an init value");
						break;
					}
					if (ff.has_ce && !ff.pol_ce) {
						ok = false;
						refuse("active-low register enable");
						break;
					}
					SigBit fe = ff.has_ce ? ix.sigmap(ff.sig_ce[0]) : SigBit(State::S1);
					if (have && fe != e) {
						ok = false;
						refuse("registers on different enables");
						break;
					}
					e = fe, have = true;
					ffs[i] = f;
				}
				if (!ok)
					continue;
				if (!have) {
					refuse("no register on the read data");
					continue;
				}
				// Write enable: MISTRAL_M10K writes when A1EN is low below 40 bits, high at 40.
				SigBit we_pin = ix.sigmap(c->getPort(QID(A1EN))[0]);
				bool rom = dbits < 40 ? we_pin == State::S1 : we_pin == State::S0;
				SigBit we = we_pin; // the net that is high when the block writes, if one exists
				bool we_inv = dbits < 40;
				if (!rom && dbits < 40) {
					auto it = ix.driver.find(we_pin);
					if (it != ix.driver.end() && it->second.first->type == ID($_NOT_)) {
						we = ix.sigmap(it->second.first->getPort(ID::A)[0]);
						we_inv = false;
					}
				}
				SigBit re = ix.sigmap(c->getPort(QID(B1EN))[0]);
				bool ce = e != State::S1;
				if (ce) {
					if (rom || dbits == 40) {
						refuse("CE with a ROM or at 40 bits (no encoder row)");
						continue;
					}
					if (re != e) {
						refuse("register enable is not the read enable");
						continue;
					}
					if (we_inv || we != e) {
						refuse("register enable is not the write enable");
						continue;
					}
				} else if (rom && re != State::S1) {
					refuse("ROM with a read enable (no encoder row)");
					continue;
				}
				// Build the QCV_M10K.
				IdString name = c->name;
				Const init = c->getParam(ID::INIT);
				SigSpec q(State::Sx, rd.size());
				for (int i = 0; i < rd.size(); i++)
					q[i] = ffs[i] ? SigBit(ffs[i]->getPort(ID::Q)[0]) : SigBit(m->addWire(NEW_ID));
				SigSpec waddr = c->getPort(QID(A1ADDR)), wdata = c->getPort(QID(A1DATA));
				SigSpec raddr = c->getPort(QID(B1ADDR)), clk = c->getPort(QID(CLK1));
				dict<IdString, Const> attrs = c->attributes;
				for (auto f : ffs)
					if (f)
						m->remove(f);
				m->remove(c);
				Cell *n = m->addCell(name, QID(QCV_M10K));
				n->attributes = attrs;
				n->attributes[QID(qcv_outreg)] = Const(1);
				n->setParam(QID(MODE), Const("SDP"));
				n->setParam(QID(DBITS), Const(dbits));
				n->setParam(QID(ABITS), Const(abits));
				n->setParam(QID(OUTREG), Const(1));
				n->setParam(QID(RDCLK), Const(0));
				n->setParam(QID(RDW), Const("OLD"));
				n->setParam(QID(WE_INV), Const(we_inv ? 1 : 0));
				n->setParam(QID(CE_INV), Const(0));
				Const ini = init;
				ini.resize((1 << abits) * dbits, State::S0);
				n->setParam(ID::INIT, ini);
				n->setPort(QID(CLK0), clk);
				n->setPort(QID(CLK1), State::S1);
				n->setPort(QID(CE), ce && !mutate("outreg-ce") ? SigSpec(e) : SigSpec(State::S1)); // mutant: enable lost
				n->setPort(QID(A_ADDR), waddr);
				n->setPort(QID(A_DATA), wdata);
				n->setPort(QID(A_WE), rom ? SigSpec(dbits < 40 ? State::S1 : State::S0) : SigSpec(we));
				if (rom)
					n->setParam(QID(WE_INV), Const(dbits < 40 ? 1 : 0));
				n->setPort(QID(A_RE), State::S1);
				n->setPort(QID(A_RDATA), m->addWire(NEW_ID, dbits));
				n->setPort(QID(B_ADDR), raddr);
				n->setPort(QID(B_DATA), q);
				n->setPort(QID(B_RE), re);
				n->setPort(QID(B_WE), State::S0);
				n->setPort(QID(B_WDATA), SigSpec(State::S0, dbits));
				blocks++;
				withce += ce;
				for (auto f : ffs)
					regs += f != nullptr;
			}
		}
		log("qcv_m10k_outreg: %d blocks (%d with CE), %d registers into output registers\n", blocks, withce, regs);
		for (auto &w : why)
			log("  not converted: %d x %s\n", w.second, w.first.c_str());
	}
} QcvM10kOutregPass;


// ---------------------------------------------------------------------------
// qcv_arith_fold: a function of at most 6 inputs as a truth table.
struct Fn {
	std::vector<SigBit> vars; // var i is bit i of the table index
	uint64_t tt = 0;
	bool bit(uint64_t idx) const { return (tt >> idx) & 1; }
};
uint64_t full_mask(int n) { return n >= 6 ? ~uint64_t(0) : ((uint64_t(1) << (1 << n)) - 1); }

// Removes constant and repeated variables and those the function ignores.
Fn reduce(const Fn &f)
{
	Fn r;
	int n = f.vars.size();
	// map each old var to a new index, a constant, or another var
	std::vector<int> map(n, -1);
	std::vector<int> cval(n, -1);
	for (int i = 0; i < n; i++) {
		SigBit b = f.vars[i];
		if (!b.wire) {
			cval[i] = b == State::S1 ? 1 : 0; // x/z read as 0 (never seen here)
			continue;
		}
		for (int j = 0; j < i; j++)
			if (f.vars[j] == b && cval[j] < 0) {
				map[i] = map[j];
				break;
			}
		if (map[i] < 0) {
			map[i] = r.vars.size();
			r.vars.push_back(b);
		}
	}
	int m = r.vars.size();
	uint64_t tt = 0;
	for (uint64_t k = 0; k < (uint64_t(1) << m); k++) {
		uint64_t idx = 0;
		for (int i = 0; i < n; i++) {
			int v = cval[i] >= 0 ? cval[i] : int((k >> map[i]) & 1);
			idx |= uint64_t(v) << i;
		}
		if (f.bit(idx))
			tt |= uint64_t(1) << k;
	}
	r.tt = tt;
	// drop variables the function does not depend on
	for (int i = int(r.vars.size()) - 1; i >= 0; i--) {
		int mm = r.vars.size();
		bool dep = false;
		for (uint64_t k = 0; k < (uint64_t(1) << mm) && !dep; k++)
			if (!((k >> i) & 1) && ((r.tt >> k) & 1) != ((r.tt >> (k | (uint64_t(1) << i))) & 1))
				dep = true;
		if (dep)
			continue;
		uint64_t t2 = 0;
		for (uint64_t k = 0; k < (uint64_t(1) << (mm - 1)); k++) {
			uint64_t lo = k & ((uint64_t(1) << i) - 1), hi = (k >> i) << (i + 1);
			if ((r.tt >> (lo | hi)) & 1)
				t2 |= uint64_t(1) << k;
		}
		r.tt = t2;
		r.vars.erase(r.vars.begin() + i);
	}
	return r;
}

// f with variable y replaced by g; empty optional if more than 6 variables.
bool compose(const Fn &f, SigBit y, const Fn &g, Fn &out)
{
	Fn c;
	for (auto v : f.vars)
		if (v != y && std::find(c.vars.begin(), c.vars.end(), v) == c.vars.end())
			c.vars.push_back(v);
	for (auto v : g.vars)
		if (std::find(c.vars.begin(), c.vars.end(), v) == c.vars.end())
			c.vars.push_back(v);
	if (c.vars.size() > 6)
		return false;
	int n = c.vars.size();
	for (uint64_t k = 0; k < (uint64_t(1) << n); k++) {
		auto val = [&](SigBit b) {
			for (int i = 0; i < n; i++)
				if (c.vars[i] == b)
					return int((k >> i) & 1);
			log_abort();
		};
		uint64_t gi = 0;
		for (int i = 0; i < int(g.vars.size()); i++)
			gi |= uint64_t(val(g.vars[i])) << i;
		int yv = g.bit(gi);
		uint64_t fi = 0;
		for (int i = 0; i < int(f.vars.size()); i++)
			fi |= uint64_t(f.vars[i] == y ? yv : val(f.vars[i])) << i;
		if (f.bit(fi))
			c.tt |= uint64_t(1) << k;
	}
	out = reduce(c);
	return true;
}

bool is_lut(Cell *c)
{
	return c->type.in(QID(MISTRAL_ALUT2), QID(MISTRAL_ALUT3), QID(MISTRAL_ALUT4), QID(MISTRAL_ALUT5),
			  QID(MISTRAL_ALUT6), QID(MISTRAL_NOT));
}
Fn lut_fn(Cell *c, SigMap &sm)
{
	Fn f;
	if (c->type == QID(MISTRAL_NOT)) {
		f.vars = {sm(c->getPort(ID::A)[0])};
		f.tt = 0b01;
		return reduce(f);
	}
	static const IdString pins[6] = {ID::A, ID::B, ID::C, ID::D, ID::E, ID::F};
	int n = 0;
	while (n < 6 && c->hasPort(pins[n]))
		n++;
	for (int i = 0; i < n; i++)
		f.vars.push_back(sm(c->getPort(pins[i])[0]));
	f.tt = c->getParam(ID::LUT).as_int(false) & full_mask(n);
	if (n == 6) {
		Const p = c->getParam(ID::LUT);
		uint64_t t = 0;
		for (int i = 0; i < 64 && i < GetSize(p); i++)
			if (p[i] == State::S1)
				t |= uint64_t(1) << i;
		f.tt = t;
	}
	return reduce(f);
}

// An adder bit: LUT0 over (A, B, C, D0), LUT1 over (A, B, C, D1).
struct ArithFns {
	Fn f0, f1;
};
ArithFns arith_fns(Cell *c, SigMap &sm)
{
	ArithFns r;
	SigBit a = sm(c->getPort(ID::A)[0]), b = sm(c->getPort(ID::B)[0]), cc = sm(c->getPort(ID::C)[0]);
	r.f0.vars = {a, b, cc, sm(c->getPort(QID(D0))[0])};
	r.f1.vars = {a, b, cc, sm(c->getPort(QID(D1))[0])};
	Const l0 = c->getParam(QID(LUT0)), l1 = c->getParam(QID(LUT1));
	for (int i = 0; i < 16; i++) {
		if (i < GetSize(l0) && l0[i] == State::S1)
			r.f0.tt |= uint64_t(1) << i;
		if (i < GetSize(l1) && l1[i] == State::S1)
			r.f1.tt |= uint64_t(1) << i;
	}
	r.f0 = reduce(r.f0);
	r.f1 = reduce(r.f1);
	return r;
}

// Pins for one adder cell: shared nets on A B C, LUT0-only on D0 (or a free
// shared pin), LUT1-only on D1. Fills pin nets (unused: constant 1).
bool cell_pins(const ArithFns &x, SigBit pins[5])
{
	pool<SigBit> s0(x.f0.vars.begin(), x.f0.vars.end()), s1(x.f1.vars.begin(), x.f1.vars.end());
	if (s0.size() > 4 || s1.size() > 4)
		return false;
	std::vector<SigBit> sh, o0, o1;
	for (auto v : x.f0.vars)
		(s1.count(v) ? sh : o0).push_back(v);
	for (auto v : x.f1.vars)
		if (!s0.count(v))
			o1.push_back(v);
	// D0 takes one LUT0-only net, D1 one LUT1-only net, A B C the rest
	std::vector<SigBit> abc = sh;
	SigBit d0 = State::S1, d1 = State::S1;
	if (!o0.empty())
		d0 = o0.back(), o0.pop_back();
	if (!o1.empty())
		d1 = o1.back(), o1.pop_back();
	for (auto v : o0)
		abc.push_back(v);
	for (auto v : o1)
		abc.push_back(v);
	if (abc.size() > 3)
		return false;
	for (int i = 0; i < 3; i++)
		pins[i] = i < int(abc.size()) ? abc[i] : SigBit(State::S1);
	pins[3] = d0, pins[4] = d1;
	return true;
}

// Two adder bits in one ALM (docs/alm.md 2.4): A and B are shared by both
// halves; each half has P (read by both its LUTs), E (LUT0) and F (LUT1).
// Conservative: mode E only (LUT0's fourth input is its own E).
bool half_fits(const pool<SigBit> &l0, const pool<SigBit> &l1, const pool<SigBit> &ab)
{
	std::vector<SigBit> r0, r1;
	for (auto v : l0)
		if (!ab.count(v))
			r0.push_back(v);
	for (auto v : l1)
		if (!ab.count(v))
			r1.push_back(v);
	pool<SigBit> cand(r0.begin(), r0.end());
	for (auto v : r1)
		cand.insert(v);
	std::vector<SigBit> choices(cand.begin(), cand.end());
	choices.push_back(SigBit()); // P unused
	for (auto p : choices) {
		int n0 = 0, n1 = 0;
		for (auto v : r0)
			n0 += v != p;
		for (auto v : r1)
			n1 += v != p;
		if (n0 <= 1 && n1 <= 1)
			return true;
	}
	return false;
}
bool pair_fits(const ArithFns &t, const ArithFns *b)
{
	pool<SigBit> t0(t.f0.vars.begin(), t.f0.vars.end()), t1(t.f1.vars.begin(), t.f1.vars.end());
	pool<SigBit> b0, b1;
	if (b) {
		b0 = pool<SigBit>(b->f0.vars.begin(), b->f0.vars.end());
		b1 = pool<SigBit>(b->f1.vars.begin(), b->f1.vars.end());
	}
	pool<SigBit> all = t0;
	for (auto &s : {t1, b0, b1})
		for (auto v : s)
			all.insert(v);
	std::vector<SigBit> nets(all.begin(), all.end());
	nets.push_back(SigBit());
	for (size_t i = 0; i < nets.size(); i++)
		for (size_t j = i; j < nets.size(); j++) {
			pool<SigBit> ab;
			if (nets[i].wire)
				ab.insert(nets[i]);
			if (nets[j].wire)
				ab.insert(nets[j]);
			if (half_fits(t0, t1, ab) && half_fits(b0, b1, ab))
				return true;
		}
	return false;
}

uint64_t table_on(const Fn &f, const SigBit pins[4])
{
	// 16-bit mask over pins (A, B, C, D): bit k = f at pin values k
	uint64_t m = 0;
	for (int k = 0; k < 16; k++) {
		uint64_t idx = 0;
		bool ok = true;
		for (int i = 0; i < int(f.vars.size()); i++) {
			int pi = -1;
			for (int j = 0; j < 4; j++)
				if (pins[j] == f.vars[i])
					pi = j;
			if (pi < 0) {
				ok = false;
				break;
			}
			idx |= uint64_t((k >> pi) & 1) << i;
		}
		log_assert(ok);
		if (f.bit(idx))
			m |= uint64_t(1) << k;
	}
	return m;
}


// Proof of one rewrite: the cell as written (ports and masks read back) equals
// the old cell with y replaced by g, for every value of every input (at most 6).
void check_fold(Cell *u, const ArithFns &before, SigBit y, const Fn &g, SigMap &sm)
{
	ArithFns after = arith_fns(u, sm);
	std::vector<SigBit> vars;
	auto add = [&](const Fn &f) {
		for (auto v : f.vars)
			if (v != y && std::find(vars.begin(), vars.end(), v) == vars.end())
				vars.push_back(v);
	};
	add(before.f0), add(before.f1), add(g), add(after.f0), add(after.f1);
	if (vars.size() > 12)
		log_error("qcv_arith_fold: %s: too many inputs to check\n", qcv_design->twines().str(u->name).c_str());
	auto eval = [&](const Fn &f, uint64_t k, int yv) {
		uint64_t idx = 0;
		for (int i = 0; i < int(f.vars.size()); i++) {
			int v;
			if (f.vars[i] == y)
				v = yv;
			else {
				auto it = std::find(vars.begin(), vars.end(), f.vars[i]);
				log_assert(it != vars.end());
				v = (k >> (it - vars.begin())) & 1;
			}
			idx |= uint64_t(v) << i;
		}
		return f.bit(idx);
	};
	for (uint64_t k = 0; k < (uint64_t(1) << vars.size()); k++) {
		int yv = eval(g, k, 0);
		if (eval(before.f0, k, yv) != eval(after.f0, k, 0) || eval(before.f1, k, yv) != eval(after.f1, k, 0))
			log_error("qcv_arith_fold: %s: rewritten adder differs from the original\n", qcv_design->twines().str(u->name).c_str());
	}
}

struct QcvArithFoldPass : public Pass {
	QcvArithFoldPass() : Pass("qcv_arith_fold", "qcvFitter: LUTs feeding only adder operands into the adders' LUTs") {}
	void help() override
	{
		log("\n");
		log("    qcv_arith_fold [selection]\n");
		log("\n");
		log("Run after LUT mapping. A MISTRAL_ALUT_ARITH computes LUT0(A,B,C,D0) +\n");
		log("!LUT1(A,B,C,D1) + CI; Yosys's map uses LUT0 = A and LUT1 = B (or !B), so\n");
		log("three of its five inputs are constants. A LUT (or NOT) whose output feeds\n");
		log("nothing but adder inputs is composed into each of those adders' LUT0/LUT1\n");
		log("and removed, when every adder still fits its cell (LUT0, LUT1 at most 4\n");
		log("inputs, at most 5 in all, 3 shared) and the ALM that holds it with its\n");
		log("chain neighbour (docs/alm.md 2.4: A and B shared by the two halves; each half\n");
		log("has P for both LUTs, E for LUT0, F for LUT1). Exact: each adder computes the\n");
		log("same sum and carry for every input.\n");
		log("\n");
	}
	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing QCV_ARITH_FOLD pass.\n");
		extra_args(args, 1, design);
		qcv_design = design;
		int folded = 0, sinks_total = 0;
		for (auto m : design->selected_modules()) {
			for (int round = 0; round < 4; round++) {
				SinkIndex ix;
				ix.build(m);
				// chain partner of each adder bit: pairs (0,1), (2,3), ... from the head
				dict<Cell *, Cell *> partner;
				dict<SigBit, Cell *> by_ci;
				std::vector<Cell *> ariths;
				for (auto c : m->cells())
					if (c->type == QID(MISTRAL_ALUT_ARITH)) {
						ariths.push_back(c);
						by_ci[ix.sigmap(c->getPort(QID(CI))[0])] = c;
					}
				pool<Cell *> has_pred;
				for (auto c : ariths) {
					auto it = by_ci.find(ix.sigmap(c->getPort(QID(CO))[0]));
					if (it != by_ci.end())
						has_pred.insert(it->second);
				}
				for (auto c : ariths) {
					if (has_pred.count(c))
						continue;
					int pos = 0;
					Cell *prev = nullptr;
					for (Cell *x = c; x;) {
						if (pos & 1) {
							partner[x] = prev;
							partner[prev] = x;
						}
						prev = x, pos++;
						auto it = by_ci.find(ix.sigmap(x->getPort(QID(CO))[0]));
						x = it == by_ci.end() ? nullptr : it->second;
					}
				}
				dict<Cell *, ArithFns> fns;
				for (auto c : ariths)
					fns[c] = arith_fns(c, ix.sigmap);
				std::vector<Cell *> luts;
				for (auto c : m->selected_cells())
					if (is_lut(c))
						luts.push_back(c);
				std::sort(luts.begin(), luts.end(), [](Cell *a, Cell *b) { return a->name.str() < b->name.str(); });
				int n_round = 0;
				pool<Cell *> dead;
				for (auto l : luts) {
					SigBit y = ix.sigmap(l->getPort(ID::Q)[0]);
					if (ix.ext(y))
						continue;
					auto &s = ix.of(y);
					if (s.empty())
						continue;
					pool<Cell *> users;
					bool ok = true;
					for (auto &p : s) {
						if (p.first->type != QID(MISTRAL_ALUT_ARITH) || p.second.in(QID(CI)) || dead.count(p.first)) {
							ok = false;
							break;
						}
						users.insert(p.first);
					}
					if (!ok)
						continue;
					Fn g = lut_fn(l, ix.sigmap);
					// the LUT's own output must not be one of its inputs (never in a mapped netlist)
					dict<Cell *, ArithFns> next;
					for (auto u : users) {
						ArithFns x = fns.at(u), nx;
						if (!compose(x.f0, y, g, nx.f0) || !compose(x.f1, y, g, nx.f1)) {
							ok = false;
							break;
						}
						SigBit pins[5];
						if (!cell_pins(nx, pins)) {
							ok = false;
							break;
						}
						next[u] = nx;
					}
					if (!ok)
						continue;
					for (auto &n : next) {
						Cell *p = partner.count(n.first) ? partner.at(n.first) : nullptr;
						const ArithFns *pf = nullptr;
						ArithFns ptmp;
						if (p) {
							ptmp = next.count(p) ? next.at(p) : fns.at(p);
							pf = &ptmp;
						}
						if (!pair_fits(n.second, pf)) {
							ok = false;
							break;
						}
					}
					if (!ok)
						continue;
					// commit
					for (auto &n : next) {
						Cell *u = n.first;
						ArithFns before = fns.at(u);
						SigBit pins[5];
						cell_pins(n.second, pins);
						SigBit p0[4] = {pins[0], pins[1], pins[2], pins[3]};
						SigBit p1[4] = {pins[0], pins[1], pins[2], pins[4]};
						u->setPort(ID::A, pins[0]);
						u->setPort(ID::B, pins[1]);
						u->setPort(ID::C, pins[2]);
						u->setPort(QID(D0), pins[3]);
						u->setPort(QID(D1), pins[4]);
						u->setParam(QID(LUT0), Const(table_on(n.second.f0, p0), 16));
						u->setParam(QID(LUT1), Const(table_on(n.second.f1, p1), 16));
						fns[u] = n.second;
						check_fold(u, before, y, g, ix.sigmap);
						if (!folded && !sinks_total && mutate("fold")) // wrong: LUT0 complemented
							u->setParam(QID(LUT0), Const(~table_on(n.second.f0, p0) & 0xffff, 16));
						sinks_total++;
					}
					dead.insert(l);
					n_round++;
				}
				for (auto l : dead)
					m->remove(l);
				folded += n_round;
				if (!n_round)
					break;
			}
		}
		log("qcv_arith_fold: %d LUTs folded into %d adder bits\n", folded, sinks_total);
	}
} QcvArithFoldPass;


// ---------------------------------------------------------------------------
struct QcvSumtreePass : public Pass {
	QcvSumtreePass() : Pass("qcv_sumtree", "qcvFitter: mark sums of many variable operands for binary adders") {}
	void help() override
	{
		log("\n");
		log("    qcv_sumtree [-min N] [selection]\n");
		log("\n");
		log("Run before alumacc. A tree of $add/$sub cells (each intermediate result read\n");
		log("only by the next adder, as alumacc merges them) with at least N (default 3)\n");
		log("non-constant leaf operands gets the attribute qcv_binadd on every cell. The\n");
		log("flow maps those cells to one $alu each (synth/addalu.v: a carry chain per\n");
		log("adder, the RTL's tree shape) instead of letting alumacc build a carry-save\n");
		log("tree, whose 3:2 layers cost two LUTs per bit. Sums with constant terms (an\n");
		log("address minus an offset) keep the carry-save form: one chain, not several in\n");
		log("series. Only marks cells; the function is unchanged.\n");
		log("\n");
	}
	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing QCV_SUMTREE pass.\n");
		int min_ops = 3;
		size_t argidx;
		for (argidx = 1; argidx < args.size(); argidx++) {
			if (args[argidx] == "-min" && argidx + 1 < args.size()) {
				min_ops = atoi(args[++argidx].c_str());
				continue;
			}
			break;
		}
		extra_args(args, argidx, design);
		qcv_design = design;
		int trees = 0, cells = 0;
		for (auto m : design->selected_modules()) {
			SinkIndex ix;
			ix.build(m);
			std::vector<Cell *> adds;
			for (auto c : m->selected_cells())
				if (c->type.in(ID($add), ID($sub)))
					adds.push_back(c);
			pool<Cell *> addset(adds.begin(), adds.end());
			// parent: the one adder that reads all of this adder's output
			dict<Cell *, Cell *> parent;
			for (auto c : adds) {
				Cell *p = nullptr;
				bool one = true;
				SigSpec y = ix.sigmap(c->getPort(ID::Y));
				for (auto b : y) {
					if (!b.wire)
						continue;
					if (ix.ext(b)) {
						one = false;
						break;
					}
					for (auto &s : ix.of(b)) {
						if (!addset.count(s.first) || (p && p != s.first)) {
							one = false;
							break;
						}
						p = s.first;
					}
					if (!one)
						break;
				}
				if (one && p && p != c)
					parent[c] = p;
			}
			dict<Cell *, std::vector<Cell *>> kids;
			for (auto &pc : parent)
				kids[pc.second].push_back(pc.first);
			for (auto root : adds) {
				if (parent.count(root))
					continue;
				std::vector<Cell *> tree, stack = {root};
				while (!stack.empty()) {
					Cell *c = stack.back();
					stack.pop_back();
					tree.push_back(c);
					if (kids.count(c))
						for (auto k : kids.at(c))
							stack.push_back(k);
				}
				if (tree.size() < 2)
					continue;
				pool<Cell *> inside(tree.begin(), tree.end());
				int ops = 0;
				for (auto c : tree)
					for (auto port : {ID::A, ID::B}) {
						SigSpec in = ix.sigmap(c->getPort(port));
						bool from_tree = false;
						for (auto b : in) {
							auto it = ix.driver.find(b);
							if (it != ix.driver.end() && inside.count(it->second.first))
								from_tree = true;
						}
						if (!from_tree && !in.is_fully_const())
							ops++;
					}
				if (ops < min_ops)
					continue;
				trees++;
				for (auto c : tree) {
					c->set_bool_attribute(QID(qcv_binadd));
					cells++;
				}
			}
		}
		log("qcv_sumtree: %d trees of at least %d variable operands, %d adders marked\n", trees, min_ops, cells);
	}
} QcvSumtreePass;

PRIVATE_NAMESPACE_END
