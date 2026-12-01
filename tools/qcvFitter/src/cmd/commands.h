// Subcommands of qcvfitter. Each lives in its own file under src/cmd/ so the
// stage packages (prepack, place, route, sta, asm, drc, bitsim) can be
// developed in parallel without touching each other's files or main.cc.
// A command gets argv without the program and command names and returns the
// process exit code; it may throw qcv::Error, which main() prints.
#pragma once

namespace qcv {

int cmd_info(int argc, char **argv);
int cmd_build(int argc, char **argv);   // INT: the whole flow (docs/flow.md)
int cmd_prepack(int argc, char **argv);
int cmd_place(int argc, char **argv);
int cmd_route(int argc, char **argv);
int cmd_sta(int argc, char **argv);
int cmd_dup(int argc, char **argv);     // Q1: duplicate drivers of critical high-fanout nets
int cmd_asm(int argc, char **argv);
int cmd_drc(int argc, char **argv);
int cmd_bitsim(int argc, char **argv);
int cmd_rbf2route(int argc, char **argv); // development helper
int cmd_unfit(int argc, char **argv);     // development helper (K6)
int cmd_shell(int argc, char **argv);     // HPS/DDR shell image (H1)
int cmd_modules(int argc, char **argv);   // D1: kept modules, boundary nets, stitching check
int cmd_clocks(int argc, char **argv);    // build's clock-buffer step alone (M1)
int cmd_tile(int argc, char **argv);      // D2-D4: floorplan, tile fit, stamp comparison (docs/tiles.md)

// For stubs: prints "<name>: not implemented yet (<package>)" and returns 2.
int not_implemented(const char *name, const char *package, const char *usage);

} // namespace qcv
