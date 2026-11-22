# Overlay: replace quartus-prime-lite's quartus_sh with nix/quartus-fitskip.sh,
# which skips the fitter when only ROM init files (*.mif) changed.
#
# Every other Quartus binary is symlinked through unchanged. The result is
# still overridable, so `pkgs.quartus-prime-lite.override { ... }` (device
# list, Questa) keeps working and the wrapper wraps the overridden build.
final: prev:
let
  wrap = quartus:
    let
      wrapper = final.writeShellApplication {
        name = "quartus_sh";
        runtimeInputs = with final; [ coreutils gnused gnugrep findutils ];
        text = ''
          real_bin=${quartus}/bin
        '' + builtins.readFile ./quartus-fitskip.sh;
      };
    in
    final.symlinkJoin {
      name = "${quartus.name}-fitskip";
      paths = [ quartus ];
      postBuild = ''
        rm "$out/bin/quartus_sh"
        ln -s ${wrapper}/bin/quartus_sh "$out/bin/quartus_sh"
      '';
      passthru = (quartus.passthru or { }) // { unwrapped = quartus; };
      meta = quartus.meta or { };
    };
in
{
  quartus-prime-lite =
    final.lib.makeOverridable (args: wrap (prev.quartus-prime-lite.override args)) { };
}
