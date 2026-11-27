# Overlays applied to nixpkgs by flake.nix, in order.
[
  # quartus_sh skips the fitter for ROM-only (scene layout) changes
  (import ./quartus-fitskip.nix)

  # fnirsi-logger: read the FNIRSI FNB58 USB power meter
  (import ./fnirsi-logger.nix)
]
