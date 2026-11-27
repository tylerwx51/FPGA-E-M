{
  description = "Dev environment for building a CPU on the Terasic DE10-Nano (Cyclone V SoC 5CSEBA6U23I7)";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { self, nixpkgs }:
    let
      system = "x86_64-linux"; # Quartus only ships x86_64 Linux binaries
      pkgs = import nixpkgs {
        inherit system;
        config.allowUnfree = true; # Quartus is unfree
        overlays = import ./nix/overlays.nix;
      };

      # Only pull in Cyclone V device support (the DE10-Nano's family).
      # This cuts several GB off the download vs. the default device list.
      # Questa (simulator) is left out; it needs a separate free license
      # from Intel. Flip withQuesta to true if you want it.
      # Its quartus_sh is the fit-skipping wrapper from nix/quartus-fitskip.nix.
      quartus = pkgs.quartus-prime-lite.override {
        supportedDevices = [ "Cyclone V" ];
        withQuesta = false;
      };

      # Cross toolchain for software running on the HPS (dual Cortex-A9).
      armCross = pkgs.pkgsCross.armv7l-hf-multiplatform.buildPackages;
    in
    {
      # U-Boot SPL+proper for FPGA-to-SDRAM use without Linux (hw/hps_ddr).
      packages.${system} = {
        uboot-de10-nano = pkgs.callPackage ./nix/uboot-de10-nano.nix { };
        # same, with an early debug UART and panics that hang (for bring-up)
        uboot-de10-nano-debug = pkgs.callPackage ./nix/uboot-de10-nano.nix { debug = true; };
      };

      devShells.${system}.default = pkgs.mkShell {
        packages = [
          # --- Synthesis / place & route / programming (vendor) ---
          quartus # quartus, quartus_sh, quartus_pgm, quartus_cpf, jtagconfig, qsys-*

          # --- Programming (open source alternative) ---
          pkgs.openfpgaloader # openFPGALoader -b de10nano bitstream.rbf

          # --- Simulation & waveforms ---
          pkgs.verilator
          pkgs.iverilog
          pkgs.gtkwave
          pkgs.surfer

          # --- Reference models, table generation, frame rendering ---
          (pkgs.python3.withPackages (ps: [ ps.numpy ps.pillow ]))

          # --- Lint / formatting / language server ---
          pkgs.verible
          pkgs.svls
          pkgs.yosys # handy for quick lint/synth sanity checks

          # --- Talking to the board ---
          pkgs.picocom # HPS UART console: picocom -b 115200 /dev/ttyUSB0
          pkgs.usbutils # lsusb, to confirm the USB-Blaster II shows up
          pkgs.fnirsi-logger # FNIRSI FNB58 USB power meter: fnirsi-logger --crc=true

          # --- HPS / Linux side (only needed if you use the ARM cores) ---
          armCross.gcc
          armCross.binutils
          pkgs.dtc
          pkgs.ubootTools # mkimage
        ];

        shellHook = ''
          echo "DE10-Nano shell: quartus, quartus_pgm, openFPGALoader, verilator, iverilog, gtkwave"
          echo "Check the board is visible with: jtagconfig"
        '';
      };
    };
}
