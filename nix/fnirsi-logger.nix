# Overlay: fnirsi-logger, the community USB data logger for FNIRSI USB power
# meters (FNB58, FNB48, FNB48S, C1). Talks to the meter's HID interface via
# pyusb and prints time, voltage, current, power, D+/D- and temperature as
# whitespace-separated columns:
#
#   fnirsi-logger              # stream to stdout
#   fnirsi-logger --crc=true   # also verify packet checksums
#
# Upstream has no packaging metadata, so the single script is wrapped as-is.
# Non-root access needs a udev rule for 2e3c:5558 (see README).
final: prev:
{
  fnirsi-logger = final.stdenvNoCC.mkDerivation {
    pname = "fnirsi-logger";
    version = "0-unstable-2024-06-16";

    src = final.fetchFromGitHub {
      owner = "baryluk";
      repo = "fnirsi-usb-power-data-logger";
      rev = "746e4d38515a5309156cc96fb466cd6e29c771c0";
      hash = "sha256-cgtHViDmsEkOvX0ccgUdnV/pjimhpUk+oi2CNA40QDk=";
    };

    nativeBuildInputs = [ final.python3.pkgs.wrapPython ];
    pythonPath = with final.python3.pkgs; [ pyusb crc ];

    installPhase = ''
      runHook preInstall
      install -Dm755 fnirsi_logger.py $out/bin/fnirsi-logger
      install -Dm644 udev/90-usb-power-meter.rules $out/lib/udev/rules.d/90-usb-power-meter.rules
      install -Dm644 plot.gnuplot $out/share/fnirsi-logger/plot.gnuplot
      runHook postInstall
    '';

    postFixup = "wrapPythonPrograms";

    meta = {
      description = "Data logger for FNIRSI FNB58/FNB48/C1 USB power meters";
      homepage = "https://github.com/baryluk/fnirsi-usb-power-data-logger";
      license = final.lib.licenses.mit;
      mainProgram = "fnirsi-logger";
      platforms = final.lib.platforms.linux;
    };
  };
}
