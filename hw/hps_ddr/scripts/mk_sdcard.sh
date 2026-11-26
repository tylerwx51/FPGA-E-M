#!/usr/bin/env bash
# Build an SD card image file for the DE10-Nano (no block device is touched):
#
#   scripts/mk_sdcard.sh <u-boot-with-spl.sfp> <fpga.rbf> <out.img>
#
# Layout (MBR, 1 MiB aligned):
#   p1  sectors 2048..133119     64 MiB  type 0x0B FAT32   fpga.rbf
#   p2  sectors 133120..137215    2 MiB  type 0xA2 raw     u-boot-with-spl.sfp
# The Boot ROM loads the SPL from the first type-0xA2 partition; the SPL loads
# U-Boot proper from 256 KiB into the same partition; U-Boot loads fpga.rbf
# from mmc 0:1. The .rbf must be compressed (MSEL switch default on the
# DE10-Nano is FPPx32 with compression):
#   quartus_cpf -c -o bitstream_compression=on design.sof fpga.rbf
#
# Needs sfdisk (util-linux), mkfs.vfat (dosfstools) and mcopy (mtools), e.g.
#   nix shell nixpkgs#util-linux nixpkgs#dosfstools nixpkgs#mtools
set -euo pipefail

if [ $# -ne 3 ]; then
  echo "usage: $0 <u-boot-with-spl.sfp> <fpga.rbf> <out.img>" >&2
  exit 1
fi
sfp=$1 rbf=$2 out=$3
for t in sfdisk mkfs.vfat mcopy; do
  command -v "$t" >/dev/null || { echo "$t not found (see header of $0)" >&2; exit 1; }
done
case "$out" in /dev/*) echo "refusing to write to a device: $out" >&2; exit 1 ;; esac

fat_start=2048  fat_sectors=131072      # 64 MiB
a2_start=133120 a2_sectors=4096         # 2 MiB
total=$((a2_start + a2_sectors + 2048)) # 1 MiB slack at the end

sfp_size=$(stat -c %s "$sfp")
if [ "$sfp_size" -gt $((a2_sectors * 512)) ]; then
  echo "$sfp ($sfp_size bytes) does not fit the 0xA2 partition" >&2; exit 1
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

rm -f "$out"
truncate -s $((total * 512)) "$out"
sfdisk --quiet "$out" <<EOF
label: dos
unit: sectors
start=$fat_start, size=$fat_sectors, type=b
start=$a2_start, size=$a2_sectors, type=a2
EOF

mkfs.vfat -F 32 -n DE10FPGA -C "$tmp/fat.img" $((fat_sectors / 2)) >/dev/null
mcopy -i "$tmp/fat.img" "$rbf" ::fpga.rbf
dd if="$tmp/fat.img" of="$out" bs=512 seek=$fat_start conv=notrunc status=none
dd if="$sfp" of="$out" bs=512 seek=$a2_start conv=notrunc status=none

sfdisk --list "$out"
echo "fpga.rbf: $(stat -c %s "$rbf") bytes, sha256 $(sha256sum "$rbf" | cut -c1-16)..."
echo "wrote $out"
