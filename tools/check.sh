#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../rk3568/ADAS_sw_test"
make -j2 test_state test_tl
./test_state
./test_tl
if command -v iverilog >/dev/null && command -v vvp >/dev/null; then
  cd ../../fpga
  tmp=$(mktemp -d)
  trap 'rm -f "$tmp/enh" "$tmp/test.log"; rmdir "$tmp"' EXIT
  iverilog -g2012 -s tb_enh -o "$tmp/enh" sim/tb_enh.v source/eth/{img_enhance_565,enh_lut_ram}.v source/pcie/pcie_dma_ctrl/bar1_enh_regs.v
  vvp "$tmp/enh" | tee "$tmp/test.log"
  grep -q 'TB_ENH : ALL PASS' "$tmp/test.log"
else
  echo "No Icarus Verilog. Skipped FPGA simulation."
fi
