#!/usr/bin/env bash
# Regenerate rv32_subset.mem with the GNU assembler, the independent reference.
# Run in WSL or Linux with riscv64-unknown-elf-as on PATH:  bash make_golden.sh
set -euo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d)
riscv64-unknown-elf-as -march=rv32im -o "$tmp/g.o" rv32_subset.asm
riscv64-unknown-elf-objcopy -O binary "$tmp/g.o" "$tmp/g.bin"
od -An -v -tx4 -w4 "$tmp/g.bin" | tr a-f A-F | tr -d ' ' > rv32_subset.mem
rm -rf "$tmp"
echo "wrote rv32_subset.mem ($(wc -l < rv32_subset.mem) words)"
