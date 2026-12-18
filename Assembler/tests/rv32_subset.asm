# RV32IM subset that the LittleGPU vector encoding shares with standard RISC-V.
# Both gpu_assembler and riscv64-unknown-elf-as assemble this file, and
# rv32_subset.mem holds the words GNU as produced (see make_golden.sh).
# The first 13 lines are straight-line code. scalar_subset.asm repeats them with the
# s. prefix, so keep the order and count in step.
start:
add x3, x1, x2
sub x8, x1, x2
mul x4, x2, x3
addi x9, x1, 32
addi x9, x9, -1
slli x7, x5, 7
srli x5, x4, 5
andi x6, x4, 31
lw x10, 0(x7)
lw x11, -4(x8)
sw x13, 0(x14)
sw x31, 12(x2)
sw x5, -8(x6)
loop:
add x4, x4, x5
bne x4, x6, loop
beq x4, x0, done
add x1, x1, x1
done:
