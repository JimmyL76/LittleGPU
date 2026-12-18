# Scalar forms of the first 13 lines of rv32_subset.asm.
# Expected words are derived from the GNU words in rv32_subset.mem: scalar sets opcode
# bit 6, and scalar stores use opcode 0x7B instead of 0x23.
s.add s3, s1, s2
s.sub s8, s1, s2
s.mul s4, s2, s3
s.addi s9, s1, 32
s.addi s9, s9, -1
s.slli s7, s5, 7
s.srli s5, s4, 5
s.andi s6, s4, 31
s.lw s10, 0(s7)
s.lw s11, -4(s8)
s.sw s13, 0(s14)
s.sw s31, 12(s2)
s.sw s5, -8(s6)
