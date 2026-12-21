; The 6502X has duplicate encodings of some instructions (see the
; "Duplicate NMOS 6502 opcodes" in MOSInstrInfo.td). The disassembler decodes
; them, but the assembler must always pick the canonical encoding.

; RUN: llvm-mc -triple mos -mcpu=mos6502x -motorola-integers -show-encoding %s | FileCheck %s

  nop           ; CHECK: encoding: [0xea]
  nop #$ea      ; CHECK: encoding: [0x80,0xea]
  nop $ea       ; CHECK: encoding: [0x04,0xea]
  nop $ea,x     ; CHECK: encoding: [0x14,0xea]
  nop $abcd,x   ; CHECK: encoding: [0x1c,0xcd,0xab]
  anc #$ea      ; CHECK: encoding: [0x2b,0xea]
  sbc #$ea      ; CHECK: encoding: [0xe9,0xea]
