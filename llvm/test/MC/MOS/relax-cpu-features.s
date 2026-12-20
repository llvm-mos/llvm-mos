; Zero-page relaxation must only pick a wider opcode that the target CPU has.
;
; STY zp,X and STX zp,Y exist on every 6502, but their absolute forms
; (STY abs,X = $8B, STX abs,Y = $9B) exist only on the 65CE02 family. On other
; CPUs those bytes are invalid opcodes (6502, 65C02, ...) or entirely different
; instructions (ANE/TAS on 6502X, PHB/TXY on 65816, TXR/TXY on 65EL02). A
; reference to a symbol not known to be in the zero page must stay in its
; zero-page form there, with an 8-bit relocation, so that the linker reports
; it if the symbol does not land in the zero page.

; RUN: llvm-mc -triple mos -mcpu=mos6502 --filetype=obj -o %t.6502.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.6502.o | FileCheck %s --check-prefixes=CHECK,NARROW
; RUN: llvm-mc -triple mos -mcpu=mos6502x --filetype=obj -o %t.6502x.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.6502x.o | FileCheck %s --check-prefixes=CHECK,NARROW
; RUN: llvm-mc -triple mos -mcpu=mos65c02 --filetype=obj -o %t.65c02.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.65c02.o | FileCheck %s --check-prefixes=CHECK,NARROW
; RUN: llvm-mc -triple mos -mcpu=mos65dtv02 --filetype=obj -o %t.65dtv02.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.65dtv02.o | FileCheck %s --check-prefixes=CHECK,NARROW
; RUN: llvm-mc -triple mos -mcpu=moshuc6280 --filetype=obj -o %t.huc6280.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.huc6280.o | FileCheck %s --check-prefixes=CHECK,NARROW
; RUN: llvm-mc -triple mos -mcpu=mos65el02 --filetype=obj -o %t.65el02.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.65el02.o | FileCheck %s --check-prefixes=CHECK,NARROW
; The 65816 relaxes `lda sym,x` further, to a 24-bit address, so it skips CHECK.
; RUN: llvm-mc -triple mos -mcpu=mosw65816 --filetype=obj -o %t.65816.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.65816.o | FileCheck %s --check-prefixes=NARROW
; RUN: llvm-mc -triple mos -mcpu=mos65ce02 --filetype=obj -o %t.65ce02.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.65ce02.o | FileCheck %s --check-prefixes=CHECK,WIDE
; RUN: llvm-mc -triple mos -mcpu=mos45gs02 --filetype=obj -o %t.45gs02.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.45gs02.o | FileCheck %s --check-prefixes=CHECK,WIDE

.text

; The HuC6280 maps the zero page to $2000, so its disassembly shows that.
; NARROW:      94 00 sty {{\$(2000|0)}},x
; NARROW-NEXT: R_MOS_ADDR8 sym
; WIDE:        8b 00 00 sty $0,x
; WIDE-NEXT:   R_MOS_ADDR16 sym
  sty sym,x

; NARROW:      96 00 stx {{\$(2000|0)}},y
; NARROW-NEXT: R_MOS_ADDR8 sym
; WIDE:        9b 00 00 stx $0,y
; WIDE-NEXT:   R_MOS_ADDR16 sym
  stx sym,y

; Instructions whose absolute form the CPU has still relax.
; CHECK:      bd 00 00 lda $0,x
; CHECK-NEXT: R_MOS_ADDR16 sym
  lda sym,x
