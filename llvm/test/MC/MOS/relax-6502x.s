; 6502X instructions with both a zero-page and an absolute form relax to the
; absolute form when the symbol is not known to be in the zero page, and stay
; in the zero-page form when it is.

; RUN: llvm-mc -triple mos -mcpu=mos6502x --filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --print-imm-hex %t.o | FileCheck %s

.zeropage zsym

; CHECK:      0c 00 00 nop $0
; CHECK-NEXT: R_MOS_ADDR16 sym
  nop sym
; CHECK:      04 00 nop $0
; CHECK-NEXT: R_MOS_ADDR8 zsym
  nop zsym
