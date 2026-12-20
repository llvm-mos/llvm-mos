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

; CHECK:      1c 00 00 nop $0,x
; CHECK-NEXT: R_MOS_ADDR16 sym
  nop sym,x
; CHECK:      af 00 00 lax $0
; CHECK-NEXT: R_MOS_ADDR16 sym
  lax sym
; CHECK:      bf 00 00 lax $0,y
; CHECK-NEXT: R_MOS_ADDR16 sym
  lax sym,y
; CHECK:      8f 00 00 sax $0
; CHECK-NEXT: R_MOS_ADDR16 sym
  sax sym
