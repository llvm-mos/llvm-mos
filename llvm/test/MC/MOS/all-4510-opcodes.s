; RUN: llvm-mc -assemble --print-imm-hex --show-encoding -triple mos -motorola-integers --mcpu=mos4510 < %s | FileCheck %s
; Round trip: every instruction in this file must also disassemble for the same
; CPU. An <unknown> means the disassembler can't reach this CPU's decoder table.
; RUN: llvm-mc -triple mos -motorola-integers --mcpu=mos4510 -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d --mcpu=mos4510 %t.o | FileCheck %s --check-prefix=DISASM --implicit-check-not='<unknown>'
; DISASM: Disassembly of section .text:

	map                             ; CHECK: encoding: [0x5c]
	eom                             ; CHECK: encoding: [0xea]
