; RUN: llvm-mc -assemble --print-imm-hex --show-encoding -triple mos -motorola-integers --mcpu=mosw65c02 < %s | FileCheck %s
; Round trip: every instruction in this file must also disassemble for the same
; CPU. An <unknown> means the disassembler can't reach this CPU's decoder table.
; RUN: llvm-mc -triple mos -motorola-integers --mcpu=mosw65c02 -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d --mcpu=mosw65c02 %t.o | FileCheck %s --check-prefix=DISASM --implicit-check-not='<unknown>'
; DISASM: Disassembly of section .text:

	wai                         ; CHECK: encoding: [0xcb]
	stp                         ; CHECK: encoding: [0xdb]
