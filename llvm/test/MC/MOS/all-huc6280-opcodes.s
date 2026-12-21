; RUN: llvm-mc -assemble --print-imm-hex --show-encoding -triple mos -motorola-integers --mcpu=moshuc6280 < %s | FileCheck %s
; Round trip: every instruction in this file must also disassemble for the same
; CPU. An <unknown> means the disassembler can't reach this CPU's decoder table.
; RUN: llvm-mc -triple mos -motorola-integers --mcpu=moshuc6280 -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d --mcpu=moshuc6280 %t.o | FileCheck %s --check-prefix=DISASM --implicit-check-not='<unknown>'
; DISASM: Disassembly of section .text:

	sxy                         ; CHECK: encoding: [0x02]
	st0 #$ea                    ; CHECK: encoding: [0x03,0xea]
	st1 #$ea                    ; CHECK: encoding: [0x13,0xea]
	sax                         ; CHECK: encoding: [0x22]
	st2 #$ea                    ; CHECK: encoding: [0x23,0xea]
	say                         ; CHECK: encoding: [0x42]
	tma #$ea                    ; CHECK: encoding: [0x43,0xea]
	bsr $ea                     ; CHECK: encoding: [0x44,0xea]
	tam #$ea                    ; CHECK: encoding: [0x53,0xea]
	csl                         ; CHECK: encoding: [0x54]
	cla                         ; CHECK: encoding: [0x62]
	tii $1234, $5678, #$9abc    ; CHECK: encoding: [0x73,0x34,0x12,0x78,0x56,0xbc,0x9a]
	clx                         ; CHECK: encoding: [0x82]
	tst #$ea, $20ea             ; CHECK: encoding: [0x83,0xea,0xea]
	tst #$ea, $eaea             ; CHECK: encoding: [0x93,0xea,0xea,0xea]
	tst #$ea, $20ea, x          ; CHECK: encoding: [0xa3,0xea,0xea]
	tst #$ea, $eaea, x          ; CHECK: encoding: [0xb3,0xea,0xea,0xea]
	cly                         ; CHECK: encoding: [0xc2]
	tdd $1234, $5678, #$9abc    ; CHECK: encoding: [0xc3,0x34,0x12,0x78,0x56,0xbc,0x9a]
	tin $1234, $5678, #$9abc    ; CHECK: encoding: [0xd3,0x34,0x12,0x78,0x56,0xbc,0x9a]
	csh                         ; CHECK: encoding: [0xd4]
	tia $1234, $5678, #$9abc    ; CHECK: encoding: [0xe3,0x34,0x12,0x78,0x56,0xbc,0x9a]
	tai $1234, $5678, #$9abc    ; CHECK: encoding: [0xf3,0x34,0x12,0x78,0x56,0xbc,0x9a]
	set                         ; CHECK: encoding: [0xf4]
