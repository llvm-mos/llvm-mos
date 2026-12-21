; RUN: llvm-mc -assemble --print-imm-hex --show-encoding -triple mos -motorola-integers --mcpu=mos65c02 < %s | FileCheck %s
; Round trip: every instruction in this file must also disassemble for the same
; CPU. An <unknown> means the disassembler can't reach this CPU's decoder table.
; RUN: llvm-mc -triple mos -motorola-integers --mcpu=mos65c02 -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d --mcpu=mos65c02 %t.o | FileCheck %s --check-prefix=DISASM --implicit-check-not='<unknown>'
; DISASM: Disassembly of section .text:

 	tsb	$ea                 ; CHECK: encoding: [0x04,0xea]
 	tsb	$eaea               ; CHECK: encoding: [0x0c,0xea,0xea]
 	ora	($ea)               ; CHECK: encoding: [0x12,0xea]
 	trb	$ea                 ; CHECK: encoding: [0x14,0xea]
 	inc                         ; CHECK: encoding: [0x1a]
 	inc	a                   ; CHECK: encoding: [0x1a]
 	ina                         ; CHECK: encoding: [0x1a]
 	trb	$eaea               ; CHECK: encoding: [0x1c,0xea,0xea]
 	and	($ea)               ; CHECK: encoding: [0x32,0xea]
 	bit	$ea,x               ; CHECK: encoding: [0x34,0xea]
 	dec                         ; CHECK: encoding: [0x3a]
 	dec	a                   ; CHECK: encoding: [0x3a]
 	dea                         ; CHECK: encoding: [0x3a]
 	bit	$eaea,x             ; CHECK: encoding: [0x3c,0xea,0xea]
 	eor	($ea)               ; CHECK: encoding: [0x52,0xea]
 	phy                         ; CHECK: encoding: [0x5a]
 	stz	$ea                 ; CHECK: encoding: [0x64,0xea]
 	adc	($ea)               ; CHECK: encoding: [0x72,0xea]
 	stz	$ea,x               ; CHECK: encoding: [0x74,0xea]
 	ply                         ; CHECK: encoding: [0x7a]
 	jmp	($eaea,x)           ; CHECK: encoding: [0x7c,0xea,0xea]
 	bra	$ea                 ; CHECK: encoding: [0x80,0xea]
 	bit	#$ea                ; CHECK: encoding: [0x89,0xea]
 	sta	($ea)               ; CHECK: encoding: [0x92,0xea]
 	stz	$eaea               ; CHECK: encoding: [0x9c,0xea,0xea]
 	stz	$eaea,x             ; CHECK: encoding: [0x9e,0xea,0xea]
 	lda	($ea)               ; CHECK: encoding: [0xb2,0xea]
 	cmp	($ea)               ; CHECK: encoding: [0xd2,0xea]
 	phx                         ; CHECK: encoding: [0xda]
 	sbc	($ea)               ; CHECK: encoding: [0xf2,0xea]
 	plx                         ; CHECK: encoding: [0xfa]

