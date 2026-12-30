; RUN: llc -mtriple=mos -mcpu=mosw65c02 -O2 -verify-machineinstrs < %s | FileCheck %s

; Passes after frame lowering use the hardware stack for a moment. The rules for
; the CFA, PC and S are relative to S, so they are restated after such a push and
; again after its pull.

declare void @use(ptr)

; The register scavenger saves A while the prologue moves RS0. The caller's RS0
; is still described at the instruction after the last store to it.
define void @save_a(i8 %n) {
; CHECK-LABEL: save_a:
; CHECK:         pha
; CHECK-NEXT:    .cfi_escape 0x0f, 0x09, 0x74, 0x04,
; CHECK-NEXT:    .cfi_escape 0x16, 0x05, 0x1c, 0x74, 0x02,
; CHECK-NEXT:    .cfi_escape 0x16, 0x04, 0x09, 0x74, 0x03,
; CHECK-NEXT:    clc
; CHECK:         sta __rc1
; CHECK-NEXT:    .cfi_escape 0x16, 0x80, 0x80, 0x0c,
; CHECK-NEXT:    pla
; CHECK-NEXT:    .cfi_escape 0x0f, 0x09, 0x74, 0x03,
; CHECK-NEXT:    .cfi_escape 0x16, 0x05, 0x1c, 0x74, 0x01,
; CHECK-NEXT:    .cfi_escape 0x16, 0x04, 0x09, 0x74, 0x02,
; CHECK-NEXT:    clc
  %buf = alloca [4 x i8]
  store i8 %n, ptr %buf
  call void @use(ptr %buf)
  ret void
}

; A copy from X to Y in the body is a push and a pull. A callee-saved register is
; on the hardware stack too, so each offset is one more than in save_a.
define void @copy_x_to_y(i8 %n, i8 %m) {
; CHECK-LABEL: copy_x_to_y:
; CHECK:         ldy __rc20
; CHECK-NEXT:    phy
; CHECK:         phx
; CHECK-NEXT:    .cfi_escape 0x0f, 0x09, 0x74, 0x05,
; CHECK-NEXT:    .cfi_escape 0x16, 0x05, 0x1c, 0x74, 0x03,
; CHECK-NEXT:    .cfi_escape 0x16, 0x04, 0x09, 0x74, 0x04,
; CHECK-NEXT:    ply
; CHECK-NEXT:    .cfi_escape 0x0f, 0x09, 0x74, 0x04,
; CHECK-NEXT:    .cfi_escape 0x16, 0x05, 0x1c, 0x74, 0x02,
; CHECK-NEXT:    .cfi_escape 0x16, 0x04, 0x09, 0x74, 0x03,
  %buf = alloca [4 x i8]
  %end = getelementptr i8, ptr %buf, i16 3
  call void asm sideeffect "", "~{rc20}"()
  call void asm sideeffect "", "{a},{x},{y},{rs1}"(i8 %n, i8 %m, i8 %m, ptr %end)
  ret void
}

; Without unwind information there is nothing to describe.
define void @no_unwind_info(i8 %n) nounwind {
; CHECK-LABEL: no_unwind_info:
; CHECK:         pha
; CHECK-NEXT:    clc
  %buf = alloca [4 x i8]
  store i8 %n, ptr %buf
  call void @use(ptr %buf)
  ret void
}
