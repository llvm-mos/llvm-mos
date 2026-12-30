//===-- MOSTemporaryPushCFI.cpp - MOS Temporary Push CFI ------------------===//
//
// Part of LLVM-MOS, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MOS temporary push CFI pass.
//
// Every hardware stack CFI rule is relative to S. Frame lowering describes the
// pushes and pulls of callee-saved registers, but later passes also use the
// hardware stack for a moment: the register scavenger saves a register around
// a sequence that needs it, and a copy between X and Y can be a push and a
// pull. This pass describes S after each of those pushes and pulls. It runs
// once no later pass adds or moves instructions.
//
//===----------------------------------------------------------------------===//

#include "MOSTemporaryPushCFI.h"

#include "MCTargetDesc/MOSMCTargetDesc.h"
#include "MOS.h"
#include "MOSFrameLowering.h"
#include "MOSSubtarget.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/PostOrderIterator.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFunction.h"

#define DEBUG_TYPE "mos-temporary-push-cfi"

using namespace llvm;

namespace {

class MOSTemporaryPushCFI : public MachineFunctionPass {
public:
  static char ID;

  MOSTemporaryPushCFI() : MachineFunctionPass(ID) {
    llvm::initializeMOSTemporaryPushCFIPass(*PassRegistry::getPassRegistry());
  }

  bool runOnMachineFunction(MachineFunction &MF) override;
};

bool MOSTemporaryPushCFI::runOnMachineFunction(MachineFunction &MF) {
  if (!MF.needsFrameMoves())
    return false;

  const MOSFrameLowering &TFL =
      *MF.getSubtarget<MOSSubtarget>().getFrameLowering();
  bool IsISR = TFL.isISR(MF);
  bool Changed = false;

  // The number of bytes on the hardware stack above the return address (and P,
  // in an interrupt handler) at the start of each block.
  DenseMap<const MachineBasicBlock *, unsigned> PushedAtEntry;
  for (MachineBasicBlock *MBB :
       ReversePostOrderTraversal<MachineFunction *>(&MF)) {
    unsigned Pushed = PushedAtEntry.lookup(MBB);
    for (MachineInstr &MI : make_early_inc_range(*MBB)) {
      switch (MI.getOpcode()) {
      default:
        continue;
      case MOS::PH:
        ++Pushed;
        break;
      case MOS::PL:
        assert(Pushed && "pull without a push");
        --Pushed;
        break;
      }
      // Frame lowering has already described these.
      if (MI.getFlag(MachineInstr::FrameSetup) ||
          MI.getFlag(MachineInstr::FrameDestroy))
        continue;
      TFL.emitHardwareStackCFI(*MBB, std::next(MI.getIterator()), DebugLoc(),
                               Pushed, IsISR, MachineInstr::NoFlags);
      Changed = true;
    }
    for (const MachineBasicBlock *Succ : MBB->successors())
      PushedAtEntry.try_emplace(Succ, Pushed);
  }
  return Changed;
}

} // namespace

char MOSTemporaryPushCFI::ID = 0;

INITIALIZE_PASS(MOSTemporaryPushCFI, DEBUG_TYPE,
                "Describe temporary hardware stack pushes in CFI", false, false)

MachineFunctionPass *llvm::createMOSTemporaryPushCFIPass() {
  return new MOSTemporaryPushCFI();
}
