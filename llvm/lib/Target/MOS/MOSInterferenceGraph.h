//===----------------------------------------------------------------------===//
//
// Part of LLVM-MOS, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
///
/// \file
/// Interference graph management for imaginary register allocation.
///
/// MOSInterferenceGraph records the conflict relationship graph between
/// imaginary storage for virtual registers. This provides the
/// means to check whether registers can be assigned without spilling, and an
/// order in which to assign them.
///
/// MOSInterferenceGraphBuilder tracks register residency while walking MIR. It
/// uses this to capture interferences between registers in a
/// MOSInterferenceGraph.
///
/// Currently these interfaces support ordinary virtual uses and definitions
/// within a block. PHI congruence and operand ties are not yet modeled.
///
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MOS_MOSINTERFERENCEGRAPH_H
#define LLVM_LIB_TARGET_MOS_MOSINTERFERENCEGRAPH_H

#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/DenseSet.h"
#include "llvm/ADT/SmallBitVector.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/SparseBitVector.h"
#include "llvm/CodeGen/Register.h"
#include "llvm/CodeGen/SlotIndexes.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"

namespace llvm {

class LiveIntervals;
class LiveRegUnits;
class MachineBasicBlock;
class MachineFunction;
class MachineInstr;
class MachineRegisterInfo;
class RegisterClassInfo;
class MOSRegisterInfo;
class VirtRegMap;

/// Interference graph for the imaginary storage needed by registers within some
/// contiguous region of MIR instructions.
///
/// Each register that could require an imaginary storage location is a vertex
/// in the graph, and there is an edge in the graph between two vertices if the
/// structure of the MIR instructions that the graph covers implies that the two
/// registers cannot be assigned to an overlapping location simultaneously.
///
/// Physical imaginary registers are not vertices. Each vertex instead records
/// the register units that they hold while it is live, and it cannot be
/// assigned a location that overlaps them.
///
/// The graph also provides for anonymous temporary vertices. These do not
/// correspond to any actual register, but they instead provide means to
/// guarantee that if a register were to be inserted into the MIR later, it
/// could receive an assignment.
///
/// Some vertices may already have been assigned to some unknown location by the
/// time the graph is being analyzed. In such cases, the vertex may be marked as
/// retained, which means that the graph should not consider the vertex within
/// its purview to assign.
///
/// A vertex is also retained if the graph is given a VirtRegMap that assigns
/// its register. Its location is then known, and simplification needs to
/// accommodate only that location.
///
/// The main operation done on the graph is simplification. This means to
/// logically remove one vertex and its edges at a time from the graph. To
/// safely remove a vertex, we first guarantee that given any assignment of the
/// remainder of the graph, we can trivially assign the vertex to a location
/// that does not overlap with any of its neighbors. This ensures that if
/// vertices are assigned in the reverse order of removal, vertices can always
/// successfully be assigned.
class MOSInterferenceGraph {
public:
  // Stable until removal. IDs of removed vertices are reused by new ones.
  using VertexID = unsigned;

  MOSInterferenceGraph(MachineFunction &MF, const RegisterClassInfo &RCI,
                       const VirtRegMap *VRM = nullptr);

  // Vertices point to their graph, so it cannot be copied or moved.
  MOSInterferenceGraph(const MOSInterferenceGraph &) = delete;
  MOSInterferenceGraph &operator=(const MOSInterferenceGraph &) = delete;

  /// Try to simplify the graph, returning whether it succeeds.
  ///
  /// Failure means that no vertex remaining in the graph can be safely removed.
  /// The algorithm is conservative: success guarantees assignability, but
  /// failure does not prove the graph un-assignable.
  ///
  /// RemainingRegs is set to the virtual registers left in the graph when
  /// simplification ends. AssignmentOrder is set to the removed non-retained
  /// vertices in the reverse of their removal order. Given any assignment of
  /// the other vertices, they can be assigned in this order.
  bool simplify(SmallVectorImpl<Register> *RemainingRegs = nullptr,
                SmallVectorImpl<VertexID> *AssignmentOrder = nullptr) const;

  struct Vertex {
    explicit Vertex(const MOSInterferenceGraph &Graph) : Graph(&Graph) {}

    /// Zero denotes anonymous temporary storage.
    Register Reg;

    /// RC specifies the imaginary storage class for both named and anonymous
    /// vertices.
    const TargetRegisterClass *RC = nullptr;

    SparseBitVector<> Edges;

    /// The register units that physical imaginary registers have held while
    /// this vertex was live in the graph.
    BitVector PhysRegUnits;

    /// The locations the vertex may be assigned, in allocation order.
    ArrayRef<MCPhysReg> candidates() const;

    /// The register units that the vertex cannot be assigned: PhysRegUnits, and
    /// those that the graph's VirtRegMap currently assigns to its neighbors.
    LiveRegUnits blockedUnits() const;

  private:
    friend class MOSInterferenceGraph;
    friend class MOSInterferenceGraphBuilder;

    VertexID id() const;

    // Maximum number of this vertex's candidates any single assignment of
    // Other blocks.
    unsigned maxBlockedLocations(const Vertex &Other) const;

    // The location the graph's VirtRegMap assigns this vertex's register, if
    // any.
    MCRegister assignment() const;

    // Whether this vertex is retained: marked so, or assigned by the graph's
    // VirtRegMap.
    bool isRetained() const;

    // Adds an edge between this vertex and Other. Other must not be this
    // vertex.
    void addEdge(Vertex &Other);

    const MOSInterferenceGraph *Graph;
  };

  const Vertex &vertex(VertexID ID) const { return Vertices[ID]; }

private:
  friend class MOSInterferenceGraphBuilder;

  /// Retain all current vertices: subsequent simplification must accommodate
  /// their assignments without changing them.
  void retainAll();

  // Creating a vertex may invalidate references to the others.
  Vertex &getOrCreateVertex(Register Reg);
  Vertex &createVertex(const TargetRegisterClass &RC);

  /// Remove a vertex and its incident edges. If the vertex is live, the builder
  /// must first end its lifetime.
  void removeVertex(Vertex &V);

  const MOSRegisterInfo &TRI;
  MachineRegisterInfo &MRI;
  const RegisterClassInfo &RCI;
  const VirtRegMap *VRM;
  SmallVector<Vertex> Vertices;
  SmallBitVector OccupiedVertices;

  // Definitions preceding the current instruction region. Their assignments
  // must be preserved; simplification may only remove the new vertices.
  // Vertices with VirtRegMap assignments are retained even if not marked here.
  SmallBitVector RetainedVertices;

  SmallVector<VertexID> FreeVertices;
  DenseMap<Register, VertexID> VirtRegVertices;

  // Bounds depend on classes and aliasing, not graph topology. Ordered pairs:
  // an Imag16 blocks two Imag8 locations, while an Imag8 blocks only one pair.
  mutable DenseMap<
      std::pair<const TargetRegisterClass *, const TargetRegisterClass *>,
      unsigned>
      MaxBlockedLocations;
};

/// Track register liveness while walking instructions, optionally recording
/// interference in a graph. Live intervals describe the original SSA names;
/// callers adjust liveness directly to model changes not yet in the MIR.
/// Such a change may end the definition that a live register names or begin
/// another under a register that is not live, so the builder does not assume
/// that a register names a single definition. Each definition is a separate
/// vertex, and a register names at most one in the graph at a time.
/// The liveness of physical imaginary registers is not tracked; it is read from
/// the live intervals where it is needed.
class MOSInterferenceGraphBuilder {
public:
  MOSInterferenceGraphBuilder(MachineFunction &MF, LiveIntervals &LIS);

  /// Move to the start of MBB. No capture may be active.
  void reset(const MachineBasicBlock &MBB);

  const SmallDenseSet<Register, 8> &liveRegs() const { return LiveRegs; }

  /// Advance from immediately before MI to immediately after it.
  ///
  /// When capturing, records any additional interference required by MI. All
  /// virtual inputs must already be live. Ties are not yet supported.
  ///
  void stepForward(const MachineInstr &MI);

  /// Begin adding to Graph, recording interference among the current live
  /// registers and retaining them as earlier definitions whose assignments must
  /// be preserved.
  void beginCapture(MOSInterferenceGraph &Graph);

  // These operations require an active capture.

  /// Begin a new definition named Reg at the current position, making Reg live
  /// and recording its interference with the current live registers and live
  /// temporaries. Reg must not be live.
  void addLiveReg(Register Reg);

  /// End the definition that a live Reg names, removing its vertex and recorded
  /// interference from the graph.
  void removeLiveReg(Register Reg);

  /// Define an anonymous temporary of RC at the current position. It interferes
  /// with the current live registers and live temporaries, and remains live
  /// until killTemporaryVertex. Later definitions interfere with it while live.
  /// Does not change liveRegs or retention.
  MOSInterferenceGraph::VertexID
  addTemporaryVertex(const TargetRegisterClass &RC);

  /// End a temporary's lifetime and remove its vertex from the graph.
  void killTemporaryVertex(MOSInterferenceGraph::VertexID ID);

  /// Discard captured vertices that are neither live registers nor live
  /// temporaries.
  void trimToLive();

  /// Retain all vertices in the active capture: subsequent simplification must
  /// accommodate their assignments without changing them.
  void retainAll();

  /// Stop recording interference, preserving liveness and the captured graph.
  /// All temporaries must have been killed.
  void endCapture();

private:
  using Vertex = MOSInterferenceGraph::Vertex;
  using VertexID = MOSInterferenceGraph::VertexID;

  // The steps of stepForward, in order. Each moves to the position in MI where
  // it takes effect.

  // Start the lifetimes of MI's early-clobber results, or of its others.
  void addDefs(const MachineInstr &MI, bool EarlyClobber);
  // End the lifetimes of the virtual registers that MI kills.
  void releaseUses(const MachineInstr &MI);
  // End the lifetimes of MI's dead virtual results.
  void releaseDeadDefs(const MachineInstr &MI);

  // Start Reg's lifetime at the current position. When capturing, records its
  // interference with the current live registers and live temporaries.
  void defineReg(Register Reg);

  // Start V's lifetime at the current position, recording its interference
  // with the current live registers and live temporaries.
  void defineVertex(Vertex &V);

  // When capturing, record on each live vertex the units of ImagRegUnits that
  // a definition of Reg at the current position writes.
  void definePhysReg(MCRegister Reg);

  // The register units of ImagRegUnits that are live at the current position.
  BitVector liveImagRegUnits() const;

  const MOSRegisterInfo &TRI;
  LiveIntervals &LIS;

  // The register units of the imaginary registers that are not reserved.
  BitVector ImagRegUnits;

  // The current position.
  SlotIndex Pos;

  SmallDenseSet<Register, 8> LiveRegs;

  // Graph-local IDs.
  SmallVector<VertexID, 2> LiveTemporaries;

  MOSInterferenceGraph *Graph = nullptr;
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_MOS_MOSINTERFERENCEGRAPH_H
