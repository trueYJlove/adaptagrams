// Shared test fixture builders, geometry verifiers, and L0 test declarations.
// Provides orthogonality, overlap, and electrical-route validation helpers.
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_TESTS_LOCAL_ROUTER_TEST_HELPERS_H_
#define LOCALROUTE_TESTS_LOCAL_ROUTER_TEST_HELPERS_H_

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../src/channel_nudger.h"
#include "../src/electrical_placement_solvers.h"
#include "../src/geometry_utils.h"
#include "localroute/async_local_router.h"
#include "localroute/electrical_layout.h"
#include "localroute/layered_layout.h"
#include "localroute/topology_generator.h"
#include "test_assert.h"
#include "test_constants.h"

namespace localroute {

inline Block MakeBlock(Id id, Rect r) {
  return {id,
          r,
          {{test_constants::kDefaultRightPinId, 1.0, 0.5, kRight},
           {test_constants::kDefaultLeftPinId, 0.0, 0.5, kLeft}}};
}

inline void DrainAsyncRouter(
    AsyncLocalRouter& router, std::size_t max_per_poll = 64,
    std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (router.NeedsPoll() && std::chrono::steady_clock::now() < deadline) {
    if (!router.Poll(max_per_poll)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  CHECK(!router.NeedsPoll());
}

inline void WaitForPendingZero(
    AsyncLocalRouter& router, std::size_t max_per_poll = 64,
    std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (router.PendingCount() > 0) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    if (!router.Poll(max_per_poll)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  router.Poll(max_per_poll);
}

inline void AddGridChainTopology(LocalOrthogonalRouter& router, Id cols,
                                 Id rows, Id* next_cid_out = nullptr) {
  const Id total = cols * rows;
  for (Id b = 1; b <= total; ++b) {
    const double col = static_cast<double>((b - 1) % cols);
    const double row = static_cast<double>((b - 1) / cols);
    const double x = col * 140.0;
    const double y = row * 90.0;
    router.AddBlock({b,
                     {x, y, x + 50.0, y + 40.0},
                     {{1, 1.0, 0.3, kRight},
                      {2, 1.0, 0.7, kRight},
                      {3, 0.0, 0.3, kLeft},
                      {4, 0.0, 0.7, kLeft}}});
  }
  Id next_cid = 1;
  for (Id b = 1; b < total; ++b) {
    if (b % cols == 0) continue;
    router.AddConnector({next_cid++, b, 1, b + 1, 3});
    router.AddConnector({next_cid++, b, 2, b + 1, 4});
  }
  if (next_cid_out) *next_cid_out = next_cid;
}

inline void AddPair(LocalOrthogonalRouter* r) {
  r->AddBlock(MakeBlock(1, {0, 0, test_constants::kDefaultBlockWidth,
                            test_constants::kDefaultBlockHeight}));
  r->AddBlock(MakeBlock(2, {test_constants::kDefaultPairSecondBlockX, 0,
                            test_constants::kDefaultPairSecondBlockX +
                                test_constants::kDefaultBlockWidth,
                            test_constants::kDefaultBlockHeight}));
  r->AddConnector({1, 1, test_constants::kDefaultRightPinId, 2,
                   test_constants::kDefaultLeftPinId});
}

inline bool SegmentsProperlyCross(Point a0, Point a1, Point b0, Point b1) {
  const bool a_vert = (a0.x == a1.x);
  const bool b_vert = (b0.x == b1.x);
  if (a_vert == b_vert) {
    return false;
  }
  const Point h0 = a_vert ? b0 : a0;
  const Point h1 = a_vert ? b1 : a1;
  const Point v0 = a_vert ? a0 : b0;
  const Point v1 = a_vert ? a1 : b1;
  const double hx_min = std::min(h0.x, h1.x);
  const double hx_max = std::max(h0.x, h1.x);
  const double vy_min = std::min(v0.y, v1.y);
  const double vy_max = std::max(v0.y, v1.y);
  return v0.x > hx_min + 1e-6 && v0.x < hx_max - 1e-6 && h0.y > vy_min + 1e-6 &&
         h0.y < vy_max - 1e-6;
}

inline void CheckRouteStrictOrthoAndNoFoldBack(const Route& rt) {
  CHECK(rt.points.size() >= 2);
  for (std::size_t j = 1; j < rt.points.size(); ++j) {
    const Point u = rt.points[j - 1];
    const Point v = rt.points[j];
    CHECK(u.x == v.x || u.y == v.y);
    CHECK(!(u == v));
    if (j >= 2) {
      const Point p0 = rt.points[j - 2];
      const bool prev_h = (p0.y == u.y);
      const bool cur_h = (u.y == v.y);
      CHECK(prev_h != cur_h);
    }
  }
}

inline void VerifyNoBlockOverlap(const std::vector<std::pair<Id, Rect>>& rects,
                                 double min_gap = -1e-6) {
  for (std::size_t i = 0; i < rects.size(); ++i) {
    const Rect& a = rects[i].second;
    CHECK(std::isfinite(a.l) && std::isfinite(a.t) && std::isfinite(a.r) &&
          std::isfinite(a.b));
    CHECK(a.l < a.r && a.t < a.b);
    for (std::size_t j = i + 1; j < rects.size(); ++j) {
      const Rect& b = rects[j].second;
      const bool sep = a.r <= b.l - min_gap || b.r <= a.l - min_gap ||
                       a.b <= b.t - min_gap || b.b <= a.t - min_gap;
      CHECK(sep);
    }
  }
}

inline std::unordered_map<Id, Rect> ToRectMap(
    const std::vector<std::pair<Id, Rect>>& rects) {
  std::unordered_map<Id, Rect> out;
  for (const auto& kv : rects) {
    out.emplace(kv.first, kv.second);
  }
  return out;
}

inline std::unordered_map<Id, Rect> BuildFinalRectMap(
    const std::unordered_map<Id, Block>& blocks, const LayoutResult& res) {
  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : res.block_rects) {
    final_rects[kv.first] = kv.second;
  }
  return final_rects;
}

inline void VerifyDisjointRoutesAndFallback(
    const LayoutResult& res, const std::unordered_map<Id, Conn>& conns) {
  std::set<Id> layered_ids;
  for (const auto& kv : res.layered_routes) {
    CHECK(layered_ids.insert(kv.first).second);
  }
  std::set<Id> fallback_ids;
  for (Id cid : res.fallback_route_conns) {
    CHECK(fallback_ids.insert(cid).second);
    CHECK(layered_ids.count(cid) == 0);
  }
  CHECK(layered_ids.size() + fallback_ids.size() == conns.size());
  for (const auto& kv : conns) {
    CHECK(layered_ids.count(kv.first) == 1 ||
          fallback_ids.count(kv.first) == 1);
  }
}

inline void VerifyElectricalRouteGeometry(
    const Conn& c, const std::vector<Point>& pts,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& rects,
    const SpatialGridIndex* grid = nullptr) {
  CHECK(pts.size() >= 2);
  for (const Point& pt : pts) {
    CHECK(std::isfinite(pt.x) && std::isfinite(pt.y));
  }
  auto find_pin_in = [](const Block& b, Id pid) -> Pin {
    for (const Pin& p : b.pins) {
      if (p.id == pid) {
        return p;
      }
    }
    CHECK(false);
    return {};
  };
  auto pin_world = [](Rect r, Pin p) -> Point {
    return {p.x == 1.0 ? r.r : r.l + p.x * (r.r - r.l),
            p.y == 1.0 ? r.b : r.t + p.y * (r.b - r.t)};
  };
  const Pin sp = find_pin_in(blocks.at(c.src), c.sp);
  const Pin dp = find_pin_in(blocks.at(c.dst), c.dp);
  const Rect& sr = rects.at(c.src);
  const Rect& dr = rects.at(c.dst);
  const Point a = pin_world(sr, sp);
  const Point b = pin_world(dr, dp);
  CHECK(std::abs(pts.front().x - a.x) <= 1e-6 &&
        std::abs(pts.front().y - a.y) <= 1e-6);
  CHECK(std::abs(pts.back().x - b.x) <= 1e-6 &&
        std::abs(pts.back().y - b.y) <= 1e-6);

  auto ortho_dir = [](Point u, Point v) -> unsigned {
    if (u == v) {
      return 0;
    }
    if (u.x == v.x) {
      return u.y < v.y ? kDown : kUp;
    }
    if (u.y == v.y) {
      return u.x < v.x ? kRight : kLeft;
    }
    return 0;
  };
  auto coaxial = [](unsigned d1, unsigned d2) -> bool {
    return ((d1 & (kLeft | kRight)) && (d2 & (kLeft | kRight))) ||
           ((d1 & (kUp | kDown)) && (d2 & (kUp | kDown)));
  };
  auto check_obstacle = [&](std::size_t j, const Rect& seg_box, Id obs_id,
                            const Rect& r) {
    const bool crosses = seg_box.r > r.l + 1e-6 && seg_box.l < r.r - 1e-6 &&
                         seg_box.b > r.t + 1e-6 && seg_box.t < r.b - 1e-6;
    if (crosses) {
      const bool own_src = (obs_id == c.src && j == 1 && r.Inside(a));
      const bool own_dst =
          (obs_id == c.dst && j + 1 == pts.size() && r.Inside(b));
      CHECK(own_src || own_dst);
    }
  };

  for (std::size_t j = 1; j < pts.size(); ++j) {
    const unsigned dir = ortho_dir(pts[j - 1], pts[j]);
    CHECK(dir != 0);
    if (j + 1 < pts.size()) {
      const unsigned ndir = ortho_dir(pts[j], pts[j + 1]);
      CHECK(ndir != 0);
      CHECK(!coaxial(dir, ndir));
    }
    const Rect seg_box = Box(pts[j - 1], pts[j]);
    if (grid != nullptr) {
      for (Id obs_id : grid->Query(seg_box.Pad(1.0))) {
        check_obstacle(j, seg_box, obs_id, rects.at(obs_id));
      }
    } else {
      for (const auto& rkv : rects) {
        check_obstacle(j, seg_box, rkv.first, rkv.second);
      }
    }
  }
  CHECK(!HasOrthoSelfContact(pts, 1, pts.size() - 1));
}

inline std::unordered_map<Id, Block> BuildWorkingBlocksForLayoutResult(
    const std::unordered_map<Id, Block>& blocks, const LayoutResult& res) {
  std::unordered_map<Id, Block> working = blocks;
  for (const auto& kv : res.block_rects) {
    auto it = working.find(kv.first);
    if (it != working.end()) {
      it->second.rect = kv.second;
    }
  }
  std::unordered_set<Id> updated_pin_ids;
  updated_pin_ids.reserve(res.block_updated_pins.size());
  for (const auto& kv : res.block_updated_pins) {
    auto it = working.find(kv.first);
    if (it != working.end()) {
      it->second.pins = kv.second;
      updated_pin_ids.insert(kv.first);
    }
  }
  for (const auto& kv : res.block_flipped_states) {
    if (!kv.second || updated_pin_ids.count(kv.first)) {
      continue;
    }
    auto it = working.find(kv.first);
    if (it == working.end()) {
      continue;
    }
    for (Pin& p : it->second.pins) {
      p.x = 1.0 - p.x;
      p.dirs = ((p.dirs & kLeft) ? kRight : 0u) |
               ((p.dirs & kRight) ? kLeft : 0u) | (p.dirs & (kUp | kDown));
    }
  }
  return working;
}

inline void VerifyAllElectricalRoutesGeometry(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns, const LayoutResult& res) {
  const auto final_rects = BuildFinalRectMap(blocks, res);
  const auto working_blocks = BuildWorkingBlocksForLayoutResult(blocks, res);
  if (final_rects.size() > 128) {
    SpatialGridIndex grid(256.0);
    for (const auto& kv : final_rects) {
      grid.Insert(kv.first, kv.second, /*allow_overflow=*/true);
    }
    for (const auto& kv : res.layered_routes) {
      VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second,
                                    working_blocks, final_rects, &grid);
    }
    return;
  }
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, working_blocks,
                                  final_rects);
  }
}

void TestAsyncLayoutValidationAtomicity();
void TestAutoRouteExceptionRollback();
void TestGridAndSegmentBoundaries();
void TestStubLengthBounds();
void TestSpatialGridBasic();
void TestDirtyOnlyNoRerouteOnOverlap();
void TestLocalObstacleAvoidance();
void TestAdaptiveWindowExpansion();
void TestOverlappingBlocksFallback();
void TestParallelColdStartDeterminism();
void TestFastReuseAndNoThirdPartyReroute();
void TestAsyncDiscardsStaleResults();
void TestLazyHananAStarBoundaryCases();
void TestChannelNudgingParallelBundle();
void TestChannelNudgingCascadeAndNoHook();
void TestNarrowGapAvoidance();
void TestSolderJointDetection();
void TestHighFanoutJointsAndTerminalTolerance();
void TestAsyncBoundedNudgeAndStaleSuffix();
void TestManualSegmentDragAndPreserve();
void TestAutoRouteSelectedLines();
void TestWireCongestionSoftPenalty();
void TestUpdateBlockPinsPreservesValidWires();
void TestAsyncIncrementalTopoFifoOrder();
void TestAsyncSelectiveMoveKeepsInternalRouteRigid();
void TestAsyncViewportPriorityNudge();
void TestSharedTrunkSegmentDragNoNeighborPush();
void TestChannelNudgingElasticSpacing();
void TestRouteStateMachineAndNudgeShrink();
void TestAsyncRestorePendingRouteConverges();
void TestAsyncLargeBatchZeroDisturbance();
void TestAsyncNudgeSyncBackAndPriorityRace();
void TestSameBlockSelfLoopWithBuffer();
void TestExportRegionToSvgUtf8Path();
void TestRestoreRouteEndpointValidation();
void TestSpatialGridCrossRegionDuplicateCheck();
void TestNarrowGapThirdPartyMonotonic();
void TestManualLPatchNoFoldBack();
void TestMoveSegmentRejectsPending();
void TestManualDragEdgeCases();
void TestGeometryDefenseCases();
void TestChannelNudgingHorizontalAxis();
void TestChannelNudgingMultiClusterSimplify();
void TestChannelNudgingRollbackSafety();
void TestChannelNudgingLargeBatchAndBandBoundary();
void TestChannelNudgingBalancedCrossingSafety();
void TestAsyncStaleReadyKeepsManualRoute();
void TestAsyncTailNudgeNoStall();
void TestAsyncRemovePinAndException();
void TestAutoRouteKeepsNeighborsUntouched();
void TestPinStubLeadInAndGracefulFallback();
void TestMinDstStubArrowClearance();
void TestFullRouteDetourRollback();
void TestTightCorridorNudgeAndDetour();
void TestLayeredLayoutFeedbackAndFlipped();
void TestLayeredLayoutSourcePullAndLeftPin();
void TestLayeredLayoutSelfLoopAndLocked();
void TestLayeredLayoutUniqueNetKeyCorridor();
void TestLayeredLayoutPortCrossingReduction();
void TestLayeredLayoutAreaGroupingAndFallback();
void TestLayeredLayoutDeterminismAndBudget();
void TestRouteAllResetAndAsyncLayoutBatch();
void TestLayeredLayoutSharedNetDummiesAndGlobalBus();
void TestLayeredLayoutCorridorRoutingZeroCollision();
void TestLayeredLayoutScale10kCorridorSpeed();
void TestAsyncLayeredLayoutZeroCloneAndUndo();
void TestLayeredLayoutNetworkSimplexAuxChains();
void TestLayeredLayoutBrandesKopfStraightTrunk();
void TestLayeredLayoutFeedbackFlipAndCoupledGuard();
void TestLayeredLayoutNorthSouthPortsAndMentalMap();
void TestLayeredLayoutFixedObstacleTwoTier();
void TestLayeredLayoutNestedAreasAndEdgeLabels();
void TestLayeredLayoutQualityGate();
void TestControlSystemTopologyWiringAndAutoArrange();
void TestLayeredLayoutDeepNestedAreaFlatten();
void TestLayeredLayoutStrictWeakOrderingAndIdCollision();
void TestLayeredLayoutSerialFeedbackAndEdgeCases();
void TestAsyncLayoutBatchContracts();
void TestLayeredLayoutCorridorHcgAndNsPorts();
void TestWholeLayoutBudgetAndQualityGate();
void TestElectricalAutoLayoutPureControlZeroRegression();
void TestElectricalEquipotentialNetUnionFindAndRailDetection();
void TestElectricalHvwRsmtStaggeredThreeWayTJunctions();
void TestElectricalObstacleFallbackAndRouteMethodCommit();
void TestElectricalMultiPhysicsDomainGuardrail();
void TestElectricalHybridLayoutPerEdgeRouteMethodAndNoPhysicalFlip();
void TestElectricalShortArmStaggeredTAndSelfIntersectionReject();
void TestElectricalAllLockedSelfLoopAndLargeFanoutFallback();
void TestElectricalThermalAndTwoPhaseDomainIsolation();
void TestElectricalPhaseE1BoostConverterLadder();
void TestElectricalPhaseE1IsolationIslandAndHBridge();
void TestElectricalPhaseE1Scale5kPivotStressPerformance();
void TestElectricalPhaseE1OrientationOptimization8State();
void TestElectricalPhaseE1NonElectricalTrackBIsolation();
void TestElectricalPhaseE1PaddedOverlapAndLargeCoords();
void TestLayeredLayoutRtlMirrorAndLtrZeroRegression();
void TestHybridLayoutClosedLoopRtlAndCorridor();
void TestHybridLayoutOpenLoopBoostExcitationDocking();
void TestElectricalThreePhaseBundleOrderPreserving();
void TestAutoLayoutEndToEndNetlistInvariance();
void TestHybridLayoutNestedAreaAndLockedBlocksAvoidance();
void TestHybridLayoutDenseCrossDomainCorridorNoCollinearOverlap();
void TestElectricalBoostVerticalShuntSourceAndHybridDocking();
void TestElectricalEquipotentialSolderJoints();
void TestHybridDockingAvoidsPhysicalBusAndBfsReachableRtl();
void TestChannelNudgerPhysicalEquipotentialNetSharedBus();
void TestElectricalBoostNoGndSymmetricShuntsAndLabelClearance();
void TestLayeredLayoutFeedbackChainStraightAlignment();
void TestBusbarSldIeee9BusWithFault();
void TestBusbarSldAcyclicTreeNetwork();
void TestBusbarSldFourNodeCycleAndDoubleCircuit();
void TestBusbarSldExceedsMaxBusesFallback();
void TestBusbarSldContractsResizeSlideLock();
void TestBusbarSldHybridControlLoop();
void TestBusbarSldSubstation32Bay();
void TestBusbarSldConstrainedExit();
void TestBusbarSldDoubleBusbarWithCoupler();
void TestBusbarSldMode2NegativeGuards();
void TestBusbarSldMode2ContractsAndMultiTap();
void TestBusbarSldProvincialGrid3kAnd5kPerformance();
void TestBusbarSldHybridExciterGovernorProtection();
void TestVpscMinOverlapAxisAspectRatio();
void TestSolveOneCappedWindowEarlyExitAndPass3();
void TestAutoRouteConnectorsParallelDeterministic();
void TestBusbarSldMode2IsolationBarrierAndMode3VoltageTiering();
void TestMode3GeneralTopologiesDigCola();
void TestTrackBChainContractionAndHubPortReassign();
void TestElectricalTrackBSubstationChainAndPinCollinearSnap();
void TestElectricalTwoPinSameSideStaggerNoCollinearOverlap();
void TestChannelNudgerSubClusterTightFallback();
void TestAsyncMoveUnknownConnDoesNotLivelock();
void TestRtlLayeredLayoutSwapsBoundaryPinFlags();
void TestGenerateTopologySmallNNoDivideByZero();
void TestSpatialGridUpdateOverflowBucket();
void TestAutoRouteConnectorsSnapshotConsistencyAcrossThreshold();
void TestExportRegionToSvgDeterministicOrder();
void TestAsyncWorkerExceptionConsumedAndRecovers();
void TestAsyncParallelColdStartValidAndDeterministic();
void TestAsyncParallelChurnStressNoDeadlockOrCorrupt();
void TestAsyncParallelCancelAndRestartCleanRecovery();
void TestNativeRouteKeepsEntryClear();
void TestEndpointRepairAvoidsSelfContact();
void TestNudgeAvoidsOwnReturnLeg();
void TestLongWireSelfContact();
void TestValidateRouteRejectsSelfIntersection();
void TestElectricalEdgeLabelWidthSpacing();
void TestElectricalTrackBParallelTwinHorizontalSpread();
void TestElectricalIsolatedConverterSegmentedLadder();
void TestBusbarSldLongEdgePinsOnly();
void TestHybridLayoutCentroidRecenteringAndPhysicalAreas();
void TestBusbarSldFixedSpanClampToleranceNoUb();
void TestAsyncEquipotentialNetIdsFifoAfterRemoveAdd();
void TestSolderJointNetKeyNamespaceIsolation();
void TestLayeredLayoutSanitizesNonFiniteInputsAndConfig();
void TestLayeredLayoutCyclicFasScalePerformance();

}  // namespace localroute

#endif  // LOCALROUTE_TESTS_LOCAL_ROUTER_TEST_HELPERS_H_
