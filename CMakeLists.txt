cmake_minimum_required(VERSION 3.16)
project(local_orthogonal_router LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(LOCALROUTE_BUILD_TESTS "Build unit tests and benchmarks" ON)
option(LOCALROUTE_BUILD_CANVAS_APP "Build Qt interactive canvas workbench application" ON)
option(LOCALROUTE_WERROR "Treat first-party compiler warnings as errors" OFF)

function(localroute_enable_warnings target_name)
    if(MSVC AND NOT CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "GNU")
        target_compile_options(${target_name} PRIVATE /W4)
        if(LOCALROUTE_WERROR)
            target_compile_options(${target_name} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra)
        if(LOCALROUTE_WERROR)
            target_compile_options(${target_name} PRIVATE -Werror)
        endif()
    endif()
endfunction()

find_package(Threads REQUIRED)

add_library(local_router STATIC
    src/lazy_hanan_a_star_solver.cc
    src/local_orthogonal_router.cc
    src/route_segment_editor.cc
    src/solder_joints.cc
    src/svg_exporter.cc
    src/channel_nudger.cc
    src/async_local_router.cc
    src/layered_layout.cc
    src/layered_layering.cc
    src/layered_placement.cc
    src/layered_channel_router.cc
    src/electrical_placement_solvers.cc
    src/electrical_steiner_net.cc
    src/electrical_net_routing.cc
    src/electrical_track_a_ladder.cc
    src/electrical_track_b_pivot.cc
    src/electrical_post_placement.cc
    src/electrical_layout.cc
    src/busbar_sld_substation.cc
    src/busbar_sld_pins.cc
    src/busbar_sld_ring_grid.cc
    src/busbar_sld_layout.cc
    src/hybrid_layout_coordinator.cc
    src/hybrid_layout_control_zone.cc
    src/hybrid_layout_corridor.cc
    src/topology_generator.cc
)
target_include_directories(local_router PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(local_router PUBLIC Threads::Threads)
localroute_enable_warnings(local_router)

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_core/CMakeLists.txt")
    add_subdirectory(modules/canvas_core)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_render/CMakeLists.txt")
    add_subdirectory(modules/canvas_render)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_interaction/CMakeLists.txt")
    add_subdirectory(modules/canvas_interaction)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_widgets/CMakeLists.txt")
    add_subdirectory(modules/canvas_widgets)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/apps/canvas_app/CMakeLists.txt")
    add_subdirectory(apps/canvas_app)
endif()

if(LOCALROUTE_BUILD_TESTS)
    enable_testing()
    add_executable(test_unit
        tests/local_router_test.cc
        tests/local_router_routing_test.cc
        tests/local_router_layered_test.cc
        tests/local_router_electrical_test.cc
        tests/local_router_busbar_test.cc
    )
    target_link_libraries(test_unit PRIVATE local_router)
    localroute_enable_warnings(test_unit)
    foreach(t
        SpatialGridBasic
        DirtyOnlyNoRerouteOnOverlap
        LocalObstacleAvoidance
        AdaptiveWindowExpansion
        OverlappingBlocksFallback
        ParallelColdStartDeterminism
        FastReuseAndNoThirdPartyReroute
        AsyncDiscardsStaleResults
        LazyHananAStarBoundaryCases
        ChannelNudgingParallelBundle
        ChannelNudgingCascadeAndNoHook
        NarrowGapObstacleAvoidance
        SolderJointDetection
        ManualSegmentDragAndPreserve
        AutoRouteSelectedLines
        WireCongestionSoftPenalty
        UpdateBlockPinsPreservesValidWires
        AsyncIncrementalTopoFifoOrder
        AsyncSelectiveMoveKeepsInternalRouteRigid
        AsyncViewportPriorityNudge
        SharedTrunkSegmentDragNoNeighborPush
        ChannelNudgingElasticSpacing
        RouteStateMachineAndNudgeShrink
        AsyncRestorePendingRouteConverges
        AsyncLargeBatchZeroDisturbance
        AsyncNudgeSyncBackAndPriorityRace
        SameBlockSelfLoopWithBuffer
        ExportRegionToSvgUtf8Path
        RestoreRouteEndpointValidation
        SpatialGridCrossRegionDuplicateCheck
        NarrowGapThirdPartyMonotonic
        ManualLPatchNoFoldBack
        MoveSegmentRejectsPending
        ManualDragEdgeCases
        GeometryDefenseCases
        ChannelNudgingHorizontalAxis
        ChannelNudgingMultiClusterSimplify
        ChannelNudgingRollbackSafety
        ChannelNudgingBalancedCrossingSafety
        ChannelNudgingLargeBatchAndBandBoundary
        AsyncStaleReadyKeepsManualRoute
        AsyncTailNudgeNoStall
        AsyncRemovePinAndException
        AutoRouteKeepsNeighborsUntouched
        PinStubLeadInAndGracefulFallback
        MinDstStubArrowClearance
        TightCorridorNudgeAndDetour
        LayeredLayoutFeedbackAndFlipped
        LayeredLayoutSourcePullAndLeftPin
        LayeredLayoutSelfLoopAndLocked
        LayeredLayoutUniqueNetKeyCorridor
        LayeredLayoutPortCrossingReduction
        LayeredLayoutAreaGroupingAndFallback
        LayeredLayoutDeterminismAndBudget
        RouteAllResetAndAsyncLayoutBatch
        LayeredLayoutSharedNetDummiesAndGlobalBus
        LayeredLayoutCorridorRoutingZeroCollision
        LayeredLayoutScale10kCorridorSpeed
        AsyncLayeredLayoutZeroCloneAndUndo
        LayeredLayoutNetworkSimplexAuxChains
        LayeredLayoutBrandesKopfStraightTrunk
        LayeredLayoutFeedbackFlipAndCoupledGuard
        LayeredLayoutNorthSouthPortsAndMentalMap
        LayeredLayoutFixedObstacleTwoTier
        LayeredLayoutNestedAreasAndEdgeLabels
        LayeredLayoutQualityGate
        ControlSystemTopologyWiringAndAutoArrange
        LayeredLayoutDeepNestedAreaFlatten
        LayeredLayoutStrictWeakOrderingAndIdCollision
        LayeredLayoutSerialFeedbackAndEdgeCases
        AsyncLayoutBatchContracts
        LayeredLayoutCorridorHcgAndNsPorts
        ElectricalAutoLayoutPureControlZeroRegression
        ElectricalEquipotentialNetUnionFindAndRailDetection
        ElectricalHvwRsmtStaggeredThreeWayTJunctions
        ElectricalObstacleFallbackAndRouteMethodCommit
        ElectricalMultiPhysicsDomainGuardrail
        ElectricalHybridLayoutPerEdgeRouteMethodAndNoPhysicalFlip
        ElectricalShortArmStaggeredTAndSelfIntersectionReject
        ElectricalAllLockedSelfLoopAndLargeFanoutFallback
        ElectricalThermalAndTwoPhaseDomainIsolation
        ElectricalPhaseE1BoostConverterLadder
        ElectricalPhaseE1IsolationIslandAndHBridge
        ElectricalPhaseE1Scale5kPivotStressPerformance
        ElectricalPhaseE1OrientationOptimization8State
        ElectricalPhaseE1NonElectricalTrackBIsolation
        ElectricalPhaseE1PaddedOverlapAndLargeCoords
        LayeredLayoutRtlMirrorAndLtrZeroRegression
        HybridLayoutClosedLoopRtlAndCorridor
        HybridLayoutOpenLoopBoostExcitationDocking
        ElectricalThreePhaseBundleOrderPreserving
        AutoLayoutEndToEndNetlistInvariance
        HybridLayoutNestedAreaAndLockedBlocksAvoidance
        HybridLayoutDenseCrossDomainCorridorNoCollinearOverlap
        ElectricalBoostVerticalShuntSourceAndHybridDocking
        ElectricalEquipotentialSolderJoints
        HybridDockingAvoidsPhysicalBusAndBfsReachableRtl
        ChannelNudgerPhysicalEquipotentialNetSharedBus
        ElectricalBoostNoGndSymmetricShuntsAndLabelClearance
        LayeredLayoutFeedbackChainStraightAlignment
        BusbarSldIeee9BusWithFault
        BusbarSldAcyclicTreeNetwork
        BusbarSldFourNodeCycleAndDoubleCircuit
        BusbarSldExceedsMaxBusesFallback
        BusbarSldContractsResizeSlideLock
        BusbarSldHybridControlLoop
        BusbarSldSubstation32Bay
        BusbarSldDoubleBusbarWithCoupler
        BusbarSldMode2NegativeGuards
        BusbarSldMode2ContractsAndMultiTap
        BusbarSldProvincialGrid3kAnd5kPerformance
        BusbarSldHybridExciterGovernorProtection
        VpscMinOverlapAxisAspectRatio
        SolveOneCappedWindowEarlyExitAndPass3
        AutoRouteConnectorsParallelDeterministic
        BusbarSldMode2IsolationBarrierAndMode3VoltageTiering
        Mode3GeneralTopologiesDigCola
        TrackBChainContractionAndHubPortReassign
        ElectricalTrackBSubstationChainAndPinCollinearSnap
        ElectricalTwoPinSameSideStaggerNoCollinearOverlap
        ChannelNudgerSubClusterTightFallback
        AsyncMoveUnknownConnDoesNotLivelock
        RtlLayeredLayoutSwapsBoundaryPinFlags
        GenerateTopologySmallNNoDivideByZero
        SpatialGridUpdateOverflowBucket
        AutoRouteConnectorsSnapshotConsistencyAcrossThreshold
        ExportRegionToSvgDeterministicOrder
        AsyncWorkerExceptionConsumedAndRecovers
        AsyncParallelColdStartValidAndDeterministic
        AsyncParallelChurnStressNoDeadlockOrCorrupt
        AsyncParallelCancelAndRestartCleanRecovery
        ValidateRouteRejectsSelfIntersection
        ElectricalEdgeLabelWidthSpacing
        ElectricalTrackBParallelTwinHorizontalSpread
        ElectricalIsolatedConverterSegmentedLadder
        BusbarSldLongEdgePinsOnly
    )
        add_test(NAME local.${t} COMMAND test_unit ${t})
    endforeach()

    add_executable(bench_large_scale tests/bench_large_scale.cc)
    target_link_libraries(bench_large_scale PRIVATE local_router)
    localroute_enable_warnings(bench_large_scale)

    if(TARGET canvas_core)
        add_executable(test_canvas_core tests/core/canvas_core_test.cc)
        target_link_libraries(test_canvas_core PRIVATE canvas_core)
        localroute_enable_warnings(test_canvas_core)
        add_test(NAME canvas.core COMMAND test_canvas_core)
    endif()

    if(TARGET canvas_render)
        add_executable(test_visual_golden tests/visual/visual_golden_test.cc)
        target_link_libraries(test_visual_golden PRIVATE canvas_render)
        localroute_enable_warnings(test_visual_golden)
        add_test(NAME canvas.visual_golden COMMAND test_visual_golden)
        set_tests_properties(canvas.visual_golden PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
    endif()

    if(TARGET canvas_interaction)
        add_executable(test_canvas_interaction
            tests/interaction/canvas_test_driver.h
            tests/interaction/canvas_test_driver.cc
            tests/interaction/canvas_interaction_test.cc
        )
        target_link_libraries(test_canvas_interaction PRIVATE canvas_interaction)
        localroute_enable_warnings(test_canvas_interaction)
        add_test(NAME canvas.interaction COMMAND test_canvas_interaction)
        set_tests_properties(canvas.interaction PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
    endif()

    if(TARGET canvas_widgets)
        add_executable(test_canvas_ui
            tests/ui/canvas_test_peer.cc
            tests/ui/ui_test_runner.cc
            tests/ui/ui_test_interactions.cc
            tests/ui/ui_test_layout_and_power.cc
            tests/ui/ui_test_batches12.cc
            tests/ui/ui_test_batch3.cc
        )
        target_link_libraries(test_canvas_ui PRIVATE canvas_widgets)
        localroute_enable_warnings(test_canvas_ui)
        add_test(NAME qt.ui_interactions COMMAND test_canvas_ui)
        set_tests_properties(qt.ui_interactions PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
        add_test(NAME qt.ui_interactions_hidpi COMMAND test_canvas_ui --hidpi=on)
        set_tests_properties(qt.ui_interactions_hidpi PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )

        add_executable(bench_canvas_smoke
            tests/bench/canvas_bench_runner.cc
            tests/ui/canvas_test_peer.cc
        )
        target_link_libraries(bench_canvas_smoke PRIVATE canvas_widgets)
        localroute_enable_warnings(bench_canvas_smoke)
    endif()

    if(WIN32 AND (MSVC OR CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC"))
        foreach(exe_target test_unit bench_large_scale test_canvas_core test_visual_golden test_canvas_interaction test_canvas_ui bench_canvas_smoke)
            if(TARGET ${exe_target})
                target_link_options(${exe_target} PRIVATE "LINKER:/STACK:8388608")
            endif()
        endforeach()
    endif()

    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_EXECUTABLE)
        add_test(NAME repo.redlines
                 COMMAND ${Python3_EXECUTABLE}
                         ${PROJECT_SOURCE_DIR}/scripts/check_repo_redlines.py)
    endif()
endif()
