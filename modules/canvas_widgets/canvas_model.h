// Forwarding header exposing canvas_core model types in canvas_widgets.
// Re-exports CanvasModel, block/signal states, and annotation enums.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_MODEL_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_MODEL_H_

// Transitional Strangler-Fig forwarding header into canvas_core.
#include "canvas/core/canvas_model.h"

using canvas::core::BlockKind;
using canvas::core::BlockShape;
using canvas::core::BreakpointState;
using canvas::core::CanvasAnnotation;
using canvas::core::CanvasAnnotationKind;
using canvas::core::CanvasBlockState;
using canvas::core::CanvasDanglingSignal;
using canvas::core::CanvasModel;
using canvas::core::CanvasSignalState;
using canvas::core::HealingPair;
using canvas::core::HierarchyPage;
using canvas::core::IsInlineValueBlockKind;
using canvas::core::IsSemanticShowNameShape;
using canvas::core::NamePlacement;
using canvas::core::PhysicalDomain;
using canvas::core::PortElementLabel;
using canvas::core::PortLabelMode;
using canvas::core::PortValueState;
using canvas::core::PreviewBlock;
using canvas::core::SignalType;
using canvas::core::TraceState;
using canvas::core::Viewmark;

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_MODEL_H_
