/**
 * ELK C++ Port - Layered Layout Algorithm
 * Migration from org.eclipse.elk.alg.layered
 */

#ifndef ELK_LAYERED_HPP
#define ELK_LAYERED_HPP

#include "elk_lgraph.hpp"

namespace elk {

// Main entry point for layered layout (public API)
void layout(ElkGraph* graph);

// Internal: layered layout orchestration (matches Java ELK LayeredPhases)
// P1: Cycle Breaking - P2: Layering - P3: Node Ordering - P4: Placement - P5: Edge Routing
void layeredLayout(ElkGraph* graph, const LayoutOptions& options);

// P2: Layer assignment
void longestPathLayering(LGraph* lgraph);

// P3: Node ordering
// void crossingMinimization(LGraph* lgraph);  // TODO: extract from applyElkLayout

// P4: Node placement
void brandesKoepfPlace(LGraph* lgraph, const LayoutOptions& options);
void networkSimplexPlace(LGraph* lgraph, const LayoutOptions& options);

// P5: Edge routing  
void orthogonalRoute(ElkGraph* graph, const LayoutOptions& options);

} // namespace elk

#endif // ELK_LAYERED_HPP
