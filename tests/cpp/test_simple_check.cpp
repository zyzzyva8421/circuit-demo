#include <iostream>
#include <fstream>
#include <cmath>
#include <thread>
#include <atomic>
#include <vector>
#include <algorithm>
#include <mutex>
#include "circuitgraph.h"
#include "netlistparser.h"

// Spatial index for O(1) node lookup - grid-based
struct SpatialIndex {
    double cellSize = 1000.0;  // 1mm cells
    std::map<std::pair<int,int>, std::vector<CNode*>> cells;
    double minX = 0, maxX = 0, minY = 0, maxY = 0;
    
    void build(const std::vector<CNode*>& nodes) {
        // Find bounds
        for (auto* n : nodes) {
            if (!n || n->data.type != CircuitNodeType::ModuleInstance) continue;
            minX = std::min(minX, n->x);
            minY = std::min(minY, n->y);
            maxX = std::max(maxX, n->x + n->width);
            maxY = std::max(maxY, n->y + n->height);
        }
        
        // Clear and rebuild cells
        cells.clear();
        for (auto* n : nodes) {
            if (!n || n->data.type != CircuitNodeType::ModuleInstance) continue;
            
            int cx0 = (int)((n->x - cellSize) / cellSize);
            int cy0 = (int)((n->y - cellSize) / cellSize);
            int cx1 = (int)((n->x + n->width + cellSize) / cellSize);
            int cy1 = (int)((n->y + n->height + cellSize) / cellSize);
            
            for (int cx = cx0; cx <= cx1; ++cx) {
                for (int cy = cy0; cy <= cy1; ++cy) {
                    cells[{cx, cy}].push_back(n);
                }
            }
        }
    }
    
    // Get candidate nodes for a given edge segment
    void candidatesForSegment(double x1, double y1, double x2, double y2, 
                           std::vector<CNode*>& out) const {
        double minX = std::min(x1, x2) - 1;
        double maxX = std::max(x1, x2) + 1;
        double minY = std::min(y1, y2) - 1;
        double maxY = std::max(y1, y2) + 1;
        
        int cx0 = (int)(minX / cellSize);
        int cy0 = (int)(minY / cellSize);
        int cx1 = (int)(maxX / cellSize);
        int cy1 = (int)(maxY / cellSize);
        
        std::set<CNode*> seen;
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                auto it = cells.find({cx, cy});
                if (it != cells.end()) {
                    for (auto* n : it->second) {
                        if (seen.insert(n).second) {
                            // Quick AABB check
                            if (n->x < maxX && n->x + n->width > minX &&
                                n->y < maxY && n->y + n->height > minY) {
                                out.push_back(n);
                            }
                        }
                    }
                }
            }
        }
    }
};

int main(int argc, char* argv[]) {
    CircuitGraph graph;
    std::string filename = (argc > 1) ? argv[1] : "testdata/netlists/1_2_yosys.v";
    
    std::cout << "Parsing: " << filename << "\n";
    Netlist netlist = NetlistParser::parse(filename);
    
    if (netlist.modules.empty()) {
        std::cerr << "Failed to parse modules\n";
        return 1;
    }
    
    std::string topModule = netlist.topModule;
    if (topModule.empty() && !netlist.modules.empty()) {
        topModule = netlist.modules.begin()->first;
    }
    
    std::cout << "Building graph for: " << topModule << "\n";
    graph.buildHierarchical(netlist, topModule);
    std::cout << "Nodes: " << graph.nodes.size() << "\n";
    std::cout << "Edges: " << graph.edges.size() << "\n";
    
    std::cout << "Applying layout...\n";
    graph.applyLayout();
    
    // Build spatial index for fast collision queries
    SpatialIndex index;
    index.build(graph.nodes);
    
    // Multi-threaded collision check using spatial index
    auto checkCollisionsMT = [&](double margin, int numThreads) -> int {
        std::atomic<int> count(0);
        
        auto checkEdgeRange = [&](int startIdx, int endIdx) {
            int localCount = 0;
            for (int eidx = startIdx; eidx < endIdx; ++eidx) {
                const auto* edge = graph.edges[eidx];
                if (edge->points.size() < 2) continue;
                
                // Get candidate nodes using spatial index
                std::vector<CNode*> candidates;
                for (size_t i = 0; i + 1 < edge->points.size(); ++i) {
                    const auto& p1 = edge->points[i];
                    const auto& p2 = edge->points[i + 1];
                    index.candidatesForSegment(p1.x(), p1.y(), p2.x(), p2.y(), candidates);
                }
                
                // Check collision with candidates
                for (auto* node : candidates) {
                    if (node == edge->source || node == edge->target) continue;
                    
                    double nx0 = node->x - margin;
                    double ny0 = node->y - margin;
                    double nx1 = node->x + node->width + margin;
                    double ny1 = node->y + node->height + margin;
                    
                    for (size_t i = 0; i + 1 < edge->points.size(); ++i) {
                        const auto& p1 = edge->points[i];
                        const auto& p2 = edge->points[i + 1];
                        
                        double minX = std::min(p1.x(), p2.x());
                        double maxX = std::max(p1.x(), p2.x());
                        double minY = std::min(p1.y(), p2.y());
                        double maxY = std::max(p1.y(), p2.y());
                        
                        if (!(maxX < nx0 || minX > nx1 || maxY < ny0 || minY > ny1)) {
                            localCount++;
                            break;
                        }
                    }
                }
            }
            count += localCount;
        };
        
        // Parallel edge processing
        int n = (int)graph.edges.size();
        int batch = (n + numThreads - 1) / numThreads;
        
        std::vector<std::thread> threads;
        threads.reserve(numThreads);
        for (int t = 0; t < numThreads; ++t) {
            int start = t * batch;
            int end = std::min(start + batch, n);
            if (start < n) {
                threads.emplace_back(checkEdgeRange, start, end);
            }
        }
        for (auto& th : threads) th.join();
        
        return count;
    };
    
    int collisionsWithMargin2 = checkCollisionsMT(2.0, 4);
    int collisionsWithMargin4 = checkCollisionsMT(4.0, 4);
    int collisionsWithMargin8 = checkCollisionsMT(8.0, 4);
    
    int collisionsWithMargin0 = checkCollisionsMT(0.0, 4);
    
    std::cout << "\nCollision check with different margins:\n";
    std::cout << "  Margin 0.0: " << collisionsWithMargin0 << " edges\n";
    std::cout << "  Margin 2.0: " << collisionsWithMargin2 << " edges\n";
    std::cout << "  Margin 4.0: " << collisionsWithMargin4 << " edges\n";
    std::cout << "  Margin 8.0: " << collisionsWithMargin8 << " edges\n";
    
    // Instance overlaps
    int instanceOverlaps = 0;
    for (size_t i = 0; i < graph.nodes.size(); ++i) {
        CNode* n1 = graph.nodes[i];
        if (n1->data.type != CircuitNodeType::ModuleInstance) continue;
        
        for (size_t j = i + 1; j < graph.nodes.size(); ++j) {
            CNode* n2 = graph.nodes[j];
            if (n2->data.type != CircuitNodeType::ModuleInstance) continue;
            
            bool overlap = !(n1->x + n1->width <= n2->x || 
                             n2->x + n2->width <= n1->x || 
                             n1->y + n1->height <= n2->y || 
                             n2->y + n2->height <= n1->y);
            if (overlap) instanceOverlaps++;
        }
    }
    
    std::cout << "\nInstance Overlaps: " << instanceOverlaps << "\n";
    
    if (instanceOverlaps > 0 || collisionsWithMargin0 > 0) {
        std::cout << "\n❌ Layout has issues\n";
        return 1;
    }
    std::cout << "\n✅ Layout is clean\n";
    return 0;
}
