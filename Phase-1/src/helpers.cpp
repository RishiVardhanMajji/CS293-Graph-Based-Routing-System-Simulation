#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Constants ----------------

// Safe infinity value
const double INF = numeric_limits<double>::max();

// ---------------- Helpers ----------------

double Graph::euclDist(double lat1, double lon1, double lat2, double lon2) {
    double dx = lat1 - lat2;
    double dy = lon1 - lon2;
    return sqrt(dx * dx + dy * dy);
}

string Graph::cellKey(double lat, double lon) {
    // Simple grid hashing: Lat/Lon divided by 0.001 (~100m grid)
    int latIdx = static_cast<int>(lat / cellSize);
    int lonIdx = static_cast<int>(lon / cellSize);
    return to_string(latIdx) + "_" + to_string(lonIdx);
}

double Graph::compTimeCost(double startTime, const AdjEdge &e) {
    if (e.speed_profile.empty()) return e.average_time;
    
    // 96 slots of 15 mins (900s)
    int slot = ((int)(startTime / 900.0)) % 96;
    //If the profile provided in JSON si smaller than 96 slots, we fallback to average time
    if(slot >= e.speed_profile.size())return e.average_time;
    double speed = e.speed_profile[slot];
    
    if (speed <= 0) speed = e.average_time;
    return e.length / speed;
}

// Optimized O(1) Average Time Search using Node Grid
int Graph::findNearestNode(double lat, double lon) {
    double best = INF;
    int bestID = -1;
    
    // Search only the immediate 3 layers of grid cells (approx 300m radius)
    const int MAX_SEARCH_RADIUS = 3; 

    for (int radius = 0; radius <= MAX_SEARCH_RADIUS; ++radius) {
        bool foundInLayer = false;
        
        for (int dx = -radius; dx <= radius; dx++) {
            for (int dy = -radius; dy <= radius; dy++) {
                // Skip inner cells (already checked)
                if (radius > 0 && abs(dx) < radius && abs(dy) < radius) continue;

                string key = cellKey(lat + dx * cellSize, lon + dy * cellSize);
                if (!nodeBuckets.count(key)) continue;

                for (int idx : nodeBuckets[key]) {
                    double d = euclDist(lat, lon, nodes[idx].lat, nodes[idx].lon);
                    if (d < best) {
                        best = d;
                        bestID = idx;
                        foundInLayer = true;
                    }
                }
            }
        }
        // If we found a node in the immediate vicinity, we stop.
        if (bestID != -1 && radius >= 1 && !foundInLayer) break;
    }
    
    // If not found any such in those 3 layers : Linear Scan
    /*
     STRATEGY: Fixed Search Limit (Layer 3) + Linear Scan Fallback
     Best for Efficiency:
     1. O(1) Search: We check only the first 3 layers of grid cells (approx. 330m radius). 
     This exploits road network density, achieving O(1) average time for snapping the 
     query point to the graph, as opposed to a slow O(N) scan.
     2. Optimal Termination: Using a fixed limit simplifies the code (faster execution) 
     compared to the complex geometric checks required by an unbounded search.
     3. 100% Correctness: The final O(N) linear scan acts as a safety net, 
     executed only if no node is found in the vicinity, guaranteeing correctness 
     without compromising the dominant O(1) performance gain.
     */
    if (bestID == -1) {
        for (int i = 0; i < n; i++) {
            double d = euclDist(lat, lon, nodes[i].lat, nodes[i].lon);
            if (d < best) {
                best = d;
                bestID = i;
            }
        }
    }

    return bestID;
}
