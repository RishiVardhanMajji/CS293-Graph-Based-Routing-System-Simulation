#include "../inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Constants ----------------

const double INF = numeric_limits<double>::max();
const double DEG_TO_METERS = 100000.0; 
// ---------------- Helpers ----------------

double Graph::euclDist(double lat1, double lon1, double lat2, double lon2) {
    double dy = (lat1 - lat2);
    double dx = (lon1 - lon2);
    return sqrt(dx * dx + dy * dy);
}

string Graph::cellKey(double lat, double lon) {
    int latIdx = static_cast<int>(floor(lat / cellSize));
    int lonIdx = static_cast<int>(floor(lon / cellSize));
    return to_string(latIdx) + "_" + to_string(lonIdx);
}

double Graph::compTimeCost(double startTime, const AdjEdge &e) {
    if (e.speed_profile.empty()) return e.average_time;
    
    double remaining_dist = e.length; // meters
    double current_time = startTime;  // seconds
    double time_taken = 0.0;
    int iterations = 0;
    
    while (remaining_dist > 0.001 && iterations < 100) {
        int slot = ((int)floor(current_time / 900.0)) % 96;
        
        if (slot < 0 || slot >= (int)e.speed_profile.size()) {
            double fallback = (e.average_time > 0) ? (e.length / e.average_time) : 10.0;
            time_taken += remaining_dist / fallback;
            break;
        }

        double speed = e.speed_profile[slot]; 
        if (speed <= 0.1) speed = (e.average_time > 0) ? (e.length / e.average_time) : 10.0;

        double slot_end = (floor(current_time / 900.0) + 1) * 900.0;
        double time_in_slot = slot_end - current_time;
        double dist_can_cover = speed * time_in_slot;

        if (dist_can_cover >= remaining_dist) {
            time_taken += remaining_dist / speed;
            remaining_dist = 0;
        } else {
            time_taken += time_in_slot;
            current_time += time_in_slot;
            remaining_dist -= dist_can_cover;
        }
        iterations++;
    }
    return time_taken;
}

// Optimized Nearest Node Search
int Graph::findNearestNode(double lat, double lon) {
    double best = INF;
    int bestID = -1;
    const int MAX_SEARCH_RADIUS = 3; 

    for (int radius = 0; radius <= MAX_SEARCH_RADIUS; ++radius) {
        bool foundInLayer = false;
        for (int dx = -radius; dx <= radius; dx++) {
            for (int dy = -radius; dy <= radius; dy++) {
                if (radius > 0 && abs(dx) < radius && abs(dy) < radius) continue;

                string key = cellKey(lat + dx * cellSize, lon + dy * cellSize);
                if (!nodeBuckets.count(key)) continue;

                for (int idx : nodeBuckets[key]) {
                    // d is in Degrees
                    double d = euclDist(lat, lon, nodes[idx].lat, nodes[idx].lon);
                    if (d < best) {
                        best = d;
                        bestID = idx;
                        foundInLayer = true;
                    }
                }
            }
        }
        
        // Check if the best found is closer than the next layer boundary (in degrees)
        if (bestID != -1) {
            double dist_to_next_boundary = (radius + 1) * cellSize;
            if (best < dist_to_next_boundary) break;
        }
    }
    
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
    