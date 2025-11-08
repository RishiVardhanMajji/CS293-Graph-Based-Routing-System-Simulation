#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <set> // For storing POIs and forbidden nodes
using namespace std;
// Assuming you have the nlohmann/json.hpp file in your include path
// Downloaded it from: https://github.com/nlohmann/json
#include "nlohmann/json.hpp"

// Using the nlohmann::json namespace for convenience
using json = nlohmann::json;

// Node: represents a single node in the graph
// Stores geographic location and points of interest (POIs).
struct Node {
    int id;
    double lat;
    double lon;
    vector<string> pois;

    // Default constructor
    Node() : id(-1), lat(0.0), lon(0.0) {}

    // Parameterized constructor 
    Node(int id, double lat, double lon, const std::vector<std::string>& pois)
        : id(id), lat(lat), lon(lon), pois(pois) {}
};


// Edge: represents a directed edge in the graph
// Stores all properties of a road as defined in the spec.
struct Edge {
    int id;
    int u;
    int v;
    double length;      
    double average_time; 
    vector<double> speed_profile; 
    bool oneway;         
    string road_type; 

    // Default constructor
    Edge() : id(-1),u(-1), v(-1), length(0.0), average_time(0.0), oneway(false) {}

    // Helper function to get travel time based on departure time
    // double getTravelTime(double depTimeSec = 0.0) const {
    //     if (!speedProfile.empty()) {
    //         // Calculate which 15-minute slot the departure time falls into
    //         int slot = static_cast<int>(depTimeSec / 900.0) % 96; // 900 seconds = 15 minutes
    //         double speed_ms = speedProfile[slot]; 
            
    //         // Avoid division by zero if speed is 0
    //         if (speed_ms > 0) {
    //             return len / speed_ms; // time = distance / speed
    //         } else {
    //             // Fallback to average_time if speed is 0 or non-positive
    //             return avgTime;
    //         }
    //     }
    //     // Fallback if speed_profile is missing or empty 
    //     return avgTime;
    // }
};


class Graph {
public:
    Graph(); // Default constructor
    Graph(vector<Node>& nodesVec, vector<Edge>& edgesVec);

    // --- Core Data Structures ---
    // unordered_map<int, Node> nodes;
    // unordered_map<int, std::vector<Edge>> adj;
    unordered_map<int, Edge> orgEdges; 
    unordered_set<int> remEdges;

    // --- For fast-index based storage ---
    int N = 0;
    vector<Node> nodesArr;
    unordered_map<int, int> idToIdx;
    vector<vector<Edge>> adjArr;

    // for edge position lookup:
    unordered_map<int,pair<int,int>> edgePos;
    unordered_map<int, bool> activeEdge;

    // --- Helper for Dynamic Updates (Phase 1) ---

    // /**
    //  * @struct EdgeLocation
    //  * @brief Helper struct to quickly find an edge in the adjacency list.
    //  */
    // struct EdgeLocation {
    //     int source_node_id;           // The 'u' node of the edge (u, v)
    //     std::list<Edge>::iterator it; // An iterator pointing to the Edge in adj[source_node_id]
    // };

    // /**
    //  * @brief Maps an edge ID to its location in the 'adj' adjacency list
    //  * for fast O(1) lookup and removal/modification.
    //  */
    // std::unordered_map<int, EdgeLocation> edge_id_lookup;


    // --- Phase 1: Query Implementation Methods ---

    json remove_edge(const json& query);

    json modify_edge(const json& query);

    json shortest_path(const json& query);

    json knn(const json& query);
    
    // --- Phase 2: Query Implementation Methods (Stubs) ---
 
    json k_shortest_paths(const json& query);
 
    json k_shortest_paths_heuristic(const json& query);

    json approx_shortest_path(const json& query);

    json delivery_scheduling(const json& query);

    
    // --- Private Helper Functions ---
    double euclDist(double lat1, double lon1, double lat2, double lon2);
    int findNearestNode(double lat, double lon);
};

#endif 