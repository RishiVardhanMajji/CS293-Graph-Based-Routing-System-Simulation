#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <string>
#include <vector>
#include <list>
#include <unordered_map>
#include <set> // For storing POIs and forbidden nodes
using namespace std;
// Assuming you have the nlohmann/json.hpp file in your include path
// Downloaded it from: https://github.com/nlohmann/json
#include "json.hpp"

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
    int targetNodeID; // The 'v' in an edge (u, v)
    double len;      
    double avgTime; 
    vector<double> speedProfile; 
    bool oneway;         
    string roadType; 

    // Default constructor
    Edge() : id(-1), targetNodeID(-1), len(0.0), avgTime(0.0), oneway(false) {}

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

    void build_graph(const json& graph_json);

    //json handle_event(const json& event_json);

private:
    // --- Core Data Structures ---

    // Stores all Node objects, keyed by node ID for fast lookup.
    std::unordered_map<int, Node> nodes;
    std::unordered_map<int, std::list<Edge>> adj;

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

    /**
     * [cite_start]@brief Handles the "remove_edge" dynamic update. [cite: 170]
     * @param query The JSON query object.
     * @return A JSON object with "done": true.
     */
    json remove_edge(const json& query);

    /**
     * [cite_start]@brief Handles the "modify_edge" dynamic update. [cite: 180]
     * @param query The JSON query object.
     * @return A JSON object with "done": true.
     */
    json modify_edge(const json& query);

    /**
     * [cite_start]@brief Handles the "shortest_path" query. [cite: 192]
     * @param query The JSON query object.
     * @return A JSON object with the path, distance/time, and 'possible' flag.
     */
    json shortest_path(const json& query);

    /**
     * [cite_start]@brief Handles the "knn" query. [cite: 218]
     * @param query The JSON query object.
     * @return A JSON object with the list of k nearest node IDs.
     */
    json knn(const json& query);

    
    // --- Phase 2: Query Implementation Methods (Stubs) ---

    /**
     * [cite_start]@brief Handles the "k_shortest_paths" query (Exact). [cite: 236]
     */
    json k_shortest_paths(const json& query);

    /**
     * [cite_start]@brief Handles the "k_shortest_paths_heuristic" query. [cite: 255]
     */
    json k_shortest_paths_heuristic(const json& query);

    /**
     * [cite_start]@brief Handles the "approx_shortest_path" query. [cite: 276]
     */
    json approx_shortest_path(const json& query);


    // --- Phase 3: Query Implementation Methods (Stubs) ---

    /**
     * [cite_start]@brief Handles the delivery scheduling (TSP variant) query. [cite: 301]
     */
    json delivery_scheduling(const json& query);

    
    // --- Private Helper Functions ---
    double euclDist(double lat1, double lon1, double lat2, double lon2);
    int findNearestNode(double lat, double lon);
};

#endif // GRAPH_HPP