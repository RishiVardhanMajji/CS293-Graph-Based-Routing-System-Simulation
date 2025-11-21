#include <nlohmann/json.hpp>
#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>
#include "inc/graph.hpp" 

using json = nlohmann::json;
using namespace std;

int main(int argc, char* argv[]) {
    if (argc != 4) {
        cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << endl;
        return 1;
    }

    // -------------------------------
    // 1. Read graph from first file
    // -------------------------------
    ifstream graph_file(argv[1]);
    if (!graph_file.is_open()) {
        cerr << "Failed to open " << argv[1] << endl;
        return 1;
    }

    json graph_json;
    try {
        graph_file >> graph_json;
    } catch (const exception& e) {
        cerr << "Error parsing graph JSON: " << e.what() << endl;
        return 1;
    }
    graph_file.close();

    // Use .value() for safety in case "meta" is missing
    cout << "Loaded graph with " << graph_json.value("meta", json::object()).value("nodes", 0) 
         << " nodes." << endl;

    // Extract nodes
    vector<Node> nodes;
    if (graph_json.contains("nodes")) {
        for (const auto &x : graph_json["nodes"]) {
            Node N;
            N.id = x.value("id", -1);
            N.lat = x.value("lat", 0.0);
            N.lon = x.value("lon", 0.0);
            if (x.contains("pois"))
                N.pois = x["pois"].get<vector<string>>();
            nodes.push_back(N);
        }
    }

    // Extract edges
    vector<Edge> edges;
    if (graph_json.contains("edges")) {
        for (const auto &x : graph_json["edges"]) {
            Edge E;
            E.id = x.value("id", -1);
            E.u = x.value("u", -1);
            E.v = x.value("v", -1);
            E.length = x.value("length", 0.0);
            E.average_time = x.value("average_time", 0.0);
            E.oneway = x.value("oneway", false);
            E.road_type = x.value("road_type", "");
            if (x.contains("speed_profile"))
                E.speed_profile = x["speed_profile"].get<vector<double>>();
            edges.push_back(E);
        }
    }

    // Initialize graph
    Graph G(nodes, edges);
    cout << "Graph initialized successfully.\n";

    // -------------------------------
    // 2. Read queries from second file
    // -------------------------------
    ifstream queries_file(argv[2]);
    if (!queries_file.is_open()) {
        cerr << "Failed to open " << argv[2] << endl;
        return 1;
    }

    json queries_json;
    try {
        queries_file >> queries_json;
    } catch (const exception& e) {
        cerr << "Error parsing queries JSON: " << e.what() << endl;
        return 1;
    }
    queries_file.close();

    json meta = queries_json.value("meta", json::object());
    vector<json> results;

    if (queries_json.contains("events")) {
        cout << "Loaded " << queries_json["events"].size() << " queries.\n";
    }

    // -------------------------------
    // 3. Process each query
    // -------------------------------
    if (queries_json.contains("events")) {
        int count = 0;
        for (const auto& query : queries_json["events"]) {
            // CRITICAL UPDATE: Try-Catch block to prevent crashes on single bad queries
            try {
                string query_type = query.value("type", "");
                int q_id = query.value("id", -1);

                auto start_time = chrono::high_resolution_clock::now();
                json result;

                // Phase 1 Queries
                if (query_type == "remove_edge") result = G.remove_edge(query);
                else if (query_type == "modify_edge") result = G.modify_edge(query);
                else if (query_type == "shortest_path") result = G.shortest_path(query);
                else if (query_type == "knn") result = G.knn(query);

                // Phase 2 Queries
                else if (query_type == "k_shortest_paths") result = G.k_shortest_paths(query);
                else if (query_type == "k_shortest_paths_heuristic") result = G.k_shortest_paths_heuristic(query);
                else if (query_type == "approx_shortest_path") result = G.approx_shortest_path(query);
                
                // Phase 3 Queries (ADDED)
                else if (query_type == "solve_delivery_scheduling") result = G.solve_delivery_scheduling(query);
                
                else {
                    result["id"] = q_id;
                    result["status"] = "error";
                    result["message"] = "Unknown query type: " + query_type;
                }

                // Add timing
                auto end_time = chrono::high_resolution_clock::now();
                result["processing_time_ms"] =
                    chrono::duration<double, milli>(end_time - start_time).count();

                results.push_back(result);

            } catch (const std::exception& e) {
                // Log error but continue processing other queries
                cerr << "CRASH AVOIDED on Query #" << count << ": " << e.what() << endl;
                json error_res;
                error_res["id"] = query.value("id", -1);
                error_res["error"] = string("Exception: ") + e.what();
                results.push_back(error_res);
            } catch (...) {
                cerr << "CRASH AVOIDED on Query #" << count << ": Unknown Error" << endl;
                json error_res;
                error_res["id"] = query.value("id", -1);
                error_res["error"] = "Unknown Exception";
                results.push_back(error_res);
            }
            count++;
        }
    }

    // -------------------------------
    // 4. Write output to third file
    // -------------------------------
    ofstream output_file(argv[3]);
    if (!output_file.is_open()) {
        cerr << "Failed to open " << argv[3] << " for writing" << endl;
        return 1;
    }

    json output;
    output["meta"] = meta;
    output["results"] = results;

    output_file << output.dump(4) << endl;
    output_file.close();

    cout << "Output written to " << argv[3] << endl;
    return 0;
}