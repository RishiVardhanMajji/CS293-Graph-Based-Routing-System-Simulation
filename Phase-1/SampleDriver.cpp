#include <bits/stdc++.h>
#include <iomanip>
#include "json.hpp"
#include "graph.hpp"

using json = nlohmann::json;
using namespace std;


int main(int argc,char** argv){
    if( argc<4){
        cerr << "Usage: ./phase <graph.json> <queries.json> <output.json>" << "\n";
        return 1;
    }
    string graph_file= argv[1];
    string queries_file= argv[2];
    string output_file= argv[3];

    ifstream GIn(graph_file);
    ifstream QIn(queries_file);

    json graph_json;
    json queries_json;

    GIn >> graph_json;
    QIn >> queries_json;

    cout << "Loaded graph with " << graph_json["meta"]["nodes"] << " nodes and " << graph_json["edges"].size() << " edges" << "\n";
    cout << "Loaded " << queries_json["events"].size() << " queries" << "\n";

    //Extract nodes
    vector<Node> nodes;
    for(const auto &x:graph_json["nodes"]){
        Node N;
        N.id= x.value("id",-1);
        N.lat= x.value("lat",0.0);
        N.lon= x.value("lon",0.0);

        if(x.contains("pois")){
            for(string a: x["pois"]){
                N.pois.push_back(a);
            }
        }
        nodes.push_back(N);
    }

    //Exract edges
    vector<Edge>edges;
    for(const auto &x:graph_json["edges"]){
        Edge E;
        E.id= x.value("id",-1);
        E.u= x.value("u",-1);
        E.v = x.value("v",-1);
        E.length= x.value("length",0.0);
        E.average_time= x.value("average_time",0.0);
        E.oneway= x.value("oneway",false);
        E.road_type= x.value("road_type", "");
        if(x.contains("speed_profile")){
            for(double a: x["speed_profile"]){
                E.speed_profile.push_back(a);
            }
        }
        edges.push_back(E);
    }

    //Build adjacency list
    vector<vector<pair<int,double>>>Adj(nodes.size());
    for(auto &x: edges){
        Adj[x.u].push_back({x.v,x.length});
        if(!x.oneway)Adj[x.v].push_back({x.u,x.length});
    }
    
    Graph G(nodes,edges);
    
    json output= json::array();
    for(const auto &x: queries_json["events"]){
        string query= x["type"];
        json result;

        auto start = chrono::high_resolution_clock::now();

        //Phase-1
        if(query=="remove_edge")result= G.remove_edge(x);
        else if(query=="modify_edge") result= G.modify_edge(x);
        else if(query=="shortest_path") result= G.shortest_path(x);
        else if(query=="knn")result= G.knn(x);

        //Phase-2
        else if(query=="k_shortest_paths")result= G.k_shortest_paths(x);
        else if(query=="k_shortest_paths_heuristic")result= G.k_shortest_paths_heuristic(x);
        else if(query=="approx_shortest_path") result= G.approx_shortest_path(x);

        auto end = chrono::high_resolution_clock::now();
        int ms = chrono::duration_cast<chrono::milliseconds>(end - start).count();
        result["processing_time"] = ms;
        output.push_back(result);
    }
    json final_output;
    final_output["meta"]=queries_json["meta"];
    final_output["results"]=output;
    ofstream fout(output_file);
    fout<< setw(2) << final_output<< endl;
}