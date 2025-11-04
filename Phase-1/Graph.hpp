struct Node {
    int id;
    double lat, lon;
    std::vector<std::string> pois;
};

struct Edge {
    int id;
    int u, v;
    double length;
    double average_time;
    std::vector<double> speed_profile;
    bool oneway;
    std::string road_type;
};


class Graph {
public:
    Graph(vector<Node> nodes, vector<Edge> edges);
    json shortest_path(const json &query);
    json knn(const json &query);
    json remove_edge(const json &query);
    json modify_edge(const json &query);
    json k_shortest_paths(const json &query);
    json approx_shortest_path(const json &query);
    json k_shortest_paths_heuristic(const json &query);

};
