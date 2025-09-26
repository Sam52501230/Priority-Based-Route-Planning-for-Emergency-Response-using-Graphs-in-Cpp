#include <iostream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <memory>
#include <algorithm>
#include <limits>
#include <cstdio>  // For FILE, fopen, fclose, etc.

// Forward declarations
class Graph;
class TrafficNetwork;
class EmergencyRoutePlanner;

// Node representing an intersection or point in the traffic network
struct Node {
    int id;
    double latitude;
    double longitude;
    std::string name;

    Node(int id, double lat, double lon, const std::string& name = "")
        : id(id), latitude(lat), longitude(lon), name(name) {}
};

// Edge representing a road segment with dynamic weights
struct Edge {
    int from;
    int to;
    double base_weight;  // Base travel time (minutes)
    double length;       // Distance in kilometers
    int lanes;
    double congestion_factor;  // Dynamic: 1.0 = normal, >1.0 = congested

    Edge(int from, int to, double weight, double len, int lanes = 2)
        : from(from), to(to), base_weight(weight), length(len), lanes(lanes), congestion_factor(1.0) {}

    double get_current_weight() const {
        return base_weight * congestion_factor;
    }
};

// A* algorithm node for pathfinding
struct AStarNode {
    int node_id;
    double g_cost;  // Cost from start
    double h_cost;  // Heuristic cost to goal
    double f_cost;  // Total cost (g + h)
    int parent_id;

    AStarNode(int id, double g, double h, int parent = -1)
        : node_id(id), g_cost(g), h_cost(h), f_cost(g + h), parent_id(parent) {}

    // For priority queue comparison
    bool operator>(const AStarNode& other) const {
        return f_cost > other.f_cost;
    }
};

// Graph class representing the traffic network
class Graph {
private:
    std::unordered_map<int, std::shared_ptr<Node>> nodes;
    std::unordered_map<int, std::vector<std::shared_ptr<Edge>>> adjacency_list;

public:
    void add_node(std::shared_ptr<Node> node) {
        nodes[node->id] = node;
        adjacency_list[node->id] = std::vector<std::shared_ptr<Edge>>();
    }

    void add_edge(std::shared_ptr<Edge> edge) {
        adjacency_list[edge->from].push_back(edge);
    }

    std::shared_ptr<Node> get_node(int id) const {
        auto it = nodes.find(id);
        return it != nodes.end() ? it->second : nullptr;
    }

    const std::vector<std::shared_ptr<Edge>>& get_edges_from(int node_id) const {
        static const std::vector<std::shared_ptr<Edge>> empty;
        auto it = adjacency_list.find(node_id);
        return it != adjacency_list.end() ? it->second : empty;
    }

    const std::unordered_map<int, std::shared_ptr<Node>>& get_all_nodes() const {
        return nodes;
    }

    bool contains_node(int node_id) const {
        return nodes.find(node_id) != nodes.end();
    }

    int get_node_count() const {
        return nodes.size();
    }
};

// Traffic network with dynamic scenario management
class TrafficNetwork {
private:
    std::unique_ptr<Graph> graph;
    std::unordered_map<int, double> emergency_priority; // Node priorities for emergencies

public:
    TrafficNetwork() : graph(std::make_unique<Graph>()) {}

    void add_node(int id, double lat, double lon, const std::string& name = "") {
        graph->add_node(std::make_shared<Node>(id, lat, lon, name));
    }

    void add_road(int from, int to, double travel_time, double distance, int lanes = 2) {
        auto edge = std::make_shared<Edge>(from, to, travel_time, distance, lanes);
        graph->add_edge(edge);

        // Add reverse edge for bidirectional roads
        auto reverse_edge = std::make_shared<Edge>(to, from, travel_time, distance, lanes);
        graph->add_edge(reverse_edge);
    }

    void set_emergency_priority(int node_id, double priority) {
        emergency_priority[node_id] = priority;
    }

    double get_priority(int node_id) const {
        auto it = emergency_priority.find(node_id);
        return it != emergency_priority.end() ? it->second : 1.0;
    }

    void simulate_traffic_congestion(int edge_from, int edge_to, double congestion_factor) {
        auto edges = graph->get_edges_from(edge_from);
        for (auto& edge : edges) {
            if (edge->to == edge_to) {
                edge->congestion_factor = congestion_factor;
                break;
            }
        }
    }

    void clear_congestion() {
        for (const auto& node_pair : graph->get_all_nodes()) {
            auto edges = graph->get_edges_from(node_pair.first);
            for (auto& edge : edges) {
                edge->congestion_factor = 1.0;
            }
        }
    }

    void display_network_info() const {
        std::cout << "\n=== Network Information ===" << std::endl;
        std::cout << "Total nodes: " << graph->get_node_count() << std::endl;
        std::cout << "Emergency priorities: " << emergency_priority.size() << std::endl;

        std::cout << "High-priority locations: ";
        for (const auto& priority : emergency_priority) {
            if (priority.second < 0.8) {
                std::cout << "Node " << priority.first << " ";
            }
        }
        std::cout << std::endl;
    }

    const Graph& get_graph() const { return *graph; }

    // Method to load network from file
    bool load_network_from_file(const std::string& filename) {
        FILE* file = fopen(filename.c_str(), "r");
        if (!file) {
            std::cerr << "Error: Cannot open file " << filename << std::endl;
            return false;
        }

        std::cout << "Loading network from " << filename << "..." << std::endl;

        int node_count, edge_count;
        fscanf(file, "%d %d", &node_count, &edge_count);

        // Load nodes
        for (int i = 0; i < node_count; ++i) {
            int id;
            double lat, lon;
            char name[100];
            fscanf(file, "%d %lf %lf %99s", &id, &lat, &lon, name);
            this->add_node(id, lat, lon, std::string(name));
        }

        // Load edges
        for (int i = 0; i < edge_count; ++i) {
            int from, to, lanes;
            double weight, length;
            fscanf(file, "%d %d %lf %lf %d", &from, &to, &weight, &length, &lanes);
            this->add_road(from, to, weight, length, lanes);
        }

        // Load priorities
        int priority_count;
        fscanf(file, "%d", &priority_count);
        for (int i = 0; i < priority_count; ++i) {
            int node_id;
            double priority;
            fscanf(file, "%d %lf", &node_id, &priority);
            this->set_emergency_priority(node_id, priority);
        }

        fclose(file);
        std::cout << "Network loaded successfully! " << node_count << " nodes, "
                  << edge_count << " edges, " << priority_count << " priorities." << std::endl;
        return true;
    }
};

// File Handler Class - Now only handles saving routes
class FileHandler {
public:
    static bool save_route_to_file(const std::vector<int>& route, double time, double distance,
                                  const std::string& filename) {
        FILE* file = fopen(filename.c_str(), "w");
        if (!file) {
            std::cerr << "Error: Cannot create file " << filename << std::endl;
            return false;
        }

        fprintf(file, "EMERGENCY ROUTE PLAN\n");
        fprintf(file, "=====================\n");
        fprintf(file, "Total Time: %.2f minutes\n", time);
        fprintf(file, "Total Distance: %.2f km\n", distance);
        fprintf(file, "Route: ");

        for (size_t i = 0; i < route.size(); ++i) {
            fprintf(file, "%d", route[i]);
            if (i < route.size() - 1) fprintf(file, " -> ");
        }
        fprintf(file, "\n\nNode Sequence:\n");

        for (int node_id : route) {
            fprintf(file, "Intersection %d\n", node_id);
        }

        fclose(file);
        std::cout << "Route saved to " << filename << std::endl;
        return true;
    }
};

// Haversine distance calculation for geographical coordinates
double calculate_heuristic(const Node& a, const Node& b) {
    double lat1 = a.latitude * M_PI / 180.0;
    double lon1 = a.longitude * M_PI / 180.0;
    double lat2 = b.latitude * M_PI / 180.0;
    double lon2 = b.longitude * M_PI / 180.0;

    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;

    double haversine = pow(sin(dlat / 2), 2) + cos(lat1) * cos(lat2) * pow(sin(dlon / 2), 2);
    double distance = 2 * 6371.0 * asin(sqrt(haversine)); // Earth radius in km

    // Convert to time estimate (assuming 60 km/h average speed)
    return (distance / 60.0) * 60; // Convert to minutes
}

// Emergency Route Planner using A* algorithm
class EmergencyRoutePlanner {
private:
    const TrafficNetwork& network;

public:
    // Delete copy constructor and assignment operator to prevent copying
    EmergencyRoutePlanner(const EmergencyRoutePlanner&) = delete;
    EmergencyRoutePlanner& operator=(const EmergencyRoutePlanner&) = delete;

    // Only allow construction with a network reference
    EmergencyRoutePlanner(const TrafficNetwork& net) : network(net) {}

    struct RouteResult {
        std::vector<int> path;
        double total_time;
        double total_distance;
        bool success;

        RouteResult() : total_time(0.0), total_distance(0.0), success(false) {}
    };

    RouteResult find_emergency_route(int start_id, int goal_id, bool use_priority = true) {
        RouteResult result;

        if (!network.get_graph().contains_node(start_id) ||
            !network.get_graph().contains_node(goal_id)) {
            std::cerr << "Error: Start or goal node not found in network." << std::endl;
            return result;
        }

        auto start_node = network.get_graph().get_node(start_id);
        auto goal_node = network.get_graph().get_node(goal_id);

        // Priority queue for A* algorithm
        std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open_set;

        // Tracking costs and paths
        std::unordered_map<int, double> g_costs;
        std::unordered_map<int, int> came_from;
        std::unordered_set<int> closed_set;

        // Initialize starting node
        double initial_h = calculate_heuristic(*start_node, *goal_node);
        open_set.push(AStarNode(start_id, 0.0, initial_h));
        g_costs[start_id] = 0.0;
        came_from[start_id] = -1;

        while (!open_set.empty()) {
            AStarNode current = open_set.top();
            open_set.pop();

            // Skip if we've found a better path to this node already
            if (closed_set.find(current.node_id) != closed_set.end()) {
                continue;
            }

            closed_set.insert(current.node_id);

            // Check if we reached the goal
            if (current.node_id == goal_id) {
                result.path = reconstruct_path(came_from, goal_id);
                result.total_time = current.g_cost;
                result.success = true;

                // Calculate total distance
                result.total_distance = calculate_route_distance(result.path);
                return result;
            }

            // Explore neighbors
            auto edges = network.get_graph().get_edges_from(current.node_id);
            for (const auto& edge : edges) {
                int neighbor_id = edge->to;

                if (closed_set.find(neighbor_id) != closed_set.end()) {
                    continue;
                }

                // Calculate tentative g cost
                double priority_weight = use_priority ? (1.0 - network.get_priority(neighbor_id)) : 0.0;
                double edge_cost = edge->get_current_weight() * (1.0 + priority_weight);
                double tentative_g = current.g_cost + edge_cost;

                // If this path to neighbor is better
                if (g_costs.find(neighbor_id) == g_costs.end() || tentative_g < g_costs[neighbor_id]) {
                    g_costs[neighbor_id] = tentative_g;
                    came_from[neighbor_id] = current.node_id;

                    auto neighbor_node = network.get_graph().get_node(neighbor_id);
                    double h_cost = calculate_heuristic(*neighbor_node, *goal_node);

                    open_set.push(AStarNode(neighbor_id, tentative_g, h_cost));
                }
            }
        }

        std::cerr << "Error: No path found from " << start_id << " to " << goal_id << std::endl;
        return result;
    }

private:
    std::vector<int> reconstruct_path(const std::unordered_map<int, int>& came_from, int current_id) {
        std::vector<int> path;

        while (current_id != -1) {
            path.push_back(current_id);
            auto it = came_from.find(current_id);
            current_id = (it != came_from.end()) ? it->second : -1;
        }

        std::reverse(path.begin(), path.end());
        return path;
    }

    double calculate_route_distance(const std::vector<int>& path) {
        double distance = 0.0;

        for (size_t i = 0; i < path.size() - 1; ++i) {
            auto edges = network.get_graph().get_edges_from(path[i]);
            for (const auto& edge : edges) {
                if (edge->to == path[i + 1]) {
                    distance += edge->length;
                    break;
                }
            }
        }

        return distance;
    }
};

// User Interface Functions
void display_menu() {
    std::cout << "\n=== Emergency Vehicle Routing System ===" << std::endl;
    std::cout << "1. Load network from file" << std::endl;
    std::cout << "2. Find emergency route" << std::endl;
    std::cout << "3. Simulate traffic congestion" << std::endl;
    std::cout << "4. Display network information" << std::endl;
    std::cout << "5. Save route to file" << std::endl;
    std::cout << "6. Exit" << std::endl;
    std::cout << "Choose an option (1-6): ";
}

void create_sample_data_file() {
    // Create a sample data file if it doesn't exist
    FILE* file = fopen("network_data.txt", "w");
    if (file) {
        fprintf(file, "10 11\n"); // 10 nodes, 11 edges

        // Nodes: id latitude longitude name
        fprintf(file, "1 40.71 -74.01 Hospital\n");
        fprintf(file, "2 40.72 -74.02 School\n");
        fprintf(file, "3 40.73 -74.03 Mall\n");
        fprintf(file, "4 40.74 -74.04 FireStation\n");
        fprintf(file, "5 40.75 -74.05 Police\n");
        fprintf(file, "6 40.76 -74.06 Residential\n");
        fprintf(file, "7 40.77 -74.07 Commercial\n");
        fprintf(file, "8 40.78 -74.08 Industrial\n");
        fprintf(file, "9 40.79 -74.09 Park\n");
        fprintf(file, "10 40.80 -74.10 Airport\n");

        // Edges: from to travel_time length lanes
        fprintf(file, "1 2 3.0 1.5 2\n");
        fprintf(file, "2 3 2.5 1.2 2\n");
        fprintf(file, "3 4 4.0 2.0 3\n");
        fprintf(file, "4 5 3.5 1.8 2\n");
        fprintf(file, "1 6 5.0 2.5 2\n");
        fprintf(file, "6 7 3.0 1.5 2\n");
        fprintf(file, "7 8 2.0 1.0 2\n");
        fprintf(file, "8 9 4.0 2.0 3\n");
        fprintf(file, "9 10 3.5 1.8 2\n");
        fprintf(file, "2 7 6.0 3.0 2\n");
        fprintf(file, "5 10 5.5 2.8 3\n");

        // Priorities: node_id priority (lower = higher priority)
        fprintf(file, "3\n");
        fprintf(file, "1 0.8\n");  // Hospital - high priority
        fprintf(file, "4 0.9\n");  // Fire station - high priority
        fprintf(file, "5 0.7\n");  // Police station - highest priority

        fclose(file);
        std::cout << "Sample data file 'network_data.txt' created successfully!" << std::endl;
    } else {
        std::cerr << "Error: Could not create sample data file!" << std::endl;
    }
}

// Main function with user interaction
int main() {
    TrafficNetwork network;
    EmergencyRoutePlanner* planner = nullptr; // Use pointer instead of object
    EmergencyRoutePlanner::RouteResult current_route;
    bool network_loaded = false;
    bool route_calculated = false;

    std::cout << "Emergency Vehicle Routing System Initialized!" << std::endl;
    create_sample_data_file();

    int choice;
    std::string filename;

    do {
        display_menu();
        std::cin >> choice;

        switch (choice) {
            case 1: {
                std::cout << "Enter filename (or press enter for 'network_data.txt'): ";
                std::cin.ignore();
                std::getline(std::cin, filename);
                if (filename.empty()) filename = "network_data.txt";

                network_loaded = network.load_network_from_file(filename);
                if (network_loaded) {
                    // Create new planner with the loaded network
                    if (planner != nullptr) {
                        delete planner;
                    }
                    planner = new EmergencyRoutePlanner(network);
                    std::cout << "Route planner initialized with loaded network." << std::endl;
                }
                break;
            }

            case 2: {
                if (!network_loaded || planner == nullptr) {
                    std::cout << "Please load a network first!" << std::endl;
                    break;
                }

                int start, goal;
                char use_priority;

                std::cout << "Enter start node ID: ";
                std::cin >> start;
                std::cout << "Enter goal node ID: ";
                std::cin >> goal;
                std::cout << "Use priority routing? (y/n): ";
                std::cin >> use_priority;

                current_route = planner->find_emergency_route(start, goal, (use_priority == 'y' || use_priority == 'Y'));

                if (current_route.success) {
                    route_calculated = true;
                    std::cout << "\n=== ROUTE FOUND ===" << std::endl;
                    std::cout << "Path: ";
                    for (size_t i = 0; i < current_route.path.size(); ++i) {
                        std::cout << current_route.path[i];
                        if (i < current_route.path.size() - 1) std::cout << " -> ";
                    }
                    std::cout << "\nTotal time: " << current_route.total_time << " minutes" << std::endl;
                    std::cout << "Total distance: " << current_route.total_distance << " km" << std::endl;
                }
                break;
            }

            case 3: {
                if (!network_loaded) {
                    std::cout << "Please load a network first!" << std::endl;
                    break;
                }

                int from, to;
                double congestion;

                std::cout << "Enter congested road (from to): ";
                std::cin >> from >> to;
                std::cout << "Enter congestion factor (e.g., 2.0 for 2x slower): ";
                std::cin >> congestion;

                network.simulate_traffic_congestion(from, to, congestion);
                std::cout << "Congestion simulated on road " << from << "->" << to << std::endl;
                break;
            }

            case 4: {
                if (!network_loaded) {
                    std::cout << "Please load a network first!" << std::endl;
                    break;
                }
                network.display_network_info();
                break;
            }

            case 5: {
                if (!route_calculated) {
                    std::cout << "No route calculated yet!" << std::endl;
                    break;
                }

                std::cout << "Enter filename to save route: ";
                std::cin >> filename;
                FileHandler::save_route_to_file(current_route.path, current_route.total_time,
                                              current_route.total_distance, filename);
                break;
            }

            case 6:
                std::cout << "Exiting Emergency Routing System. Stay safe!" << std::endl;
                break;

            default:
                std::cout << "Invalid option! Please choose 1-6." << std::endl;
        }

    } while (choice != 6);

    // Clean up
    if (planner != nullptr) {
        delete planner;
    }

    return 0;
}
