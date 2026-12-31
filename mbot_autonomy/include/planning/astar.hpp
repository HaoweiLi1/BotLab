#ifndef PLANNING_ASTAR_HPP
#define PLANNING_ASTAR_HPP

#include <mbot_lcm_msgs/path2D_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <planning/obstacle_distance_grid.hpp>
#include <utils/grid_utils.hpp>
#include <queue>

typedef Point<int> cell_t;

struct Node {
    double h_cost;
    double g_cost;
    Node* parent;
    cell_t cell;
    Node(int a, int b) : h_cost(1.0E16), g_cost(1.0E16), parent(NULL), cell(a, b) {}

    double f_cost(void) const { return g_cost + h_cost; }
    bool operator==(const Node& rhs) const { return (cell == rhs.cell); }
};

struct Compare_Node {
    bool operator()(Node* n1, Node* n2) {
        if (n1->f_cost() == n2->f_cost()) {
            return n1->h_cost > n2->h_cost;
        } else
            return (n1->f_cost() > n2->f_cost());
    }
};

struct PriorityQueue {
    std::priority_queue<Node*, std::vector<Node*>, Compare_Node> Q;
    std::vector<Node*> elements;

    bool empty() { return Q.empty(); }

    bool is_member(Node* n) {
        for (auto&& node : elements) {
            if (*n == *node) return true;
        }
        return false;
    }

    Node* get_member(Node* n) {
        for (auto&& node : elements) {
            if (*n == *node) return node;
        }
        return NULL;
    }

    Node* pop() {
        Node* n = Q.top();
        Q.pop();
        int idx = -1;

        for (unsigned i = 0; i < elements.size(); i++) {
            if (*elements[i] == *n) {
                idx = i;
                break;
            }
        }
        elements.erase(elements.begin() + idx);
        return n;
    }

    void push(Node* n) {
        Q.push(n);
        elements.push_back(n);
    }
};

class ObstacleDistanceGrid;

// Distances are in metres. The exponent controls the cost of approaching obstacles.
struct SearchParams {
    double minDistanceToObstacle;

    double maxDistanceWithCost;

    double distanceCostExponent;
};

double h_cost(Node* from, Node* goal, const ObstacleDistanceGrid& distances);
double g_cost(Node* from, Node* goal, const ObstacleDistanceGrid& distances, const SearchParams& params);
std::vector<Node*> expand_node(Node* node, const ObstacleDistanceGrid& distances,
                               const SearchParams& params);
std::vector<Node*> extract_node_path(Node* goal_node, Node* start_node);

std::vector<mbot_lcm_msgs::pose2D_t> extract_pose_path(std::vector<Node*> nodes,
                                                       const ObstacleDistanceGrid& distances);
std::vector<Node*> prune_node_path(std::vector<Node*> nodePath);
bool is_in_list(Node* node, std::vector<Node*> list);
Node* get_from_list(Node* node, std::vector<Node*> list);
std::vector<mbot_lcm_msgs::pose2D_t> prune_pose_path(std::vector<mbot_lcm_msgs::pose2D_t> path);

// Keep the start cell, turns and exact goal pose. A failed search returns an empty path.
mbot_lcm_msgs::path2D_t search_for_path(mbot_lcm_msgs::pose2D_t start, mbot_lcm_msgs::pose2D_t goal,
                                        const ObstacleDistanceGrid& distances,
                                        const SearchParams& params);

#endif
