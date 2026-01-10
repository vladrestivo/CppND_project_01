#include "route_planner.h"
#include <algorithm>

RoutePlanner::RoutePlanner(RouteModel &model, float start_x, float start_y, float end_x, float end_y): m_Model(model) {
    // Convert inputs to percentage:
    start_x *= 0.01;
    start_y *= 0.01;
    end_x *= 0.01;
    end_y *= 0.01;

    // TODO 2: Use the m_Model.FindClosestNode method to find the closest nodes to the starting and ending coordinates.
    // Store the nodes you find in the RoutePlanner's start_node and end_node attributes.
    start_node = &m_Model.FindClosestNode(start_x, start_y);
    end_node = &m_Model.FindClosestNode(end_x, end_y);
}


// TODO 3: Implement the CalculateHValue method.
// Tips:
// - You can use the distance to the end_node for the h value.
// - Node objects have a distance method to determine the distance to another node.
float RoutePlanner::CalculateHValue(RouteModel::Node const *node) {
  return node->distance(*end_node);
}


// TODO 4: Complete the AddNeighbors method to expand the current node by adding all unvisited neighbors to the open list.
// Tips:
// - Use the FindNeighbors() method of the current_node to populate current_node.neighbors vector with all the neighbors.
// - For each node in current_node.neighbors, set the parent, the h_value, the g_value. 
// - Use CalculateHValue below to implement the h-Value calculation.
// - For each node in current_node.neighbors, add the neighbor to open_list and set the node's visited attribute to true.

void RoutePlanner::AddNeighbors(RouteModel::Node *current_node) {
  current_node->FindNeighbors();
  for(RouteModel::Node *neighbor_node : current_node->neighbors) {
    if (!neighbor_node->visited) {
      neighbor_node->parent = current_node;
      neighbor_node->h_value = CalculateHValue(neighbor_node);
      neighbor_node->g_value = current_node->g_value + neighbor_node->distance(*current_node);
      neighbor_node->visited = true;
      open_list.push_back(neighbor_node);
    }
  }
}


// TODO 5: Complete the NextNode method to sort the open list and return the next node.
// Tips:
// - Sort the open_list according to the sum of the h value and g value.
// - Create a pointer to the node in the list with the lowest sum.
// - Remove that node from the open_list.
// - Return the pointer.

RouteModel::Node *RoutePlanner::NextNode() {
  // std::sort node
  // comparator function to std::sort returns true if
  // first argument (node a.f_value) is ordered before the second
  // (node b.f_valiue). Sice we are using pop_back the sorting
  // orser (and therefore logic) must be reversed
  RouteModel::Node *lowest = nullptr;
  if (!open_list.empty()) {
    std::sort(
        open_list.begin(),
        open_list.end(),
        [](RouteModel::Node* a, RouteModel::Node* b){return (a->g_value + a->h_value) > (b->g_value + b->h_value);}
    );
   
    lowest = open_list.back();
    open_list.pop_back();

  }
  return lowest;
}


// TODO 6: Complete the ConstructFinalPath method to return the final path found from your A* search.
// Tips:
// - This method should take the current (final) node as an argument and iteratively follow the 
//   chain of parents of nodes until the starting node is found.
// - For each node in the chain, add the distance from the node to its parent to the distance variable.
// - The returned vector should be in the correct order: the start node should be the first element
//   of the vector, the end node should be the last element.

std::vector<RouteModel::Node> RoutePlanner::ConstructFinalPath(RouteModel::Node *current_node) {
    // Create path_found vector
    distance = 0.0f;
    std::vector<RouteModel::Node> path_found;
    RouteModel::Node *node_to_process = current_node;
    
    while (node_to_process != start_node){
      //calculate and add distance
      if(node_to_process->parent == nullptr){
        break;
      }
      else {
        distance += node_to_process->distance(*(node_to_process->parent));
        path_found.insert(path_found.begin(), *node_to_process);
        node_to_process = node_to_process->parent;
      }
    }
    //add last (start) node
    path_found.insert(path_found.begin(), *node_to_process);
    distance *= m_Model.MetricScale(); // Multiply the distance by the scale of the map to get meters.
    return path_found;
}


// TODO 7: Write the A* Search algorithm here.
// Tips:
// - Use the AddNeighbors method to add all of the neighbors of the current node to the open_list.
// - Use the NextNode() method to sort the open_list and return the next node.
// - When the search has reached the end_node, use the ConstructFinalPath method to return the final path that was found.
// - Store the final path in the m_Model.path attribute before the method exits. This path will then be displayed on the map tile.

void RoutePlanner::AStarSearch() {
    RouteModel::Node *current_node = start_node; 
    RouteModel::Node *next_node = nullptr; 
    std::vector<RouteModel::Node *> closed_nodes_vector;
    start_node->visited = true;

    while (current_node != end_node){
      closed_nodes_vector.push_back(current_node);
      AddNeighbors(current_node);
  
      bool node_is_closed = true;
      while (node_is_closed && open_list.size() > 0) {
        next_node = NextNode();
       
        for(RouteModel::Node* closed_node : closed_nodes_vector){
          if (next_node == closed_node){
            node_is_closed = true;
            break;
          }
          node_is_closed = false;
        }

        if (node_is_closed)
          continue;
      }

        current_node = next_node;
    }

    m_Model.path = ConstructFinalPath(current_node);
}
