# Planning and Exploration

[Autonomy](../../README.md) · [Source Guide](../README.md)

Two processes use the same [motion planner](motion_planner.cpp).

- [exploration.cpp](exploration.cpp) selects goals from [frontiers](frontiers.cpp) along the boundary of free space. It returns to the map origin when the frontier list is empty.
- [motion_planner_server.cpp](motion_planner_server.cpp) receives goals from the web interface. A request can ask for a planned route or send the two endpoints directly.

The [distance grid](obstacle_distance_grid.cpp) assigns zero clearance to
unknown and occupied cells. [A*](astar.cpp) expands eight neighbors and
keeps the turns when converting a cell path to waypoints.

[astar_test.cpp](astar_test.cpp) uses course maps and start/goal pairs.
[grid_generator.cpp](grid_generator.cpp) and
[obstacle_distance_grid_test.cpp](obstacle_distance_grid_test.cpp) are
standalone sources outside the default CMake targets.
