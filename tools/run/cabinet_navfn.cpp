// Run the same Nav2 NavFn A* planner on an offline OccupancyGrid.
// A subprocess keeps the optional ROS libraries out of the control process.
#include <nav2_navfn_planner/navfn.hpp>
#include <iostream>
#include <vector>

int main() {
    int w, h, start[2], goal[2];
    if (!(std::cin >> w >> h >> start[0] >> start[1] >> goal[0] >> goal[1])
        || w < 3 || h < 3 || w > 4096 || h > 4096) return 2;
    std::vector<unsigned char> grid(w * h);
    for (auto &cell : grid) {
        int value;
        if (!(std::cin >> value) || value < 0 || value > 255) return 2;
        cell = static_cast<unsigned char>(value);
    }
    for (auto p : {start, goal}) {
        if (p[0] < 1 || p[1] < 1 || p[0] >= w-1 || p[1] >= h-1 ||
            grid[p[1]*w+p[0]] >= 253) return 3;
    }
    nav2_navfn_planner::NavFn planner(w, h);
    planner.setCostmap(grid.data(), true, false);
    planner.setStart(start);
    planner.setGoal(goal);
    if (!planner.calcNavFnAstar([] { return false; })) return 4;
    const int n = planner.calcPath(4 * (w+h));
    if (n < 2) return 5;
    for (int i = 0; i < n; ++i)
        std::cout << planner.getPathX()[i] << " " << planner.getPathY()[i] << "\n";
}
