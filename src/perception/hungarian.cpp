#include "perception/hungarian.h"

#include <algorithm>
#include <cstddef>
#include <limits>

namespace drone::perception {
namespace {

/// 经典匈牙利算法（行数 <= 列数）。返回每行匹配的列下标。
/// 负代价整体平移为非负，复用最小化实现。
std::vector<int> HungarianRowsLeCols(
    const std::vector<std::vector<double>>& cost) {
    const int rows = static_cast<int>(cost.size());
    const int cols =
        rows > 0 ? static_cast<int>(cost.front().size()) : 0;
    std::vector<int> result(static_cast<std::size_t>(rows), -1);
    if (rows == 0 || cols == 0) {
        return result;
    }

    double min_cost = cost.front().front();
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            min_cost = std::min(min_cost, cost[i][j]);
        }
    }
    const double shift = min_cost < 0.0 ? -min_cost : 0.0;

    const double inf = std::numeric_limits<double>::max() / 4.0;
    std::vector<double> u(static_cast<std::size_t>(rows + 1), 0.0);
    std::vector<double> v(static_cast<std::size_t>(cols + 1), 0.0);
    std::vector<int> p(static_cast<std::size_t>(cols + 1), 0);
    std::vector<int> way(static_cast<std::size_t>(cols + 1), 0);

    for (int i = 1; i <= rows; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minv(static_cast<std::size_t>(cols + 1), inf);
        std::vector<char> used(static_cast<std::size_t>(cols + 1), 0);
        do {
            used[static_cast<std::size_t>(j0)] = 1;
            const int i0 = p[static_cast<std::size_t>(j0)];
            int j1 = 0;
            double delta = inf;
            for (int j = 1; j <= cols; ++j) {
                if (used[static_cast<std::size_t>(j)]) {
                    continue;
                }
                const double current =
                    (cost[static_cast<std::size_t>(i0 - 1)]
                         [static_cast<std::size_t>(j - 1)] +
                     shift) -
                    u[static_cast<std::size_t>(i0)] -
                    v[static_cast<std::size_t>(j)];
                if (current < minv[static_cast<std::size_t>(j)]) {
                    minv[static_cast<std::size_t>(j)] = current;
                    way[static_cast<std::size_t>(j)] = j0;
                }
                if (minv[static_cast<std::size_t>(j)] < delta) {
                    delta = minv[static_cast<std::size_t>(j)];
                    j1 = j;
                }
            }
            if (j1 == 0) {
                break;  // 数值异常时的防御退出
            }
            for (int j = 0; j <= cols; ++j) {
                if (used[static_cast<std::size_t>(j)]) {
                    u[static_cast<std::size_t>(p[static_cast<std::size_t>(j)])] += delta;
                    v[static_cast<std::size_t>(j)] -= delta;
                } else {
                    minv[static_cast<std::size_t>(j)] -= delta;
                }
            }
            j0 = j1;
        } while (p[static_cast<std::size_t>(j0)] != 0);
        do {
            const int j1 = way[static_cast<std::size_t>(j0)];
            p[static_cast<std::size_t>(j0)] =
                p[static_cast<std::size_t>(j1)];
            j0 = j1;
        } while (j0 != 0);
    }

    for (int j = 1; j <= cols; ++j) {
        if (p[static_cast<std::size_t>(j)] > 0) {
            result[static_cast<std::size_t>(p[static_cast<std::size_t>(j)] - 1)] = j - 1;
        }
    }
    return result;
}

}  // namespace

std::vector<int> LinearAssignment(
    const std::vector<std::vector<double>>& cost) {
    if (cost.empty()) {
        return {};
    }
    const int rows = static_cast<int>(cost.size());
    const int cols = static_cast<int>(cost.front().size());
    std::vector<int> result(static_cast<std::size_t>(rows), -1);
    if (cols == 0) {
        return result;
    }
    if (rows <= cols) {
        return HungarianRowsLeCols(cost);
    }

    // 行多于列：转置求解后再映射回原行/列。
    std::vector<std::vector<double>> transposed(
        static_cast<std::size_t>(cols),
        std::vector<double>(static_cast<std::size_t>(rows), 0.0));
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            transposed[static_cast<std::size_t>(j)]
                      [static_cast<std::size_t>(i)] =
                cost[static_cast<std::size_t>(i)]
                    [static_cast<std::size_t>(j)];
        }
    }
    const std::vector<int> assigned = HungarianRowsLeCols(transposed);
    for (int j = 0; j < cols; ++j) {
        if (assigned[static_cast<std::size_t>(j)] >= 0) {
            result[static_cast<std::size_t>(assigned[static_cast<std::size_t>(j)])] = j;
        }
    }
    return result;
}

}  // namespace drone::perception
