#pragma once

#include <vector>

namespace ocsort_pc {

/// 矩形线性分配（最小化代价），返回每个行元素的列下标（-1=未分配）。
/// 与 Python 端 scipy.optimize.linear_sum_assignment 的矩形语义一致：
/// 匹配数 = min(行数, 列数)，不额外构造哑节点。
std::vector<int> LinearAssignment(
    const std::vector<std::vector<double>>& cost);

}  // namespace ocsort_pc
