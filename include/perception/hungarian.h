#pragma once

// =============================================================================
// hungarian.h —— 线性指派求解器（经典匈牙利算法，纯标准库）
//
// 自 oc_sort_pc/include/ocsort_pc/hungarian.h 移植至主工程。
// =============================================================================

#include <vector>

namespace drone::perception {

/// 求解最小化总代价的矩形矩阵线性指派。
/// 返回长度为 cost.size() 的数组：assignment[i] 为第 i 行匹配的列下标，未匹配为 -1。
std::vector<int> LinearAssignment(
    const std::vector<std::vector<double>>& cost);

}  // namespace drone::perception
