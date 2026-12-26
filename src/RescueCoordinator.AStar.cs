// ============================================================================
// 文件：RescueCoordinator.AStar.cs
// 职责：无矩形全局 A* 寻路的数据结构与算法支撑：
//   - AstarNode     ：网格节点（全局像素坐标/实际代价 g/估计总代价 f/父节点/软代价）
//   - AstarOpenSet  ：按 f 排序的二叉最小堆（开放表，节点索引 + 懒删除）
//   - AstarSearch   ：一次单向 A* 搜索的状态（开放表 + 节点池 + 索引表）
//
// 搜索语义（与 RescueCoordinator.Routing.cs 的 FindGlobalDetour 配套）：
//   1) 节点坐标 (GridX, GridY) 是 0.5nm DEM 全局像素坐标（DemPixelsPerDegree
//      = 120），可向任意方向扩展，无预设矩形；
//   2) 启发式用 octile 距离（斜移合法，直移/斜移步长与移动代价一致），不含软代价；
//   3) 开放表按 f = g + h 排序，每步弹出 f 最小的节点；f 不参与任何剪枝；
//   4) 唯一资源上限是 DetourSearchNodeLimit（默认 200000）个已扩展节点：
//      从开放表取出的有效节点（非过期、未到预算）才算一次扩展；
//      目标节点被取出即成功；开放表耗尽或扩展满预算仍未找到目标则失败。
// ============================================================================

using System.Collections.Generic;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 网格节点：二维全局像素网格上的一个寻路状态（结构体，存放于节点池，
        // 开放表只保存池索引与优先级，避免每条边都分配对象）。
        //   GridX/GridY —— 0.5nm DEM 全局像素坐标（DemPixelsPerDegree=120，
        //                 允许负值：西经/南纬）；
        //   Cost        —— 起点到该节点的实际代价 g（直移 1 / 斜移 √2 + 软代价）；
        //   F           —— g + 启发式 h（octile 距离），开放堆排序键；
        //   ParentIndex —— 最优路径上的父节点在节点池中的索引（-1 = 无）；
        //   SoftCost    —— 该节点的贴岸软代价（像素化分级净空）。
        // ------------------------------------------------------------------
        private struct AstarNode
        {
            internal int GridX;
            internal int GridY;
            internal float Cost;
            internal float F;
            internal int ParentIndex;
            internal float SoftCost;
        }

        // ------------------------------------------------------------------
        // 开放表条目：节点池索引 + 入堆时的优先级。堆内保留过期条目，
        // 取出时用节点池版本号判断是否仍然有效（懒删除）。
        // ------------------------------------------------------------------
        private struct AstarOpenEntry
        {
            internal int NodeIndex;
            internal float F;

            internal AstarOpenEntry(int nodeIndex, float f)
            {
                NodeIndex = nodeIndex;
                F = f;
            }
        }

        // ------------------------------------------------------------------
        // 二叉最小堆（开放表）：按 F 升序的优先队列，节点条目懒删除。
        // 堆中可能残留过期的 (索引, F)，取出后由 AstarSearch.PopOpen 校验。
        // 实现为数组二叉堆：上浮/下沉均为 O(log n)。
        // ------------------------------------------------------------------
        private sealed class AstarOpenSet
        {
            private readonly List<AstarOpenEntry> items = new List<AstarOpenEntry>();

            internal int Count
            {
                get { return items.Count; }
            }

            /// <summary>入堆：追加到末尾后向上冒泡，保持堆序（父 F ≤ 子 F）。</summary>
            internal void Push(AstarOpenEntry entry)
            {
                items.Add(entry);
                int index = items.Count - 1;
                while (index > 0)
                {
                    int parent = (index - 1) / 2;
                    if (items[parent].F <= entry.F)
                    {
                        break;
                    }

                    items[index] = items[parent];
                    index = parent;
                }

                items[index] = entry;
            }

            /// <summary>弹出堆顶条目：末元素移到堆顶后向下沉降，保持堆序。</summary>
            internal AstarOpenEntry Pop()
            {
                AstarOpenEntry root = items[0];
                AstarOpenEntry last = items[items.Count - 1];
                items.RemoveAt(items.Count - 1);
                if (items.Count == 0)
                {
                    return root;
                }

                int index = 0;
                while (true)
                {
                    int left = index * 2 + 1;
                    if (left >= items.Count)
                    {
                        break;
                    }

                    int right = left + 1;
                    int child = right < items.Count && items[right].F < items[left].F ? right : left;
                    if (items[child].F >= last.F)
                    {
                        break;
                    }

                    items[index] = items[child];
                    index = child;
                }

                items[index] = last;
                return root;
            }
        }

        // ------------------------------------------------------------------
        // 一次单向 A* 搜索的状态：开放堆 + 节点池 + 索引表。
        //   Nodes      —— 节点池（List 追加，索引即指针，父链回溯用索引）；
        //   NodeIndex  —— (GridX, GridY) → 节点池索引（long 打包键）；
        //   GoalX/Y    —— 目标全局像素坐标（用于启发式与到达判定）。
        // 扩展预算计数（DetourSearchNodeLimit）由调用方 FindGlobalDetour 的
        // 局部变量承担，不存本对象。
        // ------------------------------------------------------------------
        private sealed class AstarSearch
        {
            internal readonly AstarOpenSet Open = new AstarOpenSet();
            internal readonly List<AstarNode> Nodes = new List<AstarNode>();
            internal readonly Dictionary<long, int> NodeIndex = new Dictionary<long, int>();
            internal int GoalX;
            internal int GoalY;
        }

        // ------------------------------------------------------------------
        // 世界网格坐标 → long 唯一键：两个有符号 int 打包，避免负坐标碰撞。
        // 高 32 位 = GridX，低 32 位 = GridY（按位或的 uint 语义）。
        // ------------------------------------------------------------------
        private static long WorldGridKey(int gridX, int gridY)
        {
            return ((long)gridX << 32) | (uint)gridY;
        }

        // ------------------------------------------------------------------
        // octile 启发式：|dx| 与 |dy| 的差值部分走斜移（√2），相同部分走
        // 直移（1），不高估真实代价（八邻域下可采纳）。不含软代价。
        // ------------------------------------------------------------------
        private static float OctileHeuristic(int fromX, int fromY, int goalX, int goalY)
        {
            int dx = Mathf.Abs(goalX - fromX);
            int dy = Mathf.Abs(goalY - fromY);
            float straight = Mathf.Abs(dx - dy);
            float diagonal = Mathf.Min(dx, dy);
            return straight + diagonal * 1.41421356f;
        }
    }
}
