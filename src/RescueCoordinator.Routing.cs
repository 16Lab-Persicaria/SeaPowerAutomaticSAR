// ============================================================================
// 文件：RescueCoordinator.Routing.cs
// 职责：航线构建、水深/净空验证与绕陆寻路（无矩形全局 A*，像素化）。
//
// 派发流程（AssignNearestSunkVesselDistress → TryBuildDirectRoute /
// TryBuildDetourRouteNearBlockage）：
//   1. 直达：CheckSafeLine 沿 0.1 海里步长采样验证中心线水深；
//   2. 被挡：一次全局 A*（FindGlobalDetour），从单位当前位置直接寻到目标，
//      0.5nm DEM 像素网格、八邻域、无预设矩形边界，可向后/侧向/越过目标
//      探索；唯一资源上限 DetourSearchNodeLimit（200000）个已扩展像素；
//   3. 压点：SimplifyRoute 贪心删除可安全直连的中间点；
//   4. 验证：ValidateRoute 逐段净空验证（起点段只验水深）。
//
// 关键设计：搜索层节点用像素化分级净空（EvaluatePixelClearance，高度经
// 全局缓存），与 ValidateRoute 的真查净空规则档位一致，避免
// "贴障碍寻路→净空验证拒绝"的自相矛盾。
// ============================================================================

using System;
using System.Collections.Generic;
using SeaPower;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 航路安全检查结果（点/线/网格搜索共用）：
        //   Safe    —— 水深满足单位净空要求（或净空检查全部通过）；
        //   Blocked —— 水深不足/陆地/净空不足；
        //   Unknown —— 地形数据不可用（GetHeightAt 哨兵值 -9999 以下）。
        // ------------------------------------------------------------------
        private enum RouteCheckResult
        {
            Safe,
            Blocked,
            Unknown
        }

        // ------------------------------------------------------------------
        // 直达航线：验证单位当前位置 → 目标 的直线航段水深。
        // 安全则返回 [target] 单点路由，否则返回 Blocked/Unknown（blockage
        // 通过 out 参数给出首个受阻点，当前调用方未使用）。
        // ------------------------------------------------------------------
        private static RouteCheckResult TryBuildDirectRoute(ObjectBase unit, GeoPosition target, out List<GeoPosition> route)
        {
            route = null;
            GeoPosition blockage;
            RouteCheckResult result = CheckSafeLine(unit, unit.getGeoPosition(), target, out blockage);
            if (result == RouteCheckResult.Safe)
            {
                route = new List<GeoPosition> { target };
            }

            if (result == RouteCheckResult.Blocked)
            {
                // ROUTE-DIAG（临时诊断）：直达航段首个受阻点的位置与当地水深。
                // blockedIndex==0 意味着"单位自身位置"就被判浅水，会触发后续
                // 全局 A* 从起点无法扩展（起点即被判不可走）。
                float blockageHeight = TerrainUtils.GetHeightAt(blockage);
                float totalNm = DistanceBetweenGeoPositions(unit.getGeoPosition(), target) / 1852f;
                float blockageNm = DistanceBetweenGeoPositions(unit.getGeoPosition(), blockage) / 1852f;
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name
                    + " direct blocked at " + blockageNm.ToString("0.00") + "/" + totalNm.ToString("0.00")
                    + " nm from self, depth="
                    + (blockageHeight <= -9999f ? "unknown" : (-blockageHeight * UnityHeightToMeters).ToString("0.0") + "m")
                    + ", required=" + GetRequiredWaterDepthMeters(unit).ToString("0.0") + "m");
            }

            return result;
        }

        // ------------------------------------------------------------------
        // 绕行航线构建（直达被陆地/浅水阻挡时调用）：
        //   从单位当前位置到目标执行一次全局 A*（FindGlobalDetour），不做
        //   "找陆地段再分段绕"的中间拆分；成功后 SimplifyRoute 压点 +
        //   ValidateRoute 逐段验证。失败语义与直达一致：Blocked/Unknown
        //   交由派发层走 NoSafeTargetRoute 播报与跳过，不生成部分航路。
        // ------------------------------------------------------------------
        private static RouteCheckResult TryBuildDetourRouteNearBlockage(ObjectBase unit, GeoPosition target, out List<GeoPosition> route)
        {
            route = null;

            List<GeoPosition> gridRoute;
            RouteCheckResult gridResult = FindGlobalDetour(unit, unit.getGeoPosition(), target, out gridRoute);
            if (gridResult != RouteCheckResult.Safe)
            {
                // ROUTE-DIAG（临时诊断）：全局 A* 失败（Blocked/Unknown）。
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " detour blocked: global A* failed with " + gridResult + ".");
                return gridResult;
            }

            RouteCheckResult simplifyFailure;
            List<GeoPosition> fullRoute = SimplifyRoute(unit, gridRoute, out simplifyFailure);
            if (fullRoute == null)
            {
                // 压点补齐检查发现相邻航段不满足完整净空：原样传回该段性质
                // （Unknown 走地形等待，Blocked 走不可达）。
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " detour blocked: SimplifyRoute rejected an adjacent leg with " + simplifyFailure + ".");
                return simplifyFailure;
            }

            fullRoute = TrimRouteStart(unit, fullRoute);
            // 修复（0.10）：必须把生成的路由赋给 out 参数！此前漏写此行，
            // 返回 Safe 时 route 仍为 null，调用方 CommitRoute(null) 静默退出，
            // CurrentTarget 永不设置 → "Start 后不动"的根因（0.9 诊断定位）。
            route = fullRoute;
            RouteCheckResult validateResult = ValidateRoute(unit, fullRoute);
            if (validateResult != RouteCheckResult.Safe)
            {
                // ROUTE-DIAG（临时诊断）：整条绕行路由被最终验证拒绝
                // （净空/水深/Unknown），定位是哪一段、失败性质。
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " detour blocked: ValidateRoute rejected the generated route with " + validateResult
                    + " (routePoints=" + fullRoute.Count + ").");
            }

            return validateResult;
        }

        // ------------------------------------------------------------------
        // 像素坐标换算已统一在 Support.cs：
        //   GeoPositionToPixel(position, out ix, out iy) —— GeoPosition → 全局像素；
        //   PixelToGeoPosition(ix, iy) —— 全局像素 → GeoPosition。
        // 两者基于同一 0.5nm 全局像素网格（DemPixelsPerDegree=120），与
        // DemGridKey 同一坐标系，搜索层不再需要 origin 相对网格。
        // ------------------------------------------------------------------

        // ------------------------------------------------------------------
        // 无矩形全局 A*（绕行核心，像素化版）：
        //   起终点吸附到 0.5nm 全局像素后，在像素网格上做一次单向 A*；
        //   八邻域扩展、octile 代价/启发式，无预设矩形边界——可向任意方向
        //   探索（向后/侧向/越过目标再折返）。唯一资源上限是 DetourSearchNodeLimit
        //   （200000）个已扩展像素；启发式只决定出堆顺序，不做任何 f/距离剪枝。
        //   节点净空用像素化分级净空（EvaluatePixelClearance，整数环采样 +
        //   高度全局缓存），并按全局像素键做局部缓存；Unknown 视为不可走
        //   但记 unknown，全部邻居 Unknown 时返回 Unknown（保持地形等待语义）。
        // 返回：Safe（route 为路径）/ Blocked（无路/预算耗尽）/ Unknown。
        // ------------------------------------------------------------------
        private static RouteCheckResult FindGlobalDetour(ObjectBase unit, GeoPosition start, GeoPosition target, out List<GeoPosition> route)
        {
            route = null;
            int startX, startY, goalX, goalY;
            GeoPositionToPixel(start, out startX, out startY);
            GeoPositionToPixel(target, out goalX, out goalY);

            AstarSearch search = new AstarSearch { GoalX = goalX, GoalY = goalY };
            // 缓存键 = 全局像素 long 键；值 = (RouteCheckResult + 软代价) 打包。
            Dictionary<long, int> pointCache = new Dictionary<long, int>();

            AstarNode startNode;
            startNode.GridX = startX;
            startNode.GridY = startY;
            startNode.Cost = 0f;
            startNode.F = OctileHeuristic(startX, startY, goalX, goalY);
            startNode.ParentIndex = -1;
            startNode.SoftCost = 0f;
            search.Nodes.Add(startNode);
            search.NodeIndex[WorldGridKey(startX, startY)] = 0;
            search.Open.Push(new AstarOpenEntry(0, startNode.F));

            // 八邻域偏移：直移 (1,0)/(0,1)/…，斜移 (1,1)/(1,-1)/…
            int[] dx = new int[] { 1, -1, 0, 0, 1, 1, -1, -1 };
            int[] dy = new int[] { 0, 0, 1, -1, 1, -1, 1, -1 };
            float straightCost = 1f;
            float diagonalCost = 1.41421356f;

            bool unknown = false;
            int expanded = 0;
            int blockedNodes = 0;
            int unknownNodes = 0;
            int goalIndex = -1;
            bool limitHit = false;
            while (search.Open.Count > 0)
            {
                // 弹出堆顶条目；懒删除：条目对应的节点若已被更优路径更新
                // （索引相同但 Cost 不同）则跳过，继续取下一个。
                AstarOpenEntry entry;
                int currentIndex;
                AstarNode currentNode;
                while (true)
                {
                    if (search.Open.Count == 0)
                    {
                        entry = default(AstarOpenEntry);
                        currentIndex = -1;
                        currentNode = default(AstarNode);
                        goto openExhausted;
                    }

                    entry = search.Open.Pop();
                    currentIndex = entry.NodeIndex;
                    currentNode = search.Nodes[currentIndex];
                    if (Mathf.Abs(currentNode.F - entry.F) < 0.001f)
                    {
                        break;
                    }
                }

                if (expanded >= DetourSearchNodeLimit)
                {
                    limitHit = true;
                    break;
                }

                expanded++;

                // 目标节点被取出 → 立即成功。
                if (currentNode.GridX == goalX && currentNode.GridY == goalY)
                {
                    goalIndex = currentIndex;
                    break;
                }

                for (int direction = 0; direction < 8; direction++)
                {
                    int nextX = currentNode.GridX + dx[direction];
                    int nextY = currentNode.GridY + dy[direction];
                    bool diagonal = direction >= 4;
                    long key = WorldGridKey(nextX, nextY);

                    int existingIndex;
                    if (search.NodeIndex.TryGetValue(key, out existingIndex))
                    {
                        // 已在池中（入池时必已通过净空检查，Safe）：若新路径更优则
                        // 更新（连同懒删除堆条目一起入堆）。新代价 = 父代价 + 移动
                        // + 该节点自身的贴岸软代价（Cost 语义与首次创建一致）。
                        AstarNode existing = search.Nodes[existingIndex];
                        float newCost = currentNode.Cost + (diagonal ? diagonalCost : straightCost) + existing.SoftCost;
                        if (existing.Cost <= newCost)
                        {
                            continue;
                        }

                        existing.Cost = newCost;
                        existing.F = newCost + OctileHeuristic(nextX, nextY, goalX, goalY);
                        existing.ParentIndex = currentIndex;
                        search.Nodes[existingIndex] = existing;
                        search.Open.Push(new AstarOpenEntry(existingIndex, existing.F));
                        continue;
                    }

                    RouteCheckResult pointResult;
                    float softCost = 0f;
                    int cachedValue;
                    if (!pointCache.TryGetValue(key, out cachedValue))
                    {
                        GeoPosition nextPoint = PixelToGeoPosition(nextX, nextY);
                        // 端点斜坡：距起点/目标任一 ≤ EndpointRampNm 时放宽硬净空。
                        float endpointTier = EndpointTierForPoint(nextPoint, start, target);
                        // 像素化分级净空（整数环采样；高度走全局缓存）。
                        pointResult = EvaluatePixelClearance(unit, nextX, nextY, endpointTier, out softCost);
                        // 结果(0~2)与软代价（放大 1000 取整）打包进一个 int 缓存。
                        cachedValue = (int)pointResult | ((int)(softCost * 1000f) << 8);
                        pointCache.Add(key, cachedValue);
                    }
                    else
                    {
                        pointResult = (RouteCheckResult)(cachedValue & 0xFF);
                        softCost = (cachedValue >> 8) / 1000f;
                    }

                    if (pointResult == RouteCheckResult.Blocked)
                    {
                        blockedNodes++;
                        continue;
                    }

                    if (pointResult == RouteCheckResult.Unknown)
                    {
                        unknownNodes++;
                        unknown = true;
                        continue;
                    }

                    float moveCost = diagonal ? diagonalCost : straightCost;
                    AstarNode neighbour;
                    neighbour.GridX = nextX;
                    neighbour.GridY = nextY;
                    neighbour.Cost = currentNode.Cost + moveCost + softCost;
                    neighbour.SoftCost = softCost;
                    neighbour.F = neighbour.Cost + OctileHeuristic(nextX, nextY, goalX, goalY);
                    neighbour.ParentIndex = currentIndex;
                    int neighbourIndex = search.Nodes.Count;
                    search.Nodes.Add(neighbour);
                    search.NodeIndex[key] = neighbourIndex;
                    search.Open.Push(new AstarOpenEntry(neighbourIndex, neighbour.F));
                }
            }

        openExhausted:
            if (goalIndex >= 0)
            {
                route = RebuildRouteFromSearch(search, goalIndex);
                if (route == null || route.Count < 2)
                {
                    return RouteCheckResult.Blocked;
                }

                // —— 终点修正（重要）：A* 终点是 target 吸附后的像素，与真实信标
                // 坐标偏差最多约 0.35nm（0.5nm 像素）。必须把最后一个航点替换成
                // 真实 target（信标坐标），否则船会开到偏点后航点完成、距真实信标
                // 0.3~0.4nm 却进不了 0.1nm 处理区，陷入距离闸门重派发循环（Dallas
                // 1003 实测绕圈 bug 根因，像素化后仍存在）。target 本身已由派发层
                // CheckSafePoint 验证为深水安全点，替换安全；若 target 与终点像素
                // 之间的直线有陆地（贴岸目标），ValidateRoute 会用端点斜坡真查
                // 兜底（见 CheckSafeLineWithEndpointRamp）。
                route[route.Count - 1] = target;
                return RouteCheckResult.Safe;
            }

            // ROUTE-DIAG（临时诊断）：A* 失败的具体原因——开放表耗尽（无可达
            // 路线）/ 扩展节点达预算上限 / 全部邻居地形 Unknown。
            Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " global A*: no route"
                + " expanded=" + expanded
                + " limitHit=" + limitHit
                + " openEmpty=" + (search.Open.Count == 0)
                + " blockedNodes=" + blockedNodes
                + " unknownNodes=" + unknownNodes
                + " result=" + (unknown ? "Unknown" : "Blocked") + ".");
            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Blocked;
        }

        // ------------------------------------------------------------------
        // 沿 ParentIndex 链回溯重建路径：从目标像素节点一路回到起点，把像素
        // 坐标逐个换算回地理坐标后反转（起点在前、目标在尾）。
        // ------------------------------------------------------------------
        private static List<GeoPosition> RebuildRouteFromSearch(AstarSearch search, int goalIndex)
        {
            List<GeoPosition> path = new List<GeoPosition>();
            int currentIndex = goalIndex;
            while (currentIndex >= 0)
            {
                AstarNode node = search.Nodes[currentIndex];
                path.Add(PixelToGeoPosition(node.GridX, node.GridY));
                currentIndex = node.ParentIndex;
            }

            path.Reverse();
            return path.Count >= 2 ? path : null;
        }

        // ------------------------------------------------------------------
        // 端点斜坡缩放因子（供 FindGlobalDetour 的净空评估调用）：
        //   计算 position 距搜索起点/终点的较近距离，映射到 0~1：
        //     距任一端点 ≥ EndpointRampNm → 1（完整净空要求）；
        //     距任一端点 0 → 0（只查中心水深，不做净空环检查）；
        //     之间 → 线性插值。斜坡只在 Routing 搜索内应用，避免船当前所在
        //   或目标贴岸时被自身的净空规则拒绝（Validate/Simplify 用完整净空）。
        // ------------------------------------------------------------------
        private static float EndpointTierForPoint(GeoPosition position, GeoPosition start, GeoPosition target)
        {
            float distanceToStartNm = DistanceBetweenGeoPositions(position, start) / 1852f;
            float distanceToTargetNm = DistanceBetweenGeoPositions(position, target) / 1852f;
            float nearestNm = Mathf.Min(distanceToStartNm, distanceToTargetNm);
            return Mathf.Clamp01(nearestNm / EndpointRampNm);
        }

        // ------------------------------------------------------------------
        // 逐段验证整条航路。只验两段：
        //   首段（单位当前位置 → 首航点）只验水深——起点侧是船已实际航行过的
        //   海域，不做净空要求，避免近岸/港内起点被误拒；
        //   末段（倒数第二点 → 目标）用端点斜坡——目标贴岸/救生筏在岸边是
        //   合法任务，接近目标时净空要求线性放宽（与 A* 搜索层一致）。
        // 中间段不再重复验证：SimplifyRoute 压点时已对每一条被保留的航段
        // 用 CheckSafeLineWithClearance 真查过完整净空（压点后不足 3 点时
        // 也只有一段，本就属于上面两段之一），规则与这里完全一致，重复
        // 检查只会增加带锁真查的开销。
        // ------------------------------------------------------------------
        private static RouteCheckResult ValidateRoute(ObjectBase unit, List<GeoPosition> route)
        {
            if (route == null || route.Count == 0)
            {
                return RouteCheckResult.Safe;
            }

            // 首段用真查水深（不用缓存）：起点侧是船已实际航行过的海域。
            RouteCheckResult result = CheckSafeLine(unit, unit.getGeoPosition(), route[0], out _);
            if (result != RouteCheckResult.Safe)
            {
                // ROUTE-DIAG（临时诊断）：整体验证在哪一段失败、失败性质。
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " validate: leg 0 of " + route.Count + " failed with " + result + ".");
                return result;
            }

            if (route.Count == 1)
            {
                return RouteCheckResult.Safe;
            }

            // 末段：最后一个航点已被终点修正替换成真实目标坐标，规则也不同
            // （端点斜坡），必须重新验证。
            result = CheckSafeLineWithEndpointRamp(unit, route[route.Count - 2], route[route.Count - 1]);
            if (result != RouteCheckResult.Safe)
            {
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name + " validate: leg " + (route.Count - 1) + " of " + route.Count + " failed with " + result + ".");
                return result;
            }

            return RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 贪心压点：从锚点向后找"可安全直连（完整净空）的最远点"，删除中间点，
        // 只保留必要转向点。简化后的路线再交给 ValidateRoute 验证首末两段。
        //
        // 由于 ValidateRoute 不再重复验证中间段，本函数必须保证"保留下来的
        // 每一条航段都经过 CheckSafeLineWithClearance"：候选点通过时已验过，
        // 而"没有更远点可直连"时退回的相邻点（anchor+1）原本是未验证的默认
        // 值，这里补一次。
        // 唯一的例外是以目标为终点的段：它由 ValidateRoute 的末段规则
        // （CheckSafeLineWithEndpointRamp）验证。压点阶段对它施加完整净空会
        // 把"目标离岸/浅水不足 0.5 海里"的合法任务（贴岸沉船、漂到岸边的
        // 救生筏）直接判死——而端点斜坡正是为这类任务存在的。故该段不补验，
        // 留给末段规则。
        // 相邻段若不安全则返回 null，并把失败性质（Blocked / Unknown）经
        // failure 传出——Unknown 必须保留"等地形加载后再试"的语义。
        // ------------------------------------------------------------------
        private static List<GeoPosition> SimplifyRoute(ObjectBase unit, List<GeoPosition> route, out RouteCheckResult failure)
        {
            failure = RouteCheckResult.Safe;
            if (route == null || route.Count < 3)
            {
                return route;
            }

            List<GeoPosition> simplified = new List<GeoPosition> { route[0] };
            int anchorIndex = 0;
            while (anchorIndex < route.Count - 1)
            {
                int furthestSafeIndex = anchorIndex + 1;
                for (int candidateIndex = route.Count - 1; candidateIndex > furthestSafeIndex; candidateIndex--)
                {
                    if (CheckSafeLineWithClearance(unit, route[anchorIndex], route[candidateIndex]) == RouteCheckResult.Safe)
                    {
                        furthestSafeIndex = candidateIndex;
                        break;
                    }
                }

                // 退回相邻点时必须补验该段；终点段除外（见上方说明）。
                if (furthestSafeIndex == anchorIndex + 1 && furthestSafeIndex < route.Count - 1)
                {
                    RouteCheckResult adjacent = CheckSafeLineWithClearance(unit, route[anchorIndex], route[furthestSafeIndex]);
                    if (adjacent != RouteCheckResult.Safe)
                    {
                        failure = adjacent;
                        return null;
                    }
                }

                simplified.Add(route[furthestSafeIndex]);
                anchorIndex = furthestSafeIndex;
            }

            return simplified;
        }

        // ------------------------------------------------------------------
        // 丢弃距载具过近的航线首点。A* 起点是船位取整到 0.5 海里格点角上的
        // 结果，与真实船位最多差 0.5 海里，且偏差方向由取整决定；把它当首航点
        // 会让船去够一个贴脸且方向随机的点，转弯半径大的船会绕它打转。
        // 至少保留最后一个点（target），否则可能一个航点都不剩。
        // ------------------------------------------------------------------
        private static List<GeoPosition> TrimRouteStart(ObjectBase unit, List<GeoPosition> route)
        {
            int cut = 0;
            while (cut < route.Count - 1
                   && DistanceInMeters(unit, route[cut]) < RouteStartMinDistanceMeters)
            {
                cut++;
            }

            return cut > 0 ? route.GetRange(cut, route.Count - cut) : route;
        }
    }
}
