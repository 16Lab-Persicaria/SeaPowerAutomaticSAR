// ============================================================================
// 文件：RescueCoordinator.Support.cs
// 职责：通用工具函数 —— 点/线安全判定、距离/插值、速度命令、直升机航点偏移、
//       潜艇配置、任务完成/播报、玩家命令检测、单位判定、对象管理器获取。
// 本文件不含业务状态机，全部为纯工具/辅助逻辑，供其余子模块调用。
// 派发流程（AssignNearestSunkVesselDistress / CommitRoute / 地形等待 /
// 失败停车 / 失败播报键）见 RescueCoordinator.Dispatch.cs。
// ============================================================================

using System;
using System.Collections.Generic;
using SeaPower;
using SeapowerUI;
using SeapowerUI.ViewModels;
using UnityEngine;
using DiagnosticsStackTrace = System.Diagnostics.StackTrace;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 点安全判定（真查版）：地形高度（Unity 单位）→ 水深（米）=
        // −高度 × 67.2，与单位净空（GetRequiredWaterDepthMeters）比较；
        // 地形哨兵值 ≤ −9999 视为数据未知（Unknown，禁止把未知当安全）。
        // 直接调 TerrainUtils.GetHeightAt，不做任何缓存——供提交前的
        // ValidateRoute / SimplifyRoute 与派发层使用（真查兜底语义）。
        // ------------------------------------------------------------------
        private static RouteCheckResult CheckSafePoint(ObjectBase unit, GeoPosition position)
        {
            return ClassifyDepth(GetRequiredWaterDepthMeters(unit), TerrainUtils.GetHeightAt(position));
        }

        // ------------------------------------------------------------------
        // 由"所需水深 + 原始高度"得出点安全判定。真查与搜索层缓存两个入口
        // 共用，保证判定逻辑唯一；所需水深由调用方预算，避免同一像素的
        // 多个净空采样重复读取单位参数。
        // ------------------------------------------------------------------
        private static RouteCheckResult ClassifyDepth(float requiredDepthMeters, float height)
        {
            if (height <= -9999f)
            {
                return RouteCheckResult.Unknown;
            }

            float terrainDepthMeters = -height * UnityHeightToMeters;
            return terrainDepthMeters >= requiredDepthMeters
                ? RouteCheckResult.Safe
                : RouteCheckResult.Blocked;
        }

        // ------------------------------------------------------------------
        // 单位所需水深（米）：潜艇 = 潜望镜深度 + 统一余量；水面舰 = 吃水
        // （CenterToKeelDist）+ 统一余量；其他 = 10 英尺。
        // ------------------------------------------------------------------
        private static float GetRequiredWaterDepthMeters(ObjectBase unit)
        {
            if (unit is Submarine)
            {
                Submarine submarine = (Submarine)unit;
                return submarine.SP._periscopeDepth * UnityHeightToMeters + DepthSafetyMarginFeet * FeetToMeters;
            }

            Vessel vessel = unit as Vessel;
            if (vessel != null)
            {
                return vessel.VP._centerToKeelDistFeet * FeetToMeters + DepthSafetyMarginFeet * FeetToMeters;
            }

            return 10f * FeetToMeters;
        }

        // ------------------------------------------------------------------
        // 全局像素坐标 → GeoPosition：1 像素 = 1/120 度。像素 (ix, iy) 覆盖
        // 经度 [ix/120, (ix+1)/120)、纬度 [iy/120, (iy+1)/120)，本函数返回该
        // 格的西南角（与 GeoPositionToPixel 的 floor 取整互逆）。像素化搜索层
        // 的换算桥，仅在缓存未命中、需要向地形接口查询时使用。
        // ------------------------------------------------------------------
        private static GeoPosition PixelToGeoPosition(int ix, int iy)
        {
            double lon = ix * (1.0 / DemPixelsPerDegree);
            double lat = iy * (1.0 / DemPixelsPerDegree);
            return new GeoPosition(lat, lon);
        }

        // ------------------------------------------------------------------
        // GeoPosition → 全局像素坐标（floor 到所在像素，像素原点为 0°N/0°E，
        // +ix 向东、+iy 向北，与 DemGridKey 同一网格）。用于起终点吸附。
        // ------------------------------------------------------------------
        private static void GeoPositionToPixel(GeoPosition position, out int ix, out int iy)
        {
            ix = (int)Math.Floor(position._longitude * DemPixelsPerDegree);
            iy = (int)Math.Floor(position._latitude * DemPixelsPerDegree);
        }

        // 中环 8 方向固定像素偏移：轴向 (0,±2)/(±2,0)、对角 (±2,±2)，各 2px=1nm。
        // 内容恒定，声明为静态只读，避免每次像素评估都分配两个 int[8]。
        private static readonly int[] MidRingDx = new int[] { 2, -2, 0, 0, 2, 2, -2, -2 };
        private static readonly int[] MidRingDy = new int[] { 0, 0, 2, -2, 2, -2, 2, -2 };

        // ------------------------------------------------------------------
        // 搜索层像素化分级净空（供 FindGlobalDetour 使用）：
        //   以全局像素 (ix, iy) 为中心做整数净空采样，语义与浮点真查版
        //   EvaluatePointClearance 对应（分档阈值不变）：
        //     中心像素水深不足 → Blocked/Unknown；
        //     硬环（1 像素 8 邻域，endpointTier=0 时跳过）任一触陆 → Blocked；
        //     中环（2 像素 8 方向）任一触陆 → Safe + 软代价（缺口像素 ×0.5nm
        //     × SoftClearanceCostPerNm）；
        //     全部干净 → Safe 免费。
        //   高度一律走 GetCachedTerrainHeightAtPixel：采样点本来就是整数像素
        //   坐标，直接用 (ix,iy) 拼缓存键，不再"像素 → 经纬度 → 再除回像素"。
        //   所需水深每像素只读一次，供全部采样点复用。
        // ------------------------------------------------------------------
        private static RouteCheckResult EvaluatePixelClearance(ObjectBase unit, int ix, int iy, float endpointTier, out float softCost)
        {
            softCost = 0f;
            float requiredDepthMeters = GetRequiredWaterDepthMeters(unit);
            RouteCheckResult centerResult = ClassifyDepth(requiredDepthMeters, GetCachedTerrainHeightAtPixel(ix, iy));
            if (centerResult != RouteCheckResult.Safe)
            {
                return centerResult;
            }

            bool unknown = false;
            // —— 硬环：1 像素 8 邻域（方形圈）。endpointTier=0（紧贴起/终点）
            // 时跳过整个硬环，只查中心；>0 时查完整 1px 圈。端点斜坡内放宽
            // 的粒度是整像素（tier 从 0→1 的中间值在搜索层简化为"查或跳过"），
            // 方向是放宽、只影响端点 2nm 内，Validate 真查会兜底。 ——
            if (endpointTier > 0f)
            {
                for (int dx = -HardRingPixels; dx <= HardRingPixels; dx++)
                {
                    for (int dy = -HardRingPixels; dy <= HardRingPixels; dy++)
                    {
                        if (dx == 0 && dy == 0)
                        {
                            continue;
                        }

                        RouteCheckResult rimResult = ClassifyDepth(requiredDepthMeters, GetCachedTerrainHeightAtPixel(ix + dx, iy + dy));
                        if (rimResult == RouteCheckResult.Blocked)
                        {
                            return RouteCheckResult.Blocked;
                        }

                        unknown |= rimResult == RouteCheckResult.Unknown;
                    }
                }
            }

            // —— 中环（2 像素 8 方向）：任一触陆 → Safe + 软代价。 ——
            bool preferredHit = false;
            for (int direction = 0; direction < ClearanceDirectionSamples; direction++)
            {
                RouteCheckResult rimResult = ClassifyDepth(requiredDepthMeters, GetCachedTerrainHeightAtPixel(ix + MidRingDx[direction], iy + MidRingDy[direction]));
                if (rimResult == RouteCheckResult.Blocked)
                {
                    preferredHit = true;
                }

                unknown |= rimResult == RouteCheckResult.Unknown;
            }

            if (preferredHit)
            {
                // 缺口 = 中环像素 − 硬环像素 → 海里（×0.5）。
                float gapPixels = PreferredRingPixels - HardRingPixels;
                softCost = gapPixels * 0.5f * SoftClearanceCostPerNm;
            }

            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 线段水深验证：以 RouteSampleIntervalNm（0.1 海里）步长采样 from→to，
        // 首个受阻点经 out 参数返回；任一采样点 Unknown 则整体 Unknown。
        // ------------------------------------------------------------------
        private static RouteCheckResult CheckSafeLine(ObjectBase unit, GeoPosition from, GeoPosition to, out GeoPosition blockage)
        {
            blockage = default(GeoPosition);
            float distanceNm = DistanceBetweenGeoPositions(from, to) / 1852f;
            int samples = Mathf.Max(1, Mathf.CeilToInt(distanceNm / RouteSampleIntervalNm));
            bool unknown = false;
            for (int index = 0; index <= samples; index++)
            {
                GeoPosition point = InterpolateGeoPosition(from, to, (float)index / samples);
                RouteCheckResult pointResult = CheckSafePoint(unit, point);
                if (pointResult == RouteCheckResult.Blocked)
                {
                    blockage = point;
                    return RouteCheckResult.Blocked;
                }

                unknown |= pointResult == RouteCheckResult.Unknown;
            }

            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 分级净空评估（步骤 2）：对单个点返回 RouteCheckResult 与贴岸软代价。
        //   中心点或硬净空内环（HardMinClearanceNm=0.5nm）触陆 → Blocked；
        //   中环（PreferredClearanceNm=1nm）内触陆 → Safe 但按缺口计软代价
        //     （softCost = 缺口 × SoftClearanceCostPerNm），用于 A* 的 g 代价，
        //     使搜索优先走宽敞水道，只有宽敞路线不存在时才"挤"窄缝；
        //   中环全净 → Safe 且 softCost=0（无罚金）。
        //   endpointTier（0~1）由调用方按距端点距离计算：越靠近起点/目标，
        //   硬净空要求越低（0 = 只查中心），避免端点贴岸被自身规则拒绝。
        // 设计：三档（硬下限/可通行但贵/免费）都在本函数内完成，A* 准入、
        //   ValidateRoute、SimplifyRoute 共用同一套参数，避免搜索层与验证层
        //   净空规则不一致导致"生成了却验证不通过"。
        // ------------------------------------------------------------------
        // 分级净空评估（真查版，供 Validate/Simplify/派发使用，浮点采样）：
        //   中心点或硬净空内环（HardMinClearanceNm=0.5nm）触陆 → Blocked；
        //   中环（PreferredClearanceNm=1nm）内触陆 → Safe 但按缺口计软代价
        //     （softCost = 缺口 × SoftClearanceCostPerNm）；
        //   中环全净 → Safe 且 softCost=0。
        //   endpointTier（0~1）由调用方按距端点距离计算：越靠近起点/目标，
        //   硬净空要求越低（0 = 只查中心），避免端点贴岸被自身规则拒绝。
        //   搜索层像素化净空见 EvaluatePixelClearance（档位语义与此一致）。
        // ------------------------------------------------------------------
        private static RouteCheckResult EvaluatePointClearance(ObjectBase unit, GeoPosition position, float endpointTier, out float softCost)
        {
            return EvaluatePointClearanceInternal(unit, position, endpointTier, out softCost);
        }

        // ------------------------------------------------------------------
        // 分级净空评估（共用实现）：见文件头说明。真查版，供 Validate/Simplify。
        // ------------------------------------------------------------------
        private static RouteCheckResult EvaluatePointClearanceInternal(ObjectBase unit, GeoPosition position, float endpointTier, out float softCost)
        {
            softCost = 0f;
            RouteCheckResult centerResult = CheckSafePoint(unit, position);
            if (centerResult != RouteCheckResult.Safe)
            {
                return centerResult;
            }

            bool unknown = false;
            // —— 硬净空内环：半径随端点斜坡缩放（endpointTier=0 时半径为 0，
            // 只查中心；=1 时查完整 HardMinClearanceNm）。——
            float hardRadius = HardMinClearanceNm * endpointTier;
            if (hardRadius > 0f)
            {
                for (int direction = 0; direction < ClearanceDirectionSamples; direction++)
                {
                    GeoPosition rim = position.GeoOffsetByDistanceOnHeading(hardRadius, direction * (360f / ClearanceDirectionSamples));
                    RouteCheckResult rimResult = CheckSafePoint(unit, rim);
                    if (rimResult == RouteCheckResult.Blocked)
                    {
                        return RouteCheckResult.Blocked;
                    }

                    unknown |= rimResult == RouteCheckResult.Unknown;
                }
            }

            // —— 中环（PreferredClearanceNm=1nm）：触陆 → Safe + 软代价。 ——
            bool preferredHit = false;
            for (int direction = 0; direction < ClearanceDirectionSamples; direction++)
            {
                GeoPosition rim = position.GeoOffsetByDistanceOnHeading(PreferredClearanceNm, direction * (360f / ClearanceDirectionSamples));
                RouteCheckResult rimResult = CheckSafePoint(unit, rim);
                if (rimResult == RouteCheckResult.Blocked)
                {
                    preferredHit = true;
                }

                unknown |= rimResult == RouteCheckResult.Unknown;
            }

            if (preferredHit)
            {
                // 缺口 = 首选净空 − 硬净空（≈0.5nm）；端点斜坡缩小时实际缺口更小。
                float gap = PreferredClearanceNm - HardMinClearanceNm * endpointTier;
                softCost = gap * SoftClearanceCostPerNm;
            }

            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 兼容包装：1 海里硬净空（步骤 1 阶段 / 无端点斜坡的旧语义）。
        // 用于 ValidateRoute/SimplifyRoute 的完整净空线段验证（见 Routing.cs），
        // 其内部按完整硬净空 HardMinClearanceNm 检查；保留旧名以最小化改动。
        // ------------------------------------------------------------------
        private static RouteCheckResult CheckSafePointWithClearance(ObjectBase unit, GeoPosition position)
        {
            float softCost;
            return EvaluatePointClearance(unit, position, 1f, out softCost);
        }

        // ------------------------------------------------------------------
        // 线段净空验证：0.1 海里步长采样，每点要求完整净空
        // （EvaluatePointClearance + endpointTier=1，即硬下限 + 无软代价准入）。
        // 用于 ValidateRoute / SimplifyRoute——提交前仍用真查复查，
        // 软代价只在 A* 排序阶段使用，验证阶段只接受"完全满足硬净空"的点。
        // ------------------------------------------------------------------
        private static RouteCheckResult CheckSafeLineWithClearance(ObjectBase unit, GeoPosition from, GeoPosition to)
        {
            float distanceNm = DistanceBetweenGeoPositions(from, to) / 1852f;
            int samples = Mathf.Max(1, Mathf.CeilToInt(distanceNm / RouteSampleIntervalNm));
            bool unknown = false;
            for (int index = 0; index <= samples; index++)
            {
                GeoPosition point = InterpolateGeoPosition(from, to, (float)index / samples);
                RouteCheckResult pointResult = CheckSafePointWithClearance(unit, point);
                if (pointResult == RouteCheckResult.Blocked)
                {
                    return RouteCheckResult.Blocked;
                }

                unknown |= pointResult == RouteCheckResult.Unknown;
            }

            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 线段净空验证（目标段端点斜坡版）：从 to 往回按 EndpointRampNm 距离
        // 线性放宽净空要求（EvaluatePointClearance + 端点斜坡）。用于
        // ValidateRoute 的最后一段（目标贴岸/救生筏在岸边是合法任务），
        // 与 A* 搜索层的端点斜坡语义一致，避免"搜索层能到、验证层拒绝"。
        // 真查语义不变（点判定仍走 CheckSafePoint，不用缓存）。
        // ------------------------------------------------------------------
        private static RouteCheckResult CheckSafeLineWithEndpointRamp(ObjectBase unit, GeoPosition from, GeoPosition to)
        {
            float distanceNm = DistanceBetweenGeoPositions(from, to) / 1852f;
            int samples = Mathf.Max(1, Mathf.CeilToInt(distanceNm / RouteSampleIntervalNm));
            bool unknown = false;
            for (int index = 0; index <= samples; index++)
            {
                GeoPosition point = InterpolateGeoPosition(from, to, (float)index / samples);
                // 距目标（to）越近，净空要求越低；距 from（上一航点）不足
                // EndpointRampNm 时也按端点处理（中间段不受影响，因为该函数
                // 只用于最后一段且距离通常远超斜坡）。
                float distanceFromToNm = DistanceBetweenGeoPositions(point, to) / 1852f;
                float endpointTier = Mathf.Clamp01(distanceFromToNm / EndpointRampNm);
                float softCost;
                RouteCheckResult pointResult = EvaluatePointClearance(unit, point, endpointTier, out softCost);
                if (pointResult == RouteCheckResult.Blocked)
                {
                    return RouteCheckResult.Blocked;
                }

                unknown |= pointResult == RouteCheckResult.Unknown;
            }

            return unknown ? RouteCheckResult.Unknown : RouteCheckResult.Safe;
        }

        // ------------------------------------------------------------------
        // 两地理坐标间距离（米）：GeoPosition.HeadingRangeMeters().range。
        // ------------------------------------------------------------------
        private static float DistanceBetweenGeoPositions(GeoPosition from, GeoPosition to)
        {
            return from.HeadingRangeMeters(to).range;
        }

        // ------------------------------------------------------------------
        // 沿 from→to 大圆方向按比例 amount（0~1）插值出中间点。
        // 用于 0.1 海里步长的线段采样。
        // ------------------------------------------------------------------
        private static GeoPosition InterpolateGeoPosition(GeoPosition from, GeoPosition to, float amount)
        {
            float distanceNm = DistanceBetweenGeoPositions(from, to) / 1852f;
            return from.GeoOffsetByDistanceOnHeading(distanceNm * amount, from.HeadingToPosition(to));
        }

        // ------------------------------------------------------------------
        // 舰船/潜艇统一速度命令。
        // 速度为负时钳到 0（本方法用于前进/停车，倒车走 SendBrakingCommand）。
        //
        // 速度命令在新版引擎里是"请求 + 状态"模式：ObjectBase.SetSpeedCommand
        // 只接受 SpeedRequest，实际速度由 ObjectBase.Speed（SpeedState）算出。
        // 潜艇例外：SpeedState.SetSubmarineSpeed 对"定速"请求固定以
        // honourEmergencyAndDoctrine=false 调用，此时不看 CavitationForbidden，
        // 只要潜航且 AI 处于隐蔽状态就把速度钳到空泡临界-1。因此潜艇的满速
        // 必须走玩家 UI 里"前进 5 档"用的那条路径（取消空泡限制 + 车钟 5），
        // 定速命令只用于空泡临界以下的速度。
        // ------------------------------------------------------------------
        private static void SetRescueSpeed(ObjectBase unit, float speedInKnots)
        {
            float safeSpeed = Mathf.Max(0f, speedInKnots);

            Submarine submarine = unit as Submarine;
            if (submarine != null)
            {
                SetSubmarineRescueSpeed(submarine, safeSpeed);
                return;
            }

            if (IsSpeedRequestAt(unit, SpeedKind.Constant, safeSpeed, 0.01f))
            {
                return;
            }

            SpeedRequest request = SpeedRequest.Knots(safeSpeed);
            unit.SetSpeedCommand(in request);
        }

        // ------------------------------------------------------------------
        // 潜艇速度命令：复刻原生 UI「前进 5 档」的两条命令。
        //   原生 ObjectSpeed(Submarine, Ahead_Flank) 的命令体 =
        //       setTelegraph(5) + CavitationForbidden = false
        // 满速（远航段，请求速度等于本艇当前最大 SAR 航速）走这条路径；其余
        // 速度（接近段 10 节、停车）下发定速请求，潜航时的空泡钳制交给引擎。
        // 判重看的是"当前命令是否仍是车钟 5"而不是 _telegraph 字段：停车或
        // 减速会用定速请求覆盖命令，此时字段仍为 5，只看字段会导致满速再也
        // 下发不出去。
        // ------------------------------------------------------------------
        private static void SetSubmarineRescueSpeed(Submarine submarine, float safeSpeed)
        {
            // 只有潜航时才存在空泡钳制；水面状态用定速命令即可精确命中目标速度。
            if (safeSpeed > 0f
                && submarine.IsSubmerged.Value
                && Mathf.Abs(safeSpeed - GetMaximumSarSpeed(submarine)) < 0.01f)
            {
                submarine.CavitationForbidden.Value = false;
                if (!IsSpeedTelegraphAt(submarine, 5))
                {
                    submarine.setTelegraph(5);
                }

                return;
            }

            if (IsSpeedRequestAt(submarine, SpeedKind.Constant, safeSpeed, 0.01f))
            {
                return;
            }

            SpeedRequest request = SpeedRequest.Knots(safeSpeed);
            submarine.SetSpeedCommand(in request);
        }

        // ------------------------------------------------------------------
        // 幂等判定：当前速度命令是否已是"同类请求 + 同一数值"。
        // 比较的是请求值而不是实际速度：潜航潜艇的定速请求会被引擎钳制，
        // 若比较实际速度会每物理步都判为"不一致"而反复下发。
        // ------------------------------------------------------------------
        private static bool IsSpeedRequestAt(ObjectBase unit, SpeedKind kind, float value, float tolerance)
        {
            ISpeedCommand command = unit.SpeedCommand.HasValue ? unit.SpeedCommand.Value : null;
            SpeedState state = command as SpeedState;
            return state != null
                && state.Kind == kind
                && Mathf.Abs(state.Request.Value - value) < tolerance;
        }

        // ------------------------------------------------------------------
        // 幂等判定：当前速度命令是否仍是同一个车钟档位。
        // ------------------------------------------------------------------
        private static bool IsSpeedTelegraphAt(ObjectBase unit, int step)
        {
            ISpeedCommand command = unit.SpeedCommand.HasValue ? unit.SpeedCommand.Value : null;
            SpeedState state = command as SpeedState;
            return state != null
                && state.Kind == SpeedKind.Telegraph
                && state.Request.Step == step;
        }

        // ------------------------------------------------------------------
        // 直升机 SAR 航点（首次派发与 15 秒重试共用）：信标位置沿
        // "直升机→信标"连线再外推 HelicopterWaypointOvershootNm（0.5 海里）。
        //
        // 为什么不指向信标本身：直升机没有“到点即悬停”以外的介入点，而原生
        // 航点容差在高时间压缩下会放大到约 10 Unity（≈0.36 海里），指向信标的
        // 航点在直升机还在远处时就会被判定完成，直升机随之悬停等待，效率低下。
        // 外推 0.5 海里后航点在任何压缩下都不会被提前完成，直升机保持一条
        // 穿越信标的航线，在 10 节飞掠信标的过程中由原生拾取机制完成搜救
        // （拾取要求航速 ≤13 节、离海面 ≤0.2495 Unity、水平距离 ≤0.15 海里）。
        // 信标被拾取移除后，Core.Update 立即为下一个信标下发新航点。
        // ------------------------------------------------------------------
        private static GeoPosition GetHelicopterOvershootWaypoint(ObjectBase helicopter, ObjectBase raft)
        {
            GeoPosition raftPosition = raft.getGeoPosition();
            return raftPosition.GeoOffsetByDistanceOnHeading(
                HelicopterWaypointOvershootNm,
                helicopter.getGeoPosition().HeadingToPosition(raftPosition));
        }

        // ------------------------------------------------------------------
        // 潜艇 SAR 航行配置：潜望镜深度（presetDepth 1）+ 禁止空化限制关闭
        // + 车钟前进 5 档（Ahead Flank）。深度随后由物理步幂等规则接管
        // （d≤0.15nm 上浮 preset 0，否则潜望镜 preset 1，0.24）；本方法只
        // 在派发时设置一次基础配置（CavitationForbidden/车钟）。
        // ------------------------------------------------------------------
        private static void ConfigureSubmarineForSar(Submarine submarine)
        {
            if (submarine == null)
            {
                return;
            }

            // Match Sea Power's native Ahead Flank command at periscope depth.
            // The boat surfaces only after it enters the 0.4 NM slow-down zone.
            submarine.setPresetDepth(1);
            submarine.CavitationForbidden.Value = false;
            submarine.setTelegraph(5);
        }

        // ------------------------------------------------------------------
        // 移除任务并播报完成。空中单位（直升机/VTOL 鱼鹰）播报 CompleteHelicopter；
        // 舰船/潜艇播报 CompleteVessel。
        // 完成后行为（c 设置）：空中单位按 HelicopterCompletionBehavior 决定
        //   返回基地（ReturnToBase）或原地待命（Loiter，不发送任何命令）。
        // ------------------------------------------------------------------
        private static void CompleteJob(ObjectBase unit)
        {
            bool isAirSarUnit = unit is Helicopter || IsVtolSarAircraft(unit);
            RemoveJob(unit);
            if (isAirSarUnit)
            {
                // 任务结束：先回到巡航高度，再执行完成行为（RTB 或原地悬停）。
                RestoreSarCruiseAltitude(unit);

                if (HelicopterCompletionBehavior == HelicopterCompletionBehavior.ReturnToBase)
                {
                    // 完成搜救后按设置返回基地；ReturnHelicopterToBase 内部会播报。
                    ReturnHelicopterToBase(unit, "CompleteHelicopter");
                }
                else
                {
                    // Loiter：已移除任务且无新航点，原生悬停，不额外发命令。
                    ReportSarStatus(unit, "CompleteHelicopter");
                }
            }
            else
            {
                ReportSarStatus(unit, "CompleteVessel");
            }
        }

        // ------------------------------------------------------------------
        // 播报 SAR 状态：事件日志（RaiseAlert，可点击单位链接）+ Unity 日志
        // （英文文本，经 GetEnglishStatus 读取语言包避免重复硬编码）。
        // ------------------------------------------------------------------
        private static void ReportSarStatus(ObjectBase unit, string localizationKey)
        {
            string localizedStatus = Singleton<LanguageResourceHandler>.Instance.getText("AutomaticSAR", localizationKey);
            if (Globals._mainGameViewModel != null)
            {
                // Use Sea Power's normal alert path so the reporting unit is a
                // clickable Event Log link, just like native order messages.
                Globals._mainGameViewModel.RaiseAlert(unit, "${Name}: " + localizedStatus);
            }

            Debug.Log("[AutomaticSAR] " + unit.getUIDAndName() + ": " + GetEnglishStatus(localizationKey));
        }

        // ------------------------------------------------------------------
        // 读取英文语言包中的状态文本（Unity 日志用），避免中英文本硬编码
        // 重复；语言包缺失时回退为键名本身。
        // ------------------------------------------------------------------
        private static string GetEnglishStatus(string localizationKey)
        {
            IniHandler localization = LocalizationLoader.OpenVirtualLocalizationFile(
                "language_en",
                "automatic_sar",
                "automatic_sar",
                checkCached: false);
            return localization == null
                ? localizationKey
                : localization.readValue("AutomaticSAR", localizationKey, localizationKey, performLogging: false);
        }

        // ------------------------------------------------------------------
        // 任务结束（RTB 或原地悬停）前回到巡航高度（直升机与 VTOL 鱼鹰共用）：
        //   直升机 → 原生巡航高度档（_hp._presetAltitudes 倒数第二档）；
        //   VTOL 鱼鹰 → 原生巡航高度档（Ap._presetAltitudes 倒数第二档，即 20000 ft）。
        // ------------------------------------------------------------------
        private static void RestoreSarCruiseAltitude(ObjectBase unit)
        {
            Helicopter helicopter = unit as Helicopter;
            if (helicopter != null)
            {
                RestoreHelicopterCruiseAltitude(helicopter);
                return;
            }

            Aircraft aircraft = unit as Aircraft;
            if (aircraft != null
                && aircraft.Ap != null
                && aircraft.Ap._presetAltitudes != null
                && aircraft.Ap._presetAltitudes.Length >= 2)
            {
                aircraft.setPresetHeight(aircraft.Ap._presetAltitudes.Length - 2);
            }
        }

        // ------------------------------------------------------------------
        // 载具是否已满员：载具配置容量 >0 且当前载员 ≥ 容量（直升机与 VTOL 鱼鹰共用）。
        // ------------------------------------------------------------------
        private static bool IsTransportFull(ObjectBase unit)
        {
            return unit._obp != null
                && unit._obp._transportCapacity > 0
                && unit._obp.CurrentTransportedOnBoard.Value >= unit._obp._transportCapacity;
        }

        // ------------------------------------------------------------------
        // 满载结束 SAR（直升机与 VTOL 鱼鹰共用）。
        // 完成后行为（c 设置）：ReturnToBase 发送原生 RTB；Loiter 只结束 SAR。
        // 两种行为都经 ReportSarStatus 播报 CapacityReached——Loiter 也必须出现在
        // 游戏事件日志里，不能只在 Unity 日志里留一行。
        // ------------------------------------------------------------------
        private static void ReturnFullHelicopterToBase(ObjectBase unit)
        {
            RemoveJob(unit);

            // 任务结束：先回到巡航高度，再执行完成行为（RTB 或原地悬停）。
            RestoreSarCruiseAltitude(unit);

            if (HelicopterCompletionBehavior == HelicopterCompletionBehavior.ReturnToBase)
            {
                ReturnHelicopterToBase(unit, "CapacityReached");
            }
            else
            {
                ReportSarStatus(unit, "CapacityReached");
            }
        }

        // ------------------------------------------------------------------
        // 原生返航命令：与游戏"Orders → Return to base"菜单一致
        // （setOrder(ReturnToBase)）。
        // 无母舰时不发返航命令（原地待命），但仍然播报状态——否则任务结束时
        // 玩家在事件日志里看不到任何消息（VTOL 鱼鹰、无归属母舰的固定翼均如此）。
        // ------------------------------------------------------------------
        private static void ReturnHelicopterToBase(ObjectBase unit, string localizationKey)
        {
            ObjectBase homeBase = unit.getHomeBase();
            if (!IsNull(homeBase))
            {
                // This is the same native order used by Sea Power's Orders -> Return to base menu.
                unit.setOrder(Order.Type.ReturnToBase, homeBase, displayOrderText: true);
            }
            else
            {
                Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " has no home base; staying on station instead of returning to base.");
            }

            ReportSarStatus(unit, localizationKey);
        }

        // ------------------------------------------------------------------
        // 玩家命令检测入口：单位在任务中且命令确实来自游戏 UI 时取消任务。
        // 由 PlayerCommandPatch 前置补丁（setWaypointTask/SetSpeedCommand/
        // setTelegraph 等命令方法）调用。
        //
        // P1-O1：模组命令上下文。模组自身在 Update()/OnUnitFixedUpdate() 驱动
        // 期间发出的命令不计为玩家命令。这两个入口包 ModCommandContext 后，
        // 上下文深度 > 0 时直接旁路（不构造 StackTrace）；玩家 UI 命令与原生
        // 自动化不受上下文影响，仍走 WasCalledDirectlyFromGameUi 的栈分析。
        // 上下文用深度计数 + try/finally，嵌套与异常下都能恢复；不是跨帧
        // 状态机标志（tmp.md O1）。
        // ------------------------------------------------------------------
        internal static void NotifyPlayerCommand(ObjectBase unit)
        {
            if (_modCommandContextDepth > 0)
            {
                return;
            }

            if (IsNull(unit) || !Jobs.ContainsKey(unit) || !WasCalledDirectlyFromGameUi())
            {
                return;
            }

            Cancel(unit);
        }

        // 模组命令上下文深度（主线程 Unity 命令模型；ThreadStatic 防原生
        // 工作线程误判）。
        [ThreadStatic]
        private static int _modCommandContextDepth;

        // 进入模组命令上下文（必须与 ModCommandContextExit 配对）。
        private static void ModCommandContextEnter()
        {
            _modCommandContextDepth++;
        }

        // 退出模组命令上下文。
        private static void ModCommandContextExit()
        {
            if (_modCommandContextDepth > 0)
            {
                _modCommandContextDepth--;
            }
        }

        // ------------------------------------------------------------------
        // 调用栈分析：区分"玩家 UI 直接命令"与"游戏自动化/模组自身调用"。
        //   经过命令方法（ObjectBase/Helicopter/Vessel/Submarine）后：
        //     上层是 AutomaticSAR. → 模组自身，不取消；
        //     上层是 SeapowerUI.  → 玩家 UI，取消；
        //     上层是 SeaPower.    → 原生自动化（航点任务/AI/RTB），不取消。
        // 仅当模组命令上下文深度为 0（帧外模组命令 / 玩家 / 原生）时才被调用。
        // ------------------------------------------------------------------
        private static bool WasCalledDirectlyFromGameUi()
        {
            System.Diagnostics.StackFrame[] frames = new DiagnosticsStackTrace().GetFrames();
            if (frames == null)
            {
                return false;
            }

            bool passedCommandMethod = false;
            foreach (System.Diagnostics.StackFrame frame in frames)
            {
                Type declaringType = frame.GetMethod().DeclaringType;
                if (declaringType == null || declaringType.FullName == null)
                {
                    continue;
                }

                string typeName = declaringType.FullName;
                if (!passedCommandMethod)
                {
                    if (typeName == typeof(ObjectBase).FullName
                        || typeName == typeof(Helicopter).FullName
                        || typeName == typeof(Vessel).FullName
                        || typeName == typeof(Submarine).FullName)
                    {
                        passedCommandMethod = true;
                    }

                    continue;
                }

                if (typeName.StartsWith("AutomaticSAR.", StringComparison.Ordinal))
                {
                    return false;
                }

                if (typeName.StartsWith("SeapowerUI.", StringComparison.Ordinal))
                {
                    return true;
                }

                if (typeName.StartsWith("SeaPower.", StringComparison.Ordinal))
                {
                    // Native waypoint tasks, AI, RTB and other game systems
                    // must not be mistaken for player intervention merely
                    // because SceneMapViewModel.Update is higher in the stack.
                    return false;
                }
            }

            return false;
        }

        // ------------------------------------------------------------------
        // 安全获取对象管理器（场景未加载时 Singleton 可能抛异常 → 返回 null）。
        // ------------------------------------------------------------------
        private static ObjectsManager GetObjectsManager()
        {
            try
            {
                return Singleton<ObjectsManager>.Instance;
            }
            catch (Exception exception)
            {
                Debug.LogWarning("[AutomaticSAR] ObjectsManager is unavailable: " + exception.Message);
                return null;
            }
        }

        // ------------------------------------------------------------------
        // 单位是否属于玩家且未毁（IsPlayerObject 且未 Destroyed）。
        // ------------------------------------------------------------------
        private static bool IsPlayerUnit(ObjectBase unit)
        {
            return !IsNull(unit) && !unit.IsDestroyed && unit.IsPlayerObject;
        }

        // ------------------------------------------------------------------
        // 单位是否为水面舰或潜艇（按“舰船/潜艇”语义，不含救生筏）。
        //
        // 救生筏在游戏里就是 Vessel 实例：all_life_raft_single.ini 声明
        // UnitType=Vessel，ObjectsManager.AddObjectToItsTaskforce 既按
        // _type == Vessel 把它登记进 _listOfAllVesselObjects，又按角色
        // LifeRaft 登记进 _listOfAllRafts。因此只用类型判断会把救生筏当成
        // 沉船，导致 IsActiveVesselTarget 走沉船分支（要求 IsDestroyed）而对
        // 活筏恒为 false、每帧重派发并覆盖速度命令。此处按角色把救生筏排除，
        // 使全部调用点恢复正确语义（舰船/潜艇 vs 虚拟信标目标）。
        // ------------------------------------------------------------------
        private static bool IsVesselOrSubmarine(ObjectBase unit)
        {
            return (unit is Vessel || unit is Submarine) && !IsLifeRaft(unit);
        }

        // ------------------------------------------------------------------
        // 单位是否为救生筏（信标）。救生筏是 Vessel 实例，只能按角色判定。
        // ------------------------------------------------------------------
        private static bool IsLifeRaft(ObjectBase unit)
        {
            return !IsNull(unit)
                && unit._obp != null
                && unit._obp._unitRoles != null
                && unit._obp._unitRoles.Contains(ObjectBaseParameters.UnitRoles.LifeRaft);
        }

        // ------------------------------------------------------------------
        // 单位是否支持自动搜救（水面舰/潜艇/直升机/VTOL 鱼鹰）。
        // ------------------------------------------------------------------
        internal static bool CanPerformSar(ObjectBase unit)
        {
            return unit is Vessel || unit is Submarine || unit is Helicopter || IsVtolSarAircraft(unit);
        }

        // ------------------------------------------------------------------
        // 处理 Unity 游戏对象的特殊空语义（被销毁的对象 != null 的坑）。
        // ------------------------------------------------------------------
        private static bool IsNull(ObjectBase unit)
        {
            return (UnityEngine.Object)(object)unit == (UnityEngine.Object)null;
        }

        // ------------------------------------------------------------------
        // 两单位地理距离（米）。
        // ------------------------------------------------------------------
        private static float DistanceInMeters(ObjectBase from, ObjectBase to)
        {
            return from.getGeoPosition().HeadingRangeMeters(to.getGeoPosition()).range;
        }

        // ------------------------------------------------------------------
        // 单位到指定地理坐标的距离（米）。舰船/潜艇减速与距离闸门使用
        // 派发时记录的路点目标坐标（RouteTargetPosition），而不是直接使用
        // 沉船 getGeoPosition，避免路点偏移导致距离判断不一致。
        // ------------------------------------------------------------------
        private static float DistanceInMeters(ObjectBase from, GeoPosition to)
        {
            return from.getGeoPosition().HeadingRangeMeters(to).range;
        }

        // ------------------------------------------------------------------
        // 两单位水平（XZ 平面）距离（Unity 单位），用于沉船—信标区域匹配。
        // ------------------------------------------------------------------
        private static float HorizontalDistanceInUnityUnits(ObjectBase from, ObjectBase to)
        {
            return HorizontalDistanceInUnityUnits(((Component)from).transform.position, ((Component)to).transform.position);
        }

        // ------------------------------------------------------------------
        // 两向量水平（XZ 平面）距离（Unity 单位），忽略 Y 深度。
        // ------------------------------------------------------------------
        private static float HorizontalDistanceInUnityUnits(Vector3 from, Vector3 to)
        {
            float deltaX = from.x - to.x;
            float deltaZ = from.z - to.z;
            return Mathf.Sqrt(deltaX * deltaX + deltaZ * deltaZ);
        }
    }
}
