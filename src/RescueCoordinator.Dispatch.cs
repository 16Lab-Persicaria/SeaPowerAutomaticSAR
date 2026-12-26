// ============================================================================
// 文件：RescueCoordinator.Dispatch.cs
// 职责：沉船/沉没潜艇目标的派发流程（候选收集 → 逐候选验证 → 下发航路），
//       以及派发后的通用收尾（地形等待、失败停车、不可达标记、失败播报键）。
//
// 派发主流程（AssignNearestSunkVesselDistress）：
//   1. 地形等待一次性（30 游戏秒，RoutePlanningWaitExpired）→
//   2. 收集候选：已毁舰船/潜艇 + 0.4 海里内活动信标 + 未在不可达列表；
//   3. 按距离升序排序；
//   4. 逐候选尝试（见文件内方法体注释的详细分支）；
//   5. 全部失败 → 停车、移除任务、按优先级播报一次失败原因。
//
// 依赖：RescueCoordinator.Routing.cs（直达/绕行构建）、
//       RescueCoordinator.Targets.cs（信标/沉船判定）、
//       RescueCoordinator.Support.cs（CommitRoute/停车/播报）。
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
        // 沉船/沉没潜艇目标派发（舰船/潜艇任务）：
        //   地形等待一次性（30 游戏秒，RoutePlanningWaitExpired）→
        //   收集候选（已毁舰船/潜艇 + 0.4 海里内活动信标 + 未在不可达列表）
        //   → 按距离升序 → 逐候选：
        //      目标点水深不足 → 跳过（播报 Warning，记 HadUnsafeTargetPosition）；
        //      目标点地形未知 → 暂存，稍后统一等待/标记；
        //      直达安全 → CommitRoute 派发；
        //      直达未知 → 暂存；
        //      直达被挡 → 尝试绕行（TryBuildDetourRouteNearBlockage）；
        //      绕行安全 → CommitRoute 派发；
        //      绕行失败 → 记 HadNoSafeTargetRoute + 立即播报 NoSafeTargetRoute；
        //   全部失败 → 停车、移除任务、按优先级播报一次
        //   （TerrainUnavailable → UnsafeTargetPosition → NoSafeTargetRoute）。
        // P2：候选收集用帧活动沉船列表（GetFrameActiveSunkVessels，见 FrameIndex.cs）。
        // ------------------------------------------------------------------
        private static void AssignNearestSunkVesselDistress(ObjectBase unit, RescueJob job)
        {
            if (job.RoutePlanningStartedAt >= 0f)
            {
                if (GameTime.missionSessionTime - job.RoutePlanningStartedAt < TerrainPlanningWaitSeconds)
                {
                    HoldForRoutePlanning(unit, job);
                    return;
                }

                job.RoutePlanningStartedAt = -1f;
                job.RoutePlanningWaitExpired = true;
            }

            // 开始新派发前释放本单位的旧认领，避免切换到新目标后旧目标仍被占用。
            ReleaseAllClaims(unit);

            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                return;
            }

            List<ObjectBase> candidates = new List<ObjectBase>();
            List<ObjectBase> unsafeTargets = new List<ObjectBase>();
            List<ObjectBase> blockedTargets = new List<ObjectBase>();
            List<ObjectBase> unknownTargets = new List<ObjectBase>();
            List<ObjectBase> activeRafts = GetReachableActiveRafts();

            // —— 经典沉船/沉没潜艇候选：已毁舰船/潜艇 + 0.4 海里内活动信标。 ——
            // P2：遍历帧活动沉船列表（构建时已判定"已毁 + 0.4nm 内有可达筏"），
            // 与原全量沉船循环等价，但避免每艘重复 HasActiveRaftNear 扫描。
            List<ObjectBase> activeSunkVessels = GetFrameActiveSunkVessels();
            for (int i = 0; i < activeSunkVessels.Count; i++)
            {
                ObjectBase candidate = activeSunkVessels[i];
                if (job.UnreachableTargets.Contains(candidate)
                    || !CanClaimTarget(unit, candidate))
                {
                    continue;
                }

                candidates.Add(candidate);
            }

            // —— 孤立信标候选（b 设置：舰船是否搜救落水飞行员）。 ——
            // 把孤立信标作为“虚拟目标”，舰船开到信标附近由原生拾取半径生效。
            if (RescueIsolatedPilots)
            {
                foreach (ObjectBase raft in activeRafts)
                {
                    if (IsIsolatedRaft(raft)
                        && !job.UnreachableTargets.Contains(raft)
                        && CanClaimTarget(unit, raft))
                    {
                        candidates.Add(raft);
                    }
                }
            }

            candidates.Sort(delegate(ObjectBase left, ObjectBase right)
            {
                return DistanceInMeters(unit, left).CompareTo(DistanceInMeters(unit, right));
            });

            // ROUTE-DIAG（临时诊断）：派发起点自检——单位自身位置水深 vs 所需
            // 水深，以及本轮候选数量。用于验证"起点浅水导致所有目标失败"假设。
            float selfHeight = TerrainUtils.GetHeightAt(unit.getGeoPosition());
            Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name
                + " dispatch: selfDepth=" + (selfHeight <= -9999f ? "unknown" : (-selfHeight * UnityHeightToMeters).ToString("0.0") + "m")
                + " requiredDepth=" + GetRequiredWaterDepthMeters(unit).ToString("0.0") + "m"
                + " candidates=" + candidates.Count);

            foreach (ObjectBase candidate in candidates)
            {
                // 舰船/潜艇路点不再直接使用沉船 getGeoPosition，而是取该沉船
                // 附近最近的活动信标坐标作为路点目标；孤立信标本身直接使用自身坐标。
                GeoPosition routeTargetPosition;
                if (!TryGetNearestActiveRaftPosition(candidate, out routeTargetPosition))
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " skipped " + ((Component)candidate).name + ": no active raft near the target while dispatching.");
                    MarkUnreachableTargets(job, new List<ObjectBase> { candidate });
                    continue;
                }

                RouteCheckResult targetPointResult = CheckSafePoint(unit, routeTargetPosition);
                if (targetPointResult == RouteCheckResult.Blocked)
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " skipped " + ((Component)candidate).name + ": target position is on land or too shallow.");
                    job.HadUnsafeTargetPosition = true;
                    MarkUnreachableTargets(job, new List<ObjectBase> { candidate });
                    unsafeTargets.Add(candidate);
                    continue;
                }

                if (targetPointResult == RouteCheckResult.Unknown)
                {
                    unknownTargets.Add(candidate);
                    continue;
                }

                // ROUTE-DIAG（临时诊断）：目标点水深与单位到目标距离。
                float targetHeight = TerrainUtils.GetHeightAt(routeTargetPosition);
                Debug.Log("[AutomaticSAR][ROUTE-DIAG] " + ((Component)unit).name
                    + " candidate " + ((Component)candidate).name
                    + ": targetDepth=" + (targetHeight <= -9999f ? "unknown" : (-targetHeight * UnityHeightToMeters).ToString("0.0") + "m")
                    + " distanceNm=" + (DistanceInMeters(unit, routeTargetPosition) / 1852f).ToString("0.00"));

                List<GeoPosition> directRoute;
                RouteCheckResult directResult = TryBuildDirectRoute(unit, routeTargetPosition, out directRoute);
                if (directResult == RouteCheckResult.Safe)
                {
                    ClaimTarget(unit, candidate);
                    CommitRoute(unit, job, directRoute, candidate, routeTargetPosition: routeTargetPosition);
                    string targetDescription = IsVesselOrSubmarine(candidate)
                        ? "sunk vessel or submarine"
                        : "isolated life raft";
                    Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " assigned to " + targetDescription + " " + ((Component)candidate).name + " on a direct safe route.");
                    return;
                }

                if (directResult == RouteCheckResult.Unknown)
                {
                    unknownTargets.Add(candidate);
                    continue;
                }

                Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " direct route to " + ((Component)candidate).name + " is blocked; trying a local detour.");
                List<GeoPosition> detourRoute;
                RouteCheckResult detourResult = TryBuildDetourRouteNearBlockage(unit, routeTargetPosition, out detourRoute);
                if (detourResult == RouteCheckResult.Unknown)
                {
                    unknownTargets.Add(candidate);
                    continue;
                }

                if (detourResult == RouteCheckResult.Safe)
                {
                    ClaimTarget(unit, candidate);
                    CommitRoute(unit, job, detourRoute, candidate, routeTargetPosition: routeTargetPosition);
                    string targetDescription = IsVesselOrSubmarine(candidate)
                        ? "sunk vessel or submarine"
                        : "isolated life raft";
                    Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " assigned to " + targetDescription + " " + ((Component)candidate).name + " on a local detour route.");
                    return;
                }

                Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " skipped " + ((Component)candidate).name + ": detour route " + (detourResult == RouteCheckResult.Unknown ? "unknown (terrain data)" : "blocked") + ".");
                job.HadNoSafeTargetRoute = true;
                MarkUnreachableTargets(job, new List<ObjectBase> { candidate });
                blockedTargets.Add(candidate);
                // 该候选已确认不可达：立即播报，而不是等整轮候选全部失败。
                ReportSarStatus(unit, "NoSafeTargetRoute");
            }

            if (unknownTargets.Count > 0)
            {
                if (!job.RoutePlanningWaitExpired && BeginOrContinueRoutePlanning(job))
                {
                    HoldForRoutePlanning(unit, job);
                    return;
                }

                MarkUnreachableTargets(job, unknownTargets);
            }

            job.HadTerrainUnavailable |= unknownTargets.Count > 0;
            job.RoutePlanningWaitExpired = false;
            if (candidates.Count > 0)
            {
                StopAfterRouteFailure(unit, job);
                RemoveJob(unit);
                string failureKey = GetRouteFailureKey(job);
                ReportSarStatus(unit, failureKey);
            }
            else
            {
                StopAfterRouteFailure(unit, job);
                RemoveJob(unit);
                ReportSarStatus(unit, job.UnreachableTargets.Count > 0
                    ? "NoReachableSunkTargets"
                    : (job.CurrentTarget == null ? "NoSunkTargets" : "CompleteVessel"));
            }
        }

        // ------------------------------------------------------------------
        // 下发/更新航路（CommitRoute，舰船/潜艇派发共用）：
        //   清空旧航点 → 写 job 状态（路由/目标/计时全重置）→
        //   CommandPosition 指向首航点 → 潜艇配置 → 逐个 setWaypointTask →
        //   恢复最大 SAR 航速（速度意图由物理步幂等规则按 (v, d) 持续覆盖，
        //   无需任何速度覆盖标志——0.23 删 keepSpeedOverride/SpeedOverrideActive）。
        // 空路由直接返回（不产生任何副作用）。
        // ------------------------------------------------------------------
        private static void CommitRoute(ObjectBase unit, RescueJob job, List<GeoPosition> route, ObjectBase target, GeoPosition? routeTargetPosition = null)
        {
            if (route == null || route.Count == 0)
            {
                return;
            }

            unit.RemoveWaypoints();
            job.Route = new List<GeoPosition>(route);
            job.CurrentTarget = target;
            job.RouteTargetPosition = routeTargetPosition ?? route[route.Count - 1];
            job.Parked = false;
            job.WaypointCompletedAt = -1f;
            job.ProcessingTimeoutStartedAt = -1f;
            job.RoutePlanningStartedAt = -1f;
            job.RoutePlanningWaitExpired = false;
            unit.CommandPosition = route[0];

            Submarine submarine = unit as Submarine;
            if (submarine != null)
            {
                ConfigureSubmarineForSar(submarine);
            }

            WaypointData.WaypointHeightState heightState = submarine != null
                ? WaypointData.WaypointHeightState.Periscope
                : WaypointData.WaypointHeightState.Number;
            foreach (GeoPosition waypoint in route)
            {
                unit.setWaypointTask(waypoint, "Automatic SAR", heightState);
            }

            // 恢复最大 SAR 航速（每物理步幂等规则会按 (v, d) 立即覆盖纠正）。
            SetRescueSpeed(unit, GetMaximumSarSpeed(unit));
        }

        // ------------------------------------------------------------------
        // 地形等待计时管理（路线规划）：首次调用记录开始时间并返回 true；
        // 之后在 TerrainPlanningWaitSeconds（30 游戏秒）内返回 true，
        // 超时返回 false（RoutePlanningWaitExpired 由调用方置位，一次性生效）。
        // ------------------------------------------------------------------
        private static bool BeginOrContinueRoutePlanning(RescueJob job)
        {
            if (job.RoutePlanningStartedAt < 0f)
            {
                job.RoutePlanningStartedAt = GameTime.missionSessionTime;
                return true;
            }

            return GameTime.missionSessionTime - job.RoutePlanningStartedAt < TerrainPlanningWaitSeconds;
        }

        // ------------------------------------------------------------------
        // 地形等待期间的停车保持：清航点、清 CommandPosition、置 Parked
        // （物理步幂等规则不干预，保持 0 速命令）、速度 0。
        // ------------------------------------------------------------------
        private static void HoldForRoutePlanning(ObjectBase unit, RescueJob job)
        {
            unit.RemoveWaypoints();
            unit.CommandPosition = null;
            job.Parked = true;
            SetRescueSpeed(unit, 0f);
        }

        // ------------------------------------------------------------------
        // 路线失败后的停车收尾：语义同 HoldForRoutePlanning（清航点、停车），
        // 调用方随后移除任务并播报失败原因。
        // ------------------------------------------------------------------
        private static void StopAfterRouteFailure(ObjectBase unit, RescueJob job)
        {
            unit.RemoveWaypoints();
            unit.CommandPosition = null;
            job.Parked = true;
            SetRescueSpeed(unit, 0f);
        }

        // ------------------------------------------------------------------
        // 把一批目标加入任务的不可达列表（当次任务内不再重试）。
        // ------------------------------------------------------------------
        private static void MarkUnreachableTargets(RescueJob job, List<ObjectBase> targets)
        {
            foreach (ObjectBase target in targets)
            {
                job.UnreachableTargets.Add(target);
            }
        }

        // ------------------------------------------------------------------
        // 整轮候选全部失败时的播报键选择（优先级从高到低）：
        //   TerrainUnavailable（地形未知且无其他失败）
        //   → UnsafeTargetPosition（目标位置不安全且无绕行失败）
        //   → NoSafeTargetRoute（默认兜底）。
        // ------------------------------------------------------------------
        private static string GetRouteFailureKey(RescueJob job)
        {
            if (job.HadTerrainUnavailable && !job.HadNoSafeTargetRoute && !job.HadUnsafeTargetPosition)
            {
                return "TerrainUnavailable";
            }

            if (job.HadUnsafeTargetPosition && !job.HadNoSafeTargetRoute)
            {
                return "UnsafeTargetPosition";
            }

            return "NoSafeTargetRoute";
        }
    }
}
