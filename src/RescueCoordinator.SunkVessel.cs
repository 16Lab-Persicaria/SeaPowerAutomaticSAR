// ============================================================================
// 文件：RescueCoordinator.SunkVessel.cs
// 职责：舰船/潜艇的沉船搜救流程（状态机主循环）。
//
// 流程状态机（每帧由 RescueCoordinator.Update → UpdateSunkVesselRescue 驱动）：
//   1. 目标失活                 ：沉船 0.4 海里内无活动信标 → 派发下一个目标；
//   2. 有航点/CommandPosition  ：航行中，等待原生航点完成；
//   3. 无航点且航速 ≥10 节     ：航点被提前完成/长物理步越过 → 全倒车闸门；
//   4. 无航点且距目标 >0.1 海里：丢失航线 → 重新派发；
//   5. 进入 0.1 海里且 <10 节  ：进入信标处理阶段（记录进入/拾取日志）；
//   6. 处理超时                 ：进入 0.6nm 后 5 分钟仍未完成当前目标处理 →
//      播报 NoSafeRecoveryRoute 并停止 SAR；
//   7. 幸存者拾取完/目标失活   ：由顶部目标失活分支派发下一个目标。
//
// 依赖：RescueCoordinator.Braking.cs（制动）、RescueCoordinator.Routing.cs（航线）、
//       RescueCoordinator.Targets.cs（目标检测）、RescueCoordinator.Support.cs（通用）。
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
        // 舰船/潜艇任务主循环（每帧调用）：
        //   目标失活 → 制动 → 处理超时计时 → 航行等待 → 速度闸门 → 距离闸门 →
        //   信标处理阶段。处理超时（进入 0.6nm 后 5 分钟未完成）→ 播报
        //   NoSafeRecoveryRoute 并停止 SAR。
        // 详细分支见文件头注释。
        // ------------------------------------------------------------------
        private static void UpdateSunkVesselRescue(ObjectBase unit, RescueJob job)
        {
            // —— 目标失活分支：当前沉船/孤立信标已失效 → 换下一个目标。 ——
            if (job.CurrentTarget == null || !IsActiveVesselTarget(job.CurrentTarget))
            {
                if (job.CurrentTarget != null)
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " target " + ((Component)job.CurrentTarget).name + " is no longer active; assigning next target."
                        + " destroyed=" + job.CurrentTarget.IsDestroyed
                        + " hasRaft=" + HasActiveRaftNear(job.CurrentTarget)
                        + " job#" + job.GetHashCode());
                }
                else
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " CurrentTarget is null; assigning next target. job#" + job.GetHashCode());
                }

                job.ProcessingTimeoutStartedAt = -1f;
                AssignNearestSunkVesselDistress(unit, job);
                return;
            }

            // —— 制动：进入最后航段/接近目标时由物理步补丁驱动减速。 ——
            UpdateTargetBraking(unit, job);

            // —— 处理超时计时：进入目标 0.6nm 减速区即启动；距 >0.6nm 重置。
            // 持续 5 分钟（游戏时间）未完成当前目标处理 → 播报 NoSafeRecoveryRoute
            // 并停止 SAR（任务结束，与派发失败收尾一致）。计时不因拾取/有航点重置，
            // 只在换目标（顶部分支/CommitRoute）或离开 0.6nm 时重置。 ——
            float distanceForTimeout = job.RouteTargetPosition.HasValue
                ? DistanceInMeters(unit, job.RouteTargetPosition.Value)
                : DistanceInMeters(unit, job.CurrentTarget);
            if (distanceForTimeout <= SlowDownDistanceNm * 1852f)
            {
                if (job.ProcessingTimeoutStartedAt < 0f)
                {
                    job.ProcessingTimeoutStartedAt = GameTime.missionSessionTime;
                }
                else if (GameTime.missionSessionTime - job.ProcessingTimeoutStartedAt >= VesselProcessingTimeoutSeconds)
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " processing timed out: within 0.6 nm of " + ((Component)job.CurrentTarget).name
                        + " for " + VesselProcessingTimeoutSeconds + " s without completing the target; stopping SAR.");
                    StopAfterRouteFailure(unit, job);
                    RemoveJob(unit);
                    ReportSarStatus(unit, "NoSafeRecoveryRoute");
                    return;
                }
            }
            else
            {
                job.ProcessingTimeoutStartedAt = -1f;
            }

            // —— 航行等待分支：原生航点未完成（CommandPosition 或航点存在）。 ——
            if (unit.CommandPosition.HasValue || unit.HasWaypoints())
            {
                job.WaypointCompletedAt = -1f;
                return;
            }

            // —— 距离闸门：无航点但距目标 >0.1 海里（航点被提前完成/越过）→ 重派发。 ——
            // 0.30：距离计算统一使用派发时记录的路点目标坐标（RouteTargetPosition），
            // 沉船 SAR 时这是最近信标坐标而不是沉船 getGeoPosition，避免路点偏移
            // 导致船在真实信标附近却被误判为“仍远离目标”而反复重派发。
            // 修复（0.11）：制动中不触发重发。0.23：判据改为航速——
            // |v|>10.5 视为减速中（物理步倒车段不钉 CommandPosition，原生
            // 航点可能提前完成），不重派发；|v|≤10.5 时低速接近段每物理步
            // 钉 CommandPosition，正常情况根本到不了本闸门（极端时序才可能
            // 到达，此时重派发无害）。
            //
            // 0.29 修复：高倍速下原生 WaypointTolerance 会被放大到 8~10 Unity
            // （约 0.29~0.36nm），航点会在离目标仍超过 0.1nm 时就完成。旧逻辑
            // 此时会重发同一个单点航点，新航点又立即完成，形成“We are on
            // position, out”刷屏。这里改成：只有当距离大于原生容差带时才视为
            // 真正丢航线；落在容差带内时不重发，由原生 LoiterPosition（仍指向
            // 目标）继续转向、制动规则继续控制航速，直到进入 0.1nm 处理区。
            float distanceToTarget = job.RouteTargetPosition.HasValue
                ? DistanceInMeters(unit, job.RouteTargetPosition.Value)
                : DistanceInMeters(unit, job.CurrentTarget);
            if (distanceToTarget > TargetProcessingRadiusMeters)
            {
                float speedKnots = Mathf.Abs(unit.getVelocityInKnots());
                float waypointToleranceMeters = unit.WaypointTolerance * UnityHeightToMeters;
                if (speedKnots <= ApproachSpeedInKnots + 0.5f
                    && distanceToTarget > waypointToleranceMeters)
                {
                    Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " lost its route at " + (distanceToTarget / 1852f).ToString("0.00") + " nm from " + ((Component)job.CurrentTarget).name + " at " + speedKnots.ToString("0.0") + " kn; re-assigning.");
                    AssignNearestSunkVesselDistress(unit, job);
                    return;
                }

                // 还没到处理区：高倍速容差带内的提前完成或高速减速中，都不进
                // 信标处理阶段，继续由物理步制动规则/原生 Loitering 接近目标。
                return;
            }

            // —— 信标处理阶段：进入 0.1 海里且 <10 节。 ——
            // 注（0.24）：潜艇上浮已由物理步幂等深度规则承担（d≤0.4nm 上浮，
            // 见 UpdateTargetBraking），此处不再设置深度。
            // 注：原"120 秒无拾取 → 5 海里恢复航段"兜底机制已删除；船停留在
            // 处理区由原生拾取持续处理，幸存者拾取完/目标失活后由顶部目标
            // 失活分支自然派发下一个目标。
            int survivorsRemaining = CountActiveSurvivorsNear(job.CurrentTarget);
            if (job.WaypointCompletedAt < 0f)
            {
                job.WaypointCompletedAt = GameTime.missionSessionTime;
                job.SurvivorsRemainingAtLastProgress = survivorsRemaining;
                Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " entered distress-beacon processing at " + ((Component)job.CurrentTarget).name + ".");
                return;
            }

            // 拾取到新幸存者 → 更新记录。
            if (survivorsRemaining < job.SurvivorsRemainingAtLastProgress)
            {
                Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " picked up survivors near " + ((Component)job.CurrentTarget).name + ".");
            }

            job.SurvivorsRemainingAtLastProgress = survivorsRemaining;
        }
    }
}
