// ============================================================================
// 文件：RescueCoordinator.Helicopter.cs
// 职责：直升机的信标搜救流程。
//
// 流程（每帧由 RescueCoordinator.Update → UpdateHelicopterRescue 驱动）：
//   1. 派发：AssignNearestRaft 沿“直升机→信标”连线越过信标 0.5 海里下发
//      单一航点（GetHelicopterOvershootWaypoint）；航点比原生航点容差
//      （高压缩下约 0.36 海里）更远，不会被提前完成，直升机保持一条
//      穿越信标的航线；
//   2. 飞行：全程保持巡航高度；按到信标的距离提前减速
//      （ApplyHelicopterApproachDeceleration，0.3 海里起线性降到 0.05 海里处
//      的 10 节），以 10 节飞掠信标，由原生拾取机制完成搜救
//      （拾取要求航速 ≤13 节、离海面 ≤0.2495 Unity）；
//   3. 高度：由 UpdateHelicopterSarAltitude 每帧按到当前信标的距离幂等管理——
//      距信标 >3 海里保持 SAR 巡航高度 1000 ft，≤3 海里降到最低高度（preset 0）；
//   4. 信标被拾取移除（RaftIsStillActive=false）→ Core.Update 立即派发
//      下一个信标的新航点，高度规则随即按新距离生效（近距保持最低、远距爬回巡航）；
//   5. 防卡死兜底：若航点仍被完成（说明拾取失败、直升机已飞过信标），
//      立即沿当前连线重发一个同样的外推航点，每次完成只重发一次。
//
// 依赖：RescueCoordinator.Targets.cs（信标选择）、RescueCoordinator.Support.cs（通用）。
// ============================================================================

using System;
using System.Reflection;
using HarmonyLib;
using SeaPower;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 派发直升机到最近信标：先找最近信标（FindNearestActiveRaft），
        // 无信标则结束任务（CompleteJob）；否则清空旧航点，下发单一“Automatic SAR”
        // 航点（GetHelicopterOvershootWaypoint：沿直升机→信标连线越过信标 0.5 海里）。
        // 航点高度档为 Current（保持当前高度）：高度由 UpdateHelicopterSarAltitude
        // 按距离管理，不能让航点自己去改高度（VeryLow 会在任务开始时立即把直升机
        // 压到最低，这正是要移掉的行为）。
        // ------------------------------------------------------------------
        private static void AssignNearestRaft(ObjectBase unit, RescueJob job)
        {
            ObjectBase raft = FindNearestActiveRaft(unit);
            if (raft == null)
            {
                CompleteJob(unit);
                return;
            }

            // 重新派发时先释放旧认领，再按当前幸存者/剩余容量认领新目标。
            ReleaseAllClaims(unit);
            ClaimTarget(unit, raft);

            // These two ObjectBase members are used by BetterTacMap's verified intercept command.
            unit.RemoveWaypoints();
            unit.setWaypointTask(GetHelicopterOvershootWaypoint(unit, raft), "Automatic SAR", WaypointData.WaypointHeightState.Current);
            job.CurrentTarget = raft;
            job.WaypointCompletedAt = -1f;
            Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " assigned to life raft " + ((Component)raft).name + ".");
        }

        // ------------------------------------------------------------------
        // 直升机任务主循环（每帧调用）：
        //   航点已外推到信标之外 0.5 海里，比原生航点容差更远，正常飞不到，
        //   因此原来的 15 秒重试计时已删除：直升机以 10 节飞掠信标，由原生
        //   拾取机制完成搜救，信标移除后 Core.Update 直接派发下一个信标。
        //
        //   唯一保留的兜底（非重试计时，触发条件只有一个边沿标记）：
        //   若航点仍被完成（飞越了外推点，意味着拾取失败），立即沿当前连线
        //   重发一个同样的外推航点，避免无航点时直升机前向停住卡死；
        //   已重发且仍无航点时不再重复重建任务。
        // ------------------------------------------------------------------
        private static void UpdateHelicopterRescue(Helicopter helicopter, RescueJob job)
        {
            // 高度规则每帧都跑（与航点是否存在无关）：近距最低、远距巡航。
            // （VTOL 支路的高度/速度由物理步判档承担，不走这里。）
            UpdateHelicopterSarAltitude(helicopter, job);
            UpdateRaftWaypointRescue(helicopter, job);
        }

        // ------------------------------------------------------------------
        // 外推航点被完成后的兜底重发（直升机与 VTOL 支路共用）：
        //   航点已外推到信标之外 0.5 海里，正常飞不到；若仍被完成（意味着
        //   拾取失败、单位已飞越外推点），立即沿当前连线重发一个同样的外推
        //   航点，避免无航点时前向停住卡死；每次完成只重发一次。
        // ------------------------------------------------------------------
        private static void UpdateRaftWaypointRescue(ObjectBase unit, RescueJob job)
        {
            if (unit.CommandPosition.HasValue)
            {
                job.HelicopterWaypointReissued = false;
                return;
            }

            if (job.HelicopterWaypointReissued)
            {
                return;
            }

            job.HelicopterWaypointReissued = true;
            unit.RemoveWaypoints();
            unit.setWaypointTask(GetHelicopterOvershootWaypoint(unit, job.CurrentTarget), "Automatic SAR", WaypointData.WaypointHeightState.Current);
            Debug.LogWarning("[AutomaticSAR] " + ((Component)unit).name + " completed its waypoint without a pickup near life raft "
                + ((Component)job.CurrentTarget).name + "; re-issued an overshoot waypoint.");
        }

        // ------------------------------------------------------------------
        // SAR 直升机高度管理（每帧，按到当前信标的距离，幂等规则）：
        //   距信标 > HelicopterDescendDistanceNm（3 海里）→ 巡航高度 1000 ft；
        //   ≤ 3 海里 → 最低高度（原生 preset 0，= Altitudes 表最小值，通常 20 ft）。
        //
        // 巡航高度是模组固定值 1000 ft，不采用单位原生档：原生把
        // WaypointHeightState.Cruise / AltitudeCorrection.Cruise 映射到 _presetAltitudes
        // 的倒数第二档，而直升机该档只是 ini [Physics] Altitudes 表里最大的那一项
        // （SH-3H = 10000 ft、Ceiling = 14700），不是真正的巡航高度。1000 ft 通常不在
        // 档位表内，故直写 DesiredAltitude（Unity = 英尺 ÷ 220.47266），不走 setPresetHeight。
        //
        // 去重：直接把当前 DesiredAltitude 与目标高度比较，一致就不下发，不依赖任何
        // 跨帧标志（与潜艇深度幂等规则同一写法）。
        // ------------------------------------------------------------------
        private static void UpdateHelicopterSarAltitude(Helicopter helicopter, RescueJob job)
        {
            ObjectBase raft = job.CurrentTarget;
            if (raft == null || IsNull(raft) || raft.IsDestroyed)
            {
                return;
            }

            if (DistanceInMeters(helicopter, raft) <= HelicopterDescendDistanceNm * 1852f)
            {
                SetHelicopterAltitudePreset(helicopter, 0);
                return;
            }

            SetHelicopterCruiseAltitude(helicopter);
        }

        // SAR 巡航高度：固定 1000 ft（见上方注释）。直写 DesiredAltitude，幂等去重。
        private static void SetHelicopterCruiseAltitude(Helicopter helicopter)
        {
            float cruiseAltitudeUnity = HelicopterCruiseAltitudeFeet / UnityAltitudeToFeet;
            if (Mathf.Abs(helicopter.DesiredAltitude.Value - cruiseAltitudeUnity) < 0.0001f)
            {
                return;
            }

            helicopter.DesiredAltitude.Value = cruiseAltitudeUnity;
        }

        // 幂等设置最低高度档（原生 preset 0）：DesiredAltitude 已等于该档高度时不下发。
        private static void SetHelicopterAltitudePreset(Helicopter helicopter, int preset)
        {
            float[] altitudes = helicopter._hp._presetAltitudes;
            if (altitudes == null || altitudes.Length == 0)
            {
                return;
            }

            preset = Mathf.Clamp(preset, 0, altitudes.Length - 1);
            if (Mathf.Abs(helicopter.DesiredAltitude.Value - altitudes[preset]) < 0.0001f)
            {
                return;
            }

            helicopter.setPresetHeight(preset);
        }

        // 任务结束（RTB 或原地悬停）前回到 SAR 巡航高度（1000 ft）。
        private static void RestoreHelicopterCruiseAltitude(Helicopter helicopter)
        {
            SetHelicopterCruiseAltitude(helicopter);
        }

        // ------------------------------------------------------------------
        // 直升机接近减速：由 HelicopterApproachDecelerationPatch 在原生每次
        // 算完 HelicopterFlightControlSystem.applyAIInputs 之后调用（同一物理步
        // 内、早于原生读取 _allowedVelocityForDistance 的移动分支）。
        //
        // 曲线（以**到信标**的距离为基准）：≤0.3 海里起随距离线性下降，到
        // 0.05 海里处为 HelicopterApproachSpeedInKnots（10 节），更近时保持。
        //
        // 为何基准是信标而不是航点：航点已外推到信标之外 0.5 海里，若用航点
        // 距离，直升机飞越信标时距航点仍有 0.5 海里，速度会停在巡航值，
        // 无法在 13 节门限内完成拾取。按到信标的距离减速才能保证飞掠速度。
        //
        // 覆盖语义（非取小）：命中区间时模组值即速度上限。
        //
        // 区间内改为“精确钉速度”而非仅上限：原生在航点未完成分支会把
        // _allowedVelocityForDistance 拉回 200 节，只压上限的话，速度一旦
        // 低于曲线值（例如重试后重新加速）原生就会重新加速冲过信标（超过
        // 13 节拾取门限）；因此区间内把速度直接钉在曲线值上。
        //
        // 生效方式复用原生悬停机制：写 _allowedVelocityForDistance 并置
        // _useVelocityFromAI（原生 applyDirectionalForces 会在下一步把
        // _velocityInKnots 直接设为该值；高倍压缩分支当步即用）。
        // ------------------------------------------------------------------
        internal static void ApplyHelicopterApproachDeceleration(HelicopterFlightControlSystem flightControls)
        {
            if (flightControls == null)
            {
                return;
            }

            Helicopter helicopter = flightControls._baseObject as Helicopter;
            if (helicopter == null || IsNull(helicopter))
            {
                return;
            }

            // 无控制权 / 玩家接管（“Take direct control” 不经过模组的
            // 玩家命令补丁）/ 着陆 / 对敌对齐时，原生另有速度逻辑，不干预。
            if (!helicopter._hasControl || helicopter._playerCommandOverride || helicopter._isLanding || helicopter.Aligning)
            {
                return;
            }

            // 仅自动 SAR 的直升机任务（舰船/潜艇任务不涉及）。
            RescueJob job;
            if (!Jobs.TryGetValue(helicopter, out job) || job.UsesSunkVesselDistressTargets)
            {
                return;
            }

            // 航点已完成（CommandPosition 被清空）→ 无航点时原生会前向停住，
            // 保持不干预，交回原生悬停/等待重试。
            if (!helicopter.CommandPosition.HasValue)
            {
                return;
            }

            ObjectBase raft = job.CurrentTarget;
            if (raft == null || IsNull(raft) || raft.IsDestroyed)
            {
                return;
            }

            // 返回基地由原生着陆逻辑接管。
            if (helicopter.CurrentOrder.HasValue
                && helicopter.CurrentOrder.Value != null
                && helicopter.CurrentOrder.Value.OrderType == Order.Type.ReturnToBase)
            {
                return;
            }

            float slowDownMeters = HelicopterSlowDownDistanceNm * 1852f;
            float distanceMeters = DistanceInMeters(helicopter, raft);
            if (distanceMeters > slowDownMeters)
            {
                return;
            }

            float cruiseSpeed = helicopter._maxSpeedSeaLevel;
            if (cruiseSpeed <= HelicopterApproachSpeedInKnots)
            {
                return;
            }

            float decelSpanMeters = (HelicopterSlowDownDistanceNm - HelicopterSlowDownEndDistanceNm) * 1852f;
            float progress = Mathf.Clamp01((slowDownMeters - distanceMeters) / decelSpanMeters);
            float targetSpeed = Mathf.Lerp(cruiseSpeed, HelicopterApproachSpeedInKnots, progress);

            flightControls._allowedVelocityForDistance = targetSpeed;
            SetVelocityFromAI(flightControls, value: true);
        }

        // ------------------------------------------------------------------
        // 原生 protected 字段 HelicopterFlightControlSystem._useVelocityFromAI 的
        // 写入器：置位后原生在 applyDirectionalForces 中把 _velocityInKnots 直接
        // 设为 _allowedVelocityForDistance（与原生悬停停车同一机制）。
        // 优先用 Harmony FieldRef（无装箱）；不可用时退回 FieldInfo.SetValue；
        // 两者均不可用时只记一次 Warning，上限仍生效（速度由原生桨盘/阻力模型收敛）。
        // ------------------------------------------------------------------
        private static AccessTools.FieldRef<HelicopterFlightControlSystem, bool> _useVelocityFromAiFieldRef;
        private static FieldInfo _useVelocityFromAiFieldInfo;
        private static bool _useVelocityFromAiUnavailable;

        private static void SetVelocityFromAI(HelicopterFlightControlSystem flightControls, bool value)
        {
            if (_useVelocityFromAiUnavailable)
            {
                return;
            }

            if (_useVelocityFromAiFieldRef == null && _useVelocityFromAiFieldInfo == null)
            {
                try
                {
                    _useVelocityFromAiFieldRef = AccessTools.FieldRefAccess<HelicopterFlightControlSystem, bool>("_useVelocityFromAI");
                }
                catch (Exception)
                {
                    _useVelocityFromAiFieldInfo = AccessTools.Field(typeof(HelicopterFlightControlSystem), "_useVelocityFromAI");
                    if (_useVelocityFromAiFieldInfo == null)
                    {
                        _useVelocityFromAiUnavailable = true;
                        Debug.LogWarning("[AutomaticSAR] HelicopterFlightControlSystem._useVelocityFromAI not found; helicopter deceleration keeps the native flight model.");
                        return;
                    }
                }
            }

            if (_useVelocityFromAiFieldRef != null)
            {
                _useVelocityFromAiFieldRef(flightControls) = value;
                return;
            }

            _useVelocityFromAiFieldInfo.SetValue(flightControls, value);
        }
    }
}
