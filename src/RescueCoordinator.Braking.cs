// ============================================================================
// 文件：RescueCoordinator.Braking.cs
// 职责：舰船/潜艇接近目标时的减速控制（每物理步，幂等规则）。
//
// 方案（0.23 幂等规则，无任何状态标志）：
//   每物理步只读两个量——速度 v、距目标距离 d——直接计算速度命令：
//
//     v > 10.5 节：
//       d ≤ 0.6 海里 → 全速倒车（原生 setTelegraph(-1)）
//       d > 0.6 海里 → 全速（最大 SAR 航速）
//     v ≤ 10.5 节：
//       d ≤ 0.1 海里 → 不干预（原生航点 OnStop 清空后进入处理阶段）
//       d ≤ 0.6 海里 → 10 节定速
//       d > 0.6 海里 → 全速（新目标加速期，让船加速）
//
//   幂等性：同一 (v, d) 输入永远产生同一命令输出，不依赖任何累计状态，
//   因此 0.17~0.22 的守卫互踩（SpeedOverrideActive/IsBrakingForTarget/
//   HasSlowedForTarget 互相覆盖）从结构上不可能发生。命令每步重发，
//   重复 SetSpeedCommand 无害（原生本身每物理步执行速度意图）。
//   0.25：完全移除钉 CommandPosition 操作（EnsureTargetCommand）——原生\n//   航点任务每帧强制 CommandPosition=当前航点，钉实时目标位置与航点\n//   快照不一致导致 changing course；重派发保护由距离闸门速度判据承担。
//
// 场景自检（0.23 设计时逐条验证）：
//   新目标 v=10,d=20 → 全速 → 加速 ✓
//   接近 v=37,d=0.5 → 倒车 ✓
//   减速中 v=9,d=0.4 → 10 节定速 ✓
//   处理区 v=9,d=0.08 → 不干预 ✓
//   高速冲入 v=20,d=0.05 → 倒车（先降速）✓
//   倒车过度漂出 v=9,d=0.7 → 全速开回 ✓
//   地形等待（Parked）→ 不干预，保持 0 速 ✓
// ============================================================================

using System;
using SeaPower;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 减速主入口（每物理步调用，见 OnUnitFixedUpdate）：
        //   纯 (v, d) 幂等规则，见文件头。仅 Parked（停车/等待）与恢复航段
        //   不干预。无任何累计状态标志。潜艇深度按 d 同步幂等设置。
        // ------------------------------------------------------------------
        private static void UpdateTargetBraking(ObjectBase unit, RescueJob job)
        {
            if (job.CurrentTarget == null || job.Parked)
            {
                return;
            }

            float distance = job.RouteTargetPosition.HasValue
                ? DistanceInMeters(unit, job.RouteTargetPosition.Value)
                : DistanceInMeters(unit, job.CurrentTarget);
            float speed = Mathf.Abs(unit.getVelocityInKnots());

            // —— 潜艇深度幂等规则（0.24）：d ≤ 0.4 海里上浮（preset 0），
            // 其余时间潜望镜深度（preset 1）。每物理步按当前距离直接设置，
            // 无状态标志；原生拾取要求非潜航（ObjectBase.cs:2139）。
            // P1-O3：去重——仅当目标 preset 与当前实际 preset 不同才调用原生
            // setPresetDepth（读取 Submarine._currentPresetDepth，不依赖跨帧标志）。
            Submarine submarine = unit as Submarine;
            if (submarine != null)
            {
                int targetPreset = distance <= SurfaceDistanceNm * 1852f ? 0 : 1;
                if (submarine._currentPresetDepth != targetPreset)
                {
                    submarine.setPresetDepth(targetPreset);
                }
            }

            if (speed > ApproachSpeedInKnots + 0.5f)
            {
                // —— 高速段：≤0.6 海里倒车，远航段全速。 ——
                if (distance <= SlowDownDistanceNm * 1852f)
                {
                    SendBrakingCommand(unit);
                    // 日志节流：幂等规则下倒车分支每物理步都进，只在首次
                    // 进入（或 10 秒后重新进入）时打印一次，避免刷屏。
                    if (GameTime.missionSessionTime - job.LastBrakingLogAt >= 10f)
                    {
                        job.LastBrakingLogAt = GameTime.missionSessionTime;
                        Debug.Log("[AutomaticSAR] " + ((Component)unit).name + " began full-reverse braking at " + (distance / 1852f).ToString("0.00") + " nm from " + ((Component)job.CurrentTarget).name + ".");
                    }

                    return;
                }

                SetRescueSpeed(unit, GetMaximumSarSpeed(unit));
                return;
            }

            // —— 低速段：处理区不干预；接近段 10 节定速；远段全速。 ——
            // 注（0.25）：不再钉 CommandPosition——原生航点任务每帧强制
            // CommandPosition = 当前航点（GoToWaypointTask.OnUpdate 第一行），
            // 钉实时目标位置与航点快照不一致导致 changing course（船头转开
            // 又转回）；航点完成后的重派发保护由距离闸门速度判据承担。
            if (distance <= TargetProcessingRadiusMeters)
            {
                return;
            }

            if (distance <= SlowDownDistanceNm * 1852f)
            {
                SetRescueSpeed(unit, ApproachSpeedInKnots);
                return;
            }

            SetRescueSpeed(unit, GetMaximumSarSpeed(unit));
        }

        // ------------------------------------------------------------------
        // 物理步前置补丁入口：在单位物理移动前执行制动，使本物理步就收到
        // 新命令。仅处理"舰船/潜艇且非恢复航段"的任务，其余直接返回。
        // 由 VesselSarPhysicsPatch / SubmarineSarPhysicsPatch 调用。
        // P1-O1：物理步驱动期间所有速度/车钟/深度命令都是模组自身发出，
        // 进入模组命令上下文，避免每个命令触发 StackTrace 构造。
        // P1-O5：无活动任务时快速返回（先查静态任务表 Count，O(1)，单线程安全）。
        // ------------------------------------------------------------------
        internal static void OnUnitFixedUpdate(ObjectBase unit)
        {
            ModCommandContextEnter();
            try
            {
                if (Jobs.Count == 0)
                {
                    return;
                }

                RescueJob job;
                if (IsNull(unit) || !Jobs.TryGetValue(unit, out job) || !job.UsesSunkVesselDistressTargets)
                {
                    return;
                }

                UpdateTargetBraking(unit, job);
            }
            finally
            {
                ModCommandContextExit();
            }
        }

        // ------------------------------------------------------------------
        // 全速倒车命令（0.31 定稿）：直接调用原生全速倒车档位 setTelegraph(-1)，
        // 与玩家手动选择全速倒车档位走完全相同路径。此前用 ConstantSpeed 定速
        // 倒车虽然目标速度数值相同，但不会设置 _telegraph，无法被原生识别为倒车档，
        // 实测减速效果远差于手动倒车；改用原生档位后可在约 0.2nm 内完成减速。
        // ------------------------------------------------------------------
        private static void SendBrakingCommand(ObjectBase unit)
        {
            // P1-O2：去重——车钟已是全速倒车（-1）则不重复下发。读取当前
            // _telegraph 判断，不依赖跨帧标志；原生若覆盖了车钟（_telegraph
            // 被改回非 -1），下一次检查会识别并重新下发。
            int currentTelegraph;
            Vessel vessel = unit as Vessel;
            Submarine submarine = null;
            if (vessel != null)
            {
                currentTelegraph = vessel._telegraph;
            }
            else
            {
                submarine = unit as Submarine;
                if (submarine == null)
                {
                    return;
                }

                currentTelegraph = submarine._telegraph;
            }

            if (currentTelegraph == -1)
            {
                return;
            }

            if (vessel != null)
            {
                vessel.setTelegraph(-1);
                return;
            }

            if (submarine != null)
            {
                submarine.setTelegraph(-1);
            }
        }

        // ------------------------------------------------------------------
        // 最大 SAR 航速（节）：潜艇潜航时用潜航最大航速，其余（水面舰、水面
        // 潜艇）用 MaxForwardSpeedInKnots。用于派发后的全速航行与降速恢复。
        // ------------------------------------------------------------------
        private static float GetMaximumSarSpeed(ObjectBase unit)
        {
            Submarine submarine = unit as Submarine;
            return submarine != null && submarine.IsSubmerged.Value
                ? submarine.MaxForwardSpeedSubmergedInKnots
                : unit.MaxForwardSpeedInKnots;
        }
    }
}
