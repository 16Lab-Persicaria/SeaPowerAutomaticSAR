// ============================================================================
// 文件：RescueCoordinator.Core.cs
// 职责：SAR 任务的入口与生命周期管理。
//   - 任务注册/取消（Start / Cancel / IsActive）
//   - 全局直升机目标模式（HelicopterTargetMode / SetHelicopterTargetMode）
//   - 每帧驱动（Update，由 RescueQueueUpdatePatch 在 SceneMapViewModel.Update 后调用）
//   - 单位类型分派（AssignNextTarget：舰船/潜艇 → 沉船目标；直升机 → 救生筏）
// 依赖：RescueCoordinator.SunkVessel.cs（舰船流程）、RescueCoordinator.Helicopter.cs（直升机流程）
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
        // 任务注册表：正在执行自动搜救的单位 → 该单位的搜救任务状态。
        // 全模组唯一的任务状态存储，所有子模块共用。
        // ------------------------------------------------------------------
        private static readonly Dictionary<ObjectBase, RescueJob> Jobs = new Dictionary<ObjectBase, RescueJob>();

        // P1-O4/O5：Update() 每帧遍历的复用快照列表。快照只在本帧 Update 内
        // 使用、不存进任何 job/异步引用（tmp.md O4：先确认 Update() 不嵌套
        // 重入——地图视图 Postfix 单线程一次调用，遍历期间 RemoveJob/Start
        // 改的是 Jobs 字典，不影响本快照）。复用避免每帧 new List + 扩容。
        private static readonly List<ObjectBase> _updateUnitSnapshot = new List<ObjectBase>();

        // ------------------------------------------------------------------
        // 全局直升机目标模式偏好键（PlayerPrefs 持久化）。
        // ------------------------------------------------------------------
        private const string HelicopterSarTargetModePreference = "AutomaticSAR.HelicopterSarTargetMode";
        private const string HelicopterCompletionBehaviorPreference = "AutomaticSAR.HelicopterCompletionBehavior";
        private const string RescueIsolatedPilotsPreference = "AutomaticSAR.RescueIsolatedPilots";

        // ------------------------------------------------------------------
        // 全局直升机目标模式：NearestDownedPilot（孤立信标优先）或
        // NearestDistressBeacon（最近活动信标优先）。从 PlayerPrefs 读取，
        // 缺省为 NearestDownedPilot。
        // ------------------------------------------------------------------
        internal static HelicopterSarTargetMode HelicopterTargetMode
        {
            get
            {
                return PlayerPrefs.GetInt(HelicopterSarTargetModePreference, (int)HelicopterSarTargetMode.NearestDownedPilot) == (int)HelicopterSarTargetMode.NearestDistressBeacon
                    ? HelicopterSarTargetMode.NearestDistressBeacon
                    : HelicopterSarTargetMode.NearestDownedPilot;
            }
        }

        // ------------------------------------------------------------------
        // 全局直升机完成行为：ReturnToBase（默认）或 Loiter。PlayerPrefs 持久化。
        // ------------------------------------------------------------------
        internal static HelicopterCompletionBehavior HelicopterCompletionBehavior
        {
            get
            {
                return PlayerPrefs.GetInt(HelicopterCompletionBehaviorPreference, (int)HelicopterCompletionBehavior.ReturnToBase) == (int)HelicopterCompletionBehavior.Loiter
                    ? HelicopterCompletionBehavior.Loiter
                    : HelicopterCompletionBehavior.ReturnToBase;
            }
        }

        // ------------------------------------------------------------------
        // 舰船/潜艇是否搜救孤立信标（无残骸的落水飞行员）。PlayerPrefs 持久化。
        // ------------------------------------------------------------------
        internal static bool RescueIsolatedPilots
        {
            get
            {
                return PlayerPrefs.GetInt(RescueIsolatedPilotsPreference, 0) == 1;
            }
            set
            {
                if (RescueIsolatedPilots == value)
                {
                    return;
                }

                PlayerPrefs.SetInt(RescueIsolatedPilotsPreference, value ? 1 : 0);
                PlayerPrefs.Save();
            }
        }

        // ------------------------------------------------------------------
        // 返回指定单位当前是否在自动搜救任务中（Jobs 字典包含该单位）。
        // 供右键菜单（RescueContextMenu）显示"运行中/开始"状态。
        // ------------------------------------------------------------------
        internal static bool IsActive(ObjectBase unit)
        {
            return !IsNull(unit) && Jobs.ContainsKey(unit);
        }

        // ------------------------------------------------------------------
        // 开始自动搜救：校验单位合法性 → 创建 RescueJob → 清空旧航点 →
        // 直升机压到最低高度 / 潜艇配置潜望镜深度与前进车钟 → 派发第一个目标。
        // 直升机无活动信标时直接播报 NoActiveBeacons 并终止。
        // ------------------------------------------------------------------
        internal static void Start(ObjectBase unit)
        {
            if (!IsPlayerUnit(unit) || !CanPerformSar(unit))
            {
                return;
            }

            // 右键 Start 可能发生在帧驱动之外，先清一遍过期认领，
            // 避免场景切换/异常退出留下的软状态挡住新任务。
            PruneStaleClaims();

            // P2：Start 可能是右键菜单在帧驱动之外触发（也可能是恢复航段完成后
            // 帧内重启）。为确保本次启动读到"当前最新"的信标/沉船状态（而不是
            // 上一帧 Update 留下的快照，避免把刚被原生拾取的筏误判为仍存在），
            // 在这里强制失效一次帧索引，后续查询会惰性重建最新数据。
            InvalidateFrameTargetIndex();

            Helicopter helicopter = unit as Helicopter;
            bool usesSunkVesselDistressTargets = IsVesselOrSubmarine(unit);
            bool usesVtolAircraftTargets = IsVtolSarAircraft(unit);
            if ((helicopter != null || usesVtolAircraftTargets) && !HasActiveRafts())
            {
                ReportSarStatus(unit, "NoActiveBeacons");
                return;
            }

            // 若单位已经在任务中（Start 被重复触发），先释放旧认领再重建任务。
            if (Jobs.ContainsKey(unit))
            {
                RemoveJob(unit);
            }

            RescueJob job = new RescueJob
            {
                UsesSunkVesselDistressTargets = usesSunkVesselDistressTargets,
                UsesVtolAircraftTargets = usesVtolAircraftTargets
            };
            Jobs[unit] = job;
            unit.RemoveWaypoints();

            if (helicopter != null)
            {
                // 直升机高度由 UpdateHelicopterSarAltitude 按到目标的距离每帧管理
                // （>3 海里巡航高度、≤3 海里最低高度），不再在启动时固定为最低。
            }
            else if (usesVtolAircraftTargets)
            {
                // VTOL 鱼鹰的速度/高度由物理步 ApplyVtolApproachControl 按到信标的
                // 距离分档管理（>3 海里巡航、3~0.8 海里低空巡弋、≤0.8 海里 10 节），
                // 启动时不定高度。
            }
            else
            {
                ConfigureSubmarineForSar(unit as Submarine);
            }

            ReportSarStatus(unit, "Started");
            AssignNextTarget(unit, job);
        }

        // ------------------------------------------------------------------
        // 取消指定单位的自动搜救任务：从 Jobs 移除并记日志。
        // 由右键菜单"Running → 点击"或玩家命令（NotifyPlayerCommand）触发。
        // 注意：不会恢复玩家原有航点（README 有说明）。
        // ------------------------------------------------------------------
        internal static void Cancel(ObjectBase unit)
        {
            if (RemoveJob(unit))
            {
                Debug.Log("[AutomaticSAR] Automatic SAR cancelled for " + ((Component)unit).name + ".");
            }
        }

        // ------------------------------------------------------------------
        // 设置全局直升机目标模式并持久化到 PlayerPrefs。
        // 若值与当前相同则直接返回；否则保存并重启所有活动直升机任务
        // （RestartActiveHelicopterJobs），使新模式立即生效。
        // ------------------------------------------------------------------
        internal static void SetHelicopterTargetMode(HelicopterSarTargetMode mode)
        {
            int value = mode == HelicopterSarTargetMode.NearestDistressBeacon
                ? (int)HelicopterSarTargetMode.NearestDistressBeacon
                : (int)HelicopterSarTargetMode.NearestDownedPilot;
            if (PlayerPrefs.GetInt(HelicopterSarTargetModePreference, (int)HelicopterSarTargetMode.NearestDownedPilot) == value)
            {
                return;
            }

            PlayerPrefs.SetInt(HelicopterSarTargetModePreference, value);
            PlayerPrefs.Save();
            RestartActiveHelicopterJobs();
        }

        // ------------------------------------------------------------------
        // 设置全局直升机完成行为并持久化。切换不重启任务；在任务下一次
        // 自然完成/满载时读取最新值即可生效。
        // ------------------------------------------------------------------
        internal static void SetHelicopterCompletionBehavior(HelicopterCompletionBehavior behavior)
        {
            if (HelicopterCompletionBehavior == behavior)
            {
                return;
            }

            PlayerPrefs.SetInt(HelicopterCompletionBehaviorPreference, (int)behavior);
            PlayerPrefs.Save();
        }

        // ------------------------------------------------------------------
        // 切换舰船/潜艇是否搜救孤立信标。切换后，正在运行的舰船/潜艇任务会
        // 在下一帧重新派发目标时按新设置决定候选。
        // ------------------------------------------------------------------
        internal static void ToggleRescueIsolatedPilots()
        {
            RescueIsolatedPilots = !RescueIsolatedPilots;
        }

        // ------------------------------------------------------------------
        // 直升机目标模式切换后，对所有活动空中信标任务（直升机/VTOL 鱼鹰）重新
        // 派发最近信标：清空当前目标与计时，调用 AssignNearestRaft 按新模式重新选择。
        // P2：菜单触发（帧外）立即派发，先失效帧索引保证读到最新信标状态。
        // ------------------------------------------------------------------
        private static void RestartActiveHelicopterJobs()
        {
            InvalidateFrameTargetIndex();
            List<ObjectBase> airUnits = new List<ObjectBase>();
            foreach (ObjectBase unit in Jobs.Keys)
            {
                RescueJob job;
                if (Jobs.TryGetValue(unit, out job)
                    && !job.UsesSunkVesselDistressTargets
                    && (unit is Helicopter || job.UsesVtolAircraftTargets))
                {
                    airUnits.Add(unit);
                }
            }

            foreach (ObjectBase unit in airUnits)
            {
                RescueJob job;
                if (!Jobs.TryGetValue(unit, out job))
                {
                    continue;
                }

                ReleaseAllClaims(unit);
                unit.RemoveWaypoints();
                job.CurrentTarget = null;
                job.WaypointCompletedAt = -1f;
                AssignNearestRaft(unit, job);
            }
        }

        // ------------------------------------------------------------------
        // 每帧驱动（地图视图更新后调用）：遍历所有活动任务，
        //   1) 单位失效/被毁 → 移除任务；
        //   2) 直升机满员 → 返航；
        //   3) 舰船/潜艇 → UpdateSunkVesselRescue（沉船流程）；
        //   4) 直升机当前信标仍活动 → UpdateHelicopterRescue（等待/重试）；
        //   5) 信标消失 → 派发下一个目标。
        //
        // P1-O1：地图更新驱动期间派发/航点/返航命令都是模组自身发出，进入模组
        // 命令上下文，避免每个命令触发 StackTrace 构造。玩家 UI 命令发生在 UI
        // 事件回调（不在本方法栈内），不受上下文影响。
        // P1-O4：快照列表复用，避免每帧 new List（Clear/AddRange 与遍历同帧完成）。
        // P2：帧驱动开始时失效上一帧目标索引，本帧内查询惰性重建（帧内同步栈
        // 无原生穿插，索引与实时扫描等价）。
        // ------------------------------------------------------------------
        internal static void Update()
        {
            ModCommandContextEnter();
            try
            {
                InvalidateFrameTargetIndex();

                // 先清理失效认领：即使 Jobs 已为空，也要清掉可能残留的认领，
                // 避免下次 Start 时被旧软状态永久封锁目标。
                PruneStaleClaims();

                if (Jobs.Count == 0)
                {
                    return;
                }

                _updateUnitSnapshot.Clear();
                _updateUnitSnapshot.AddRange(Jobs.Keys);
                foreach (ObjectBase unit in _updateUnitSnapshot)
                {
                    RescueJob job;
                    if (!Jobs.TryGetValue(unit, out job))
                    {
                        continue;
                    }

                    if (IsNull(unit) || unit.IsDestroyed)
                    {
                        RemoveJob(unit);
                        continue;
                    }

                    bool isAirSarUnit = unit is Helicopter || job.UsesVtolAircraftTargets;
                    if (isAirSarUnit && IsTransportFull(unit))
                    {
                        ReturnFullHelicopterToBase(unit);
                        continue;
                    }

                    if (job.UsesSunkVesselDistressTargets)
                    {
                        UpdateSunkVesselRescue(unit, job);
                        continue;
                    }

                    if (RaftIsStillActive(job.CurrentTarget))
                    {
                        if (job.UsesVtolAircraftTargets)
                        {
                            UpdateVtolAircraftRescue(unit, job);
                        }
                        else
                        {
                            UpdateHelicopterRescue(unit as Helicopter, job);
                        }

                        continue;
                    }

                    AssignNextTarget(unit, job);
                }
            }
            finally
            {
                ModCommandContextExit();
            }
        }

        // ------------------------------------------------------------------
        // 按任务类型把"派发下一个目标"分派给对应实现：
        //   舰船/潜艇 → AssignNearestSunkVesselDistress（沉船区域）
        //   直升机     → AssignNearestRaft（最近信标）
        // ------------------------------------------------------------------
        private static void AssignNextTarget(ObjectBase unit, RescueJob job)
        {
            if (job.UsesSunkVesselDistressTargets)
            {
                AssignNearestSunkVesselDistress(unit, job);
                return;
            }

            AssignNearestRaft(unit, job);
        }
    }
}
