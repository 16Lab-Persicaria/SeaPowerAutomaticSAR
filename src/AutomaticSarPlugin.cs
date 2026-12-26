// ============================================================================
// 文件：AutomaticSarPlugin.cs —— 模组入口与 Harmony 补丁挂载
// 职责：
//   1. AutomaticSarPlugin     ：AnchorChain 插件入口（PatchAll 挂载全部补丁）；
//   2. HelicopterSarTargetMode：直升机目标选择模式枚举；
//   3. RescueJob              ：单个搜救任务的全部运行时状态（跨模块共享）；
//   4. RescueContextMenu      ：右键菜单项构建（开始/取消/直升机模式设置）；
//   5. 全部 Harmony 补丁类     ：菜单挂载、每帧驱动、物理步制动、坐标修正、玩家命令检测。
//
// 业务逻辑（RescueCoordinator）已拆分为以下 partial 文件：
//   RescueCoordinator.Core.cs        —— 任务生命周期与每帧驱动
//   RescueCoordinator.Claims.cs      —— 全局目标认领注册表
//   RescueCoordinator.SunkVessel.cs  —— 舰船/潜艇沉船流程与 5 海里恢复
//   RescueCoordinator.Helicopter.cs  —— 直升机信标流程
//   RescueCoordinator.VtolAircraft.cs —— VTOL 鱼鹰（3806466625）信标支路与物理步分档
//   RescueCoordinator.Braking.cs     —— 舰船/潜艇闭环制动
//   RescueCoordinator.Targets.cs     —— 信标/沉船目标筛选
//   RescueCoordinator.Routing.cs     —— 航线构建/验证/绕陆
//   RescueCoordinator.AStar.cs       —— 双向 A* 数据结构
//   RescueCoordinator.Support.cs     —— 通用工具/派发/播报/玩家命令检测
//   RescueCoordinator.Constants.cs   —— 常量集中定义
// ============================================================================

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Reflection;
using System.Windows.Input;
using AnchorChain;
using HarmonyLib;
using SeaPower;
using SeapowerUI;
using SeapowerUI.ViewModels;
using UniRx;
using UnityEngine;

namespace AutomaticSAR
{
    // ------------------------------------------------------------------
    // 直升机全局目标选择模式：
    //   NearestDownedPilot   —— 孤立信标（不属于任何沉船区域）优先；
    //   NearestDistressBeacon—— 直接取最近的活动信标。
    // 存储于 PlayerPrefs，切换时重启所有活动直升机任务。
    // ------------------------------------------------------------------
    internal enum HelicopterSarTargetMode
    {
        NearestDownedPilot,
        NearestDistressBeacon
    }

    // ------------------------------------------------------------------
    // 直升机完成搜救后的行为：
    //   ReturnToBase —— 自动执行原生 Return to base；
    //   Loiter      —— 只结束 SAR，不发送任何命令（原生无航点即悬停）。
    // 存储于 PlayerPrefs。
    // ------------------------------------------------------------------
    internal enum HelicopterCompletionBehavior
    {
        ReturnToBase,
        Loiter
    }

    // ------------------------------------------------------------------
    // 插件入口：AnchorChain 加载时调用 TriggerEntryPoint，
    // 一次性 PatchAll 挂载本文件内全部 Harmony 补丁。
    // ------------------------------------------------------------------
    [ACPlugin("local.automatic-sar", "Automatic SAR", "0.1.0")]
    public sealed class AutomaticSarPlugin : IAnchorChainMod
    {
        private const string HarmonyId = "local.automatic-sar";
        private static bool initialized;

        // Applies this mod's Harmony patches once when AnchorChain loads it.
        // 补丁失败只记录并停用本次会话，不向 AnchorChain 抛出：AnchorChain 在
        // TriggerEntryPoint 抛异常时会重试整个插件，而重试前 initialized 仍为
        // false，于是形成无限重试并卡住加载画面。置位放在 finally，保证无论
        // 成败都只尝试一次。
        public void TriggerEntryPoint()
        {
            if (initialized)
            {
                return;
            }

            Debug.Log("[AutomaticSAR] Loaded.");

            try
            {
                new Harmony(HarmonyId).PatchAll();
            }
            catch (Exception exception)
            {
                Debug.LogError("[AutomaticSAR] PatchAll failed; Automatic SAR is disabled for this session. " + exception);
            }
            finally
            {
                initialized = true;
            }
        }
    }

    // ------------------------------------------------------------------
    // 单个搜救任务的全部运行时状态（舰船/潜艇与直升机共用）。
    // 字段说明见各字段注释；由 RescueCoordinator 各模块读写。
    // ------------------------------------------------------------------
    internal sealed class RescueJob
    {
        /// <summary>当前目标（沉船/沉没潜艇或信标）；null 表示未派发。</summary>
        internal ObjectBase CurrentTarget;

        /// <summary>true = 舰船/潜艇任务（沉船区域）；false = 空中信标任务（直升机/VTOL）。</summary>
        internal bool UsesSunkVesselDistressTargets;

        /// <summary>true = VTOL 鱼鹰任务（3806466625）：空中信标目标的独立支路，
        /// 速度/高度由物理步 ApplyVtolApproachControl 按到信标的距离分档管理，
        /// 与直升机支路不同。false = 直升机或舰船/潜艇任务。</summary>
        internal bool UsesVtolAircraftTargets;

        /// <summary>停车/等待标志：地形等待、路线失败停车期间置位，物理步减速
        /// 状态机不干预（保持 0 速命令）；派发新目标时清除。</summary>
        internal bool Parked;

        /// <summary>倒车日志节流时间戳（日志专用，不影响任何逻辑）。</summary>
        internal float LastBrakingLogAt = -1f;

        /// <summary>当前派发的航线（绕行/直达/恢复航段）。</summary>
        internal List<GeoPosition> Route;

        /// <summary>当前派发航线的最终目标坐标（沉船 SAR 时取最近信标坐标；
        /// 恢复航段为恢复点）。用于减速/处理阶段的距离判断，避免直接使用
        /// 沉船 getGeoPosition 的偏移导致路点/刹车位置不一致。</summary>
        internal GeoPosition? RouteTargetPosition;

        /// <summary>本次任务内不可达目标集合（不再重试）。</summary>
        internal HashSet<ObjectBase> UnreachableTargets = new HashSet<ObjectBase>();

        /// <summary>本轮候选存在"目标位置不安全"失败（失败播报键选择用）。</summary>
        internal bool HadUnsafeTargetPosition;

        /// <summary>本轮候选存在"无安全航线"失败（失败播报键选择用）。</summary>
        internal bool HadNoSafeTargetRoute;

        /// <summary>本轮候选存在"地形数据未知"失败（失败播报键选择用）。</summary>
        internal bool HadTerrainUnavailable;

        /// <summary>路线规划地形等待已超时（一次性，不再重复全扫描）。</summary>
        internal bool RoutePlanningWaitExpired;

        /// <summary>航点完成/进入处理阶段的时间戳（-1 = 未进入处理）；120 秒计时基准。</summary>
        internal float WaypointCompletedAt = -1f;

        /// <summary>舰船/潜艇：进入目标 0.6nm 减速区的时刻（-1 = 尚未进入）。
        /// 用于目标处理超时（VesselProcessingTimeoutSeconds）：进入 0.6nm 后
        /// 持续未完成当前目标处理则播报 NoSafeRecoveryRoute 并停止 SAR。
        /// 直升机不用此字段。</summary>
        internal float ProcessingTimeoutStartedAt = -1f;

        /// <summary>路线规划地形等待开始时间戳（-1 = 未开始）。</summary>
        internal float RoutePlanningStartedAt = -1f;

        /// <summary>直升机：外推航点被完成后是否已重发过一次（防卡死边沿标记，
        /// 避免无航点时每帧重建任务）。航点重新出现时由直升机主循环清零。</summary>
        internal bool HelicopterWaypointReissued;

        /// <summary>舰船：上次记录的区域内幸存者数（拾取检测基准）。</summary>
        internal int SurvivorsRemainingAtLastProgress;
    }

    // ------------------------------------------------------------------
    // 右键菜单：向可搜救单位添加 "Start automatic SAR" / "Automatic SAR running"
    // 以及全局直升机目标模式设置项。
    // ------------------------------------------------------------------
    internal static class RescueContextMenu
    {
        // Adds the SAR action and global helicopter target settings to an eligible unit's context menu.
        internal static void AddItems(TrulyObservableCollection<ContextMenuItem> menu, ObjectBase unit)
        {
            if (menu == null || (UnityEngine.Object)(object)unit == (UnityEngine.Object)null || !unit.IsPlayerObject || !RescueCoordinator.CanPerformSar(unit))
            {
                return;
            }

            if (RescueCoordinator.IsActive(unit))
            {
                menu.Add(CreateItem("Running", delegate { RescueCoordinator.Cancel(unit); }));
            }
            else
            {
                menu.Add(CreateItem("Start", delegate { RescueCoordinator.Start(unit); }));
            }

            menu.Add(CreateSarSettingsItem());
        }

        // Creates the global SAR setting hierarchy shared by all eligible units.
        // 结构要求：
        //   SAR setting
        //     ├─ Helicopters
        //     │   ├─ SAR target
        //     │   │   ├─ NearestDownedPilot
        //     │   │   └─ NearestDistressBeacon
        //     │   └─ Completion
        //     │       ├─ ReturnToBase
        //     │       └─ Loiter
        //     └─ Ships
        //         └─ SAR target
        //             └─ RescueIsolatedPilots
        private static ContextMenuItem CreateSarSettingsItem()
        {
            TrulyObservableCollection<ContextMenuItem> helicopterSarTargetItems = new TrulyObservableCollection<ContextMenuItem>
            {
                CreateModeItem("NearestDownedPilot", HelicopterSarTargetMode.NearestDownedPilot),
                CreateModeItem("NearestDistressBeacon", HelicopterSarTargetMode.NearestDistressBeacon)
            };

            TrulyObservableCollection<ContextMenuItem> completionItems = new TrulyObservableCollection<ContextMenuItem>
            {
                CreateCompletionItem("ReturnToBase", HelicopterCompletionBehavior.ReturnToBase),
                CreateCompletionItem("Loiter", HelicopterCompletionBehavior.Loiter)
            };

            TrulyObservableCollection<ContextMenuItem> helicopterItems = new TrulyObservableCollection<ContextMenuItem>
            {
                new ContextMenuItem("AutomaticSAR", "SARTarget", helicopterSarTargetItems),
                new ContextMenuItem("AutomaticSAR", "Completion", completionItems)
            };

            TrulyObservableCollection<ContextMenuItem> shipSarTargetItems = new TrulyObservableCollection<ContextMenuItem>
            {
                CreateBooleanItem("RescueIsolatedPilots", RescueCoordinator.RescueIsolatedPilots)
            };

            TrulyObservableCollection<ContextMenuItem> shipsItems = new TrulyObservableCollection<ContextMenuItem>
            {
                new ContextMenuItem("AutomaticSAR", "SARTarget", shipSarTargetItems)
            };

            TrulyObservableCollection<ContextMenuItem> settingsItems = new TrulyObservableCollection<ContextMenuItem>
            {
                new ContextMenuItem("AutomaticSAR", "Helicopters", helicopterItems),
                new ContextMenuItem("AutomaticSAR", "Ships", shipsItems)
            };
            return new ContextMenuItem("AutomaticSAR", "Settings", settingsItems);
        }

        // Creates one checkable helicopter target-mode item.
        private static ContextMenuItem CreateModeItem(string labelKey, HelicopterSarTargetMode mode)
        {
            return new ContextMenuItem(
                "AutomaticSAR",
                labelKey,
                null,
                new DelegateCommand((Action<object>)delegate { RescueCoordinator.SetHelicopterTargetMode(mode); }),
                null,
                new ReactiveProperty<bool>(RescueCoordinator.HelicopterTargetMode == mode).ToReadOnlyReactiveProperty());
        }

        // Creates one checkable helicopter completion-behavior item.
        private static ContextMenuItem CreateCompletionItem(string labelKey, HelicopterCompletionBehavior behavior)
        {
            return new ContextMenuItem(
                "AutomaticSAR",
                labelKey,
                null,
                new DelegateCommand((Action<object>)delegate { RescueCoordinator.SetHelicopterCompletionBehavior(behavior); }),
                null,
                new ReactiveProperty<bool>(RescueCoordinator.HelicopterCompletionBehavior == behavior).ToReadOnlyReactiveProperty());
        }

        // Creates one checkable boolean setting item.
        private static ContextMenuItem CreateBooleanItem(string labelKey, bool isChecked)
        {
            return new ContextMenuItem(
                "AutomaticSAR",
                labelKey,
                null,
                new DelegateCommand((Action<object>)delegate { RescueCoordinator.ToggleRescueIsolatedPilots(); }),
                null,
                new ReactiveProperty<bool>(isChecked).ToReadOnlyReactiveProperty());
        }

        // Creates one context-menu command backed by an action delegate.
        private static ContextMenuItem CreateItem(string labelKey, Action action)
        {
            return new ContextMenuItem(
                "AutomaticSAR",
                labelKey,
                null,
                new DelegateCommand((Action<object>)delegate { action(); }),
                null,
                null,
                null,
                null,
                null,
                null,
                null);
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：向单位详细面板右键菜单追加 SAR 命令。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(ObjectBaseViewModel), "GetContextMenuItems")]
    internal static class ObjectBaseContextMenuPatch
    {
        // Adds SAR commands to the detailed object context menu.
        private static void Postfix(ObjectBase ____objectBase, TrulyObservableCollection<ContextMenuItem> __result)
        {
            RescueContextMenu.AddItems(__result, ____objectBase);
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：向战术地图单位右键菜单追加 SAR 命令。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(MapUnitViewModel), "GetContextMenuItems")]
    internal static class MapUnitContextMenuPatch
    {
        // Adds SAR commands to the tactical-map unit context menu.
        private static void Postfix(MapUnitViewModel __instance, TrulyObservableCollection<ContextMenuItem> __result)
        {
            ObjectBase unit = __instance != null && __instance.Unit != null ? __instance.Unit.BaseObject : null;
            RescueContextMenu.AddItems(__result, unit);
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：每帧驱动 —— 地图视图更新后推进所有活动 SAR 任务。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(SceneMapViewModel), "Update")]
    internal static class RescueQueueUpdatePatch
    {
        // Advances active SAR jobs after each map-view update.
        private static void Postfix()
        {
            RescueCoordinator.Update();
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：倾覆沉船坐标修正 —— 沉没且失去控制的舰船/潜艇在
    // 中心地形格改变时跳过原生坐标重投影，导致永久整格偏移；此处补做
    // 原生同款重投影（仅当 _lastCenterTile 与当前中心格不同时）。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(ObjectBase), "OnFixedUpdate")]
    internal static class CapsizedWreckCoordinateCorrectionPatch
    {
        // Sea Power normally reprojects an object from its GeoPosition when the center tile changes,
        // but skips that step after a capsized vessel loses _hasControl. The uncorrected transform is
        // then converted back into GeoPosition using the new tile, permanently adding a whole-tile
        // offset. Apply the same native reprojection for sunk vessels/submarines before that conversion.
        private static void Prefix(ObjectBase __instance)
        {
            if (__instance == null
                || !__instance._canUpdate
                || __instance._teleportProtection
                || __instance.Disabled
                || !__instance.IsDestroyed
                || __instance._hasControl
                || !(__instance is Vessel || __instance is Submarine)
                || __instance._lastCenterTile == Globals._currentCenterTile)
            {
                return;
            }

            GeoPosition preservedGeoPosition = __instance.getGeoPosition();
            __instance.transform.position = Utils.longLatToLocalV3(preservedGeoPosition, Globals._currentCenterTile);
            __instance._lastCenterTile = Globals._currentCenterTile;
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：水面舰物理步前置 —— 每物理步移动前执行 SAR 制动控制。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(Vessel), "OnFixedUpdate")]
    internal static class VesselSarPhysicsPatch
    {
        private static void Prefix(Vessel __instance)
        {
            RescueCoordinator.OnUnitFixedUpdate(__instance);
        }

    }

    // ------------------------------------------------------------------
    // Harmony 补丁：潜艇物理步前置 —— 每物理步移动前执行 SAR 制动控制。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(Submarine), "OnFixedUpdate")]
    internal static class SubmarineSarPhysicsPatch
    {
        private static void Prefix(Submarine __instance)
        {
            RescueCoordinator.OnUnitFixedUpdate(__instance);
        }

    }

    // ------------------------------------------------------------------
    // Harmony 补丁：直升机接近减速 —— 原生每次算完速度上限
    // （HelicopterFlightControlSystem.applyAIInputs）后，对正在执行自动 SAR
    // 且尚未到达航点的直升机用模组线性接近曲线覆盖该值（0.4 海里起减速、
    // 0.1 海里起 10 节），使直升机在航点前自行减速，而不是等航点完成后
    // 由原生悬停刹停。曲线与生效条件见 RescueCoordinator.Helicopter.cs。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(HelicopterFlightControlSystem), "applyAIInputs")]
    internal static class HelicopterApproachDecelerationPatch
    {
        // Replaces the native distance curve for SAR helicopters on approach.
        private static void Postfix(HelicopterFlightControlSystem __instance)
        {
            RescueCoordinator.ApplyHelicopterApproachDeceleration(__instance);
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：VTOL 鱼鹰判档 —— 每物理步（Aircraft.OnFixedUpdate 前缀）按到
    // 当前信标的距离下发速度/高度命令。直升机有自己的 OnFixedUpdate 重载，本前缀
    // 只对 Aircraft 实例触发，不影响直升机支路；判档逻辑见
    // RescueCoordinator.VtolAircraft.cs。
    // ------------------------------------------------------------------
    [HarmonyPatch(typeof(Aircraft), "OnFixedUpdate")]
    internal static class VtolAircraftPhysicsPatch
    {
        private static void Prefix(Aircraft __instance)
        {
            RescueCoordinator.ApplyVtolApproachControl(__instance);
        }
    }

    // ------------------------------------------------------------------
    // Harmony 补丁：玩家命令检测 —— 玩家通过 UI 直接下达航路/速度/车钟/
    // 高度等命令时取消自动 SAR（模组自身与原生自动化的调用不受影响，
    // 由 RescueCoordinator.WasCalledDirectlyFromGameUi 的调用栈分析区分）。
    // ------------------------------------------------------------------
    [HarmonyPatch]
    internal static class PlayerCommandPatch
    {
        // Selects player-command methods that can override automatic SAR.
        private static IEnumerable<MethodBase> TargetMethods()
        {
            BindingFlags flags = BindingFlags.Instance | BindingFlags.Public;
            foreach (MethodInfo method in typeof(ObjectBase).GetMethods(flags))
            {
                if (method.IsGenericMethodDefinition)
                {
                    // SetSpeedCommand<T>(in T) 是转发壳，实际命令都落到
                    // SetSpeedCommand(in SpeedRequest)；泛型定义不打补丁。
                    continue;
                }

                if (method.Name == "setWaypointTask"
                    || method.Name == "SetWaypointTask"
                    || method.Name == "SetAttackAtWaypointTask"
                    || method.Name == "RemoveWaypoints"
                    || method.Name == "setOrder"
                    || method.Name == "SetSpeedCommand")
                {
                    yield return method;
                }
            }

            yield return AccessTools.Method(typeof(Helicopter), "setPresetHeight");
            yield return AccessTools.Method(typeof(Vessel), "setTelegraph");
            yield return AccessTools.Method(typeof(Submarine), "setTelegraph");
        }

        // Detects a manual command before Sea Power applies it.
        private static void Prefix(ObjectBase __instance)
        {
            RescueCoordinator.NotifyPlayerCommand(__instance as ObjectBase);
        }
    }
}
