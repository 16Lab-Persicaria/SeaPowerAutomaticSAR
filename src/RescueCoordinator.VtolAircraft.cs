// ============================================================================
// 文件：RescueCoordinator.VtolAircraft.cs
// 职责：VTOL（V-22 鱼鹰，创意工坊 3806466625）的自动 SAR 支路。
//
// 为什么需要单独支路：鱼鹰 ini 是 UnitType=VTOL，引擎
// (SimpleObjectParameters.ReadObjectType) 先把 vtol/stol 归一化成 "aircraft"，
// 于是实例是 SeaPower.Aircraft 而非 Helicopter。直升机的速度逻辑挂在
// Helicopter 自有的 HelicopterFlightControlSystem(_hfcs) 上（只由 HelicopterLoader
// 构造），这些成员在 Aircraft 上不存在也不被调用，因此挂在
// HelicopterFlightControlSystem.applyAIInputs 的直升机减速补丁对鱼鹰永不触发，
// 不能复用直升机支路。
//
// 速度/高度面（每物理步，Aircraft.OnFixedUpdate 前缀）：
//   - 速度：SetSpeedCommand(SpeedRequest.Mach/Knots(...))。Aircraft.OnFixedUpdate
//     每步把 SpeedCommand 换算成 Motioncontroller.CommandVelocity；
//   - 高度：直接写 DesiredAltitude.Value。2000 ft / 20 ft 不在鱼鹰档位表
//     (Altitudes=20,200,500,1000,3000,6000,10000,20000 + cruise 20000 + ceiling 25000)
//     内，不能用 setPresetHeight；Unity 高度 = 英尺 / 220.47266。
//
// 关键：低速悬停由 OspreyMechanics(OspreyRig) 的 HoverFlight 接管——其
// MechanicsCore.LowSpeedRequired 在 Motioncontroller.CommandVelocity < 100 节时返回
// true，HoverFlight 前缀即跳过原生固定翼物理，自己按 CommandVelocity + DesiredAltitude
// 驱动悬停（高度下限 20 ft，与鱼鹰"Low-speed rescue"菜单项一致）。故 10 节救助档会让
// 鱼鹰低速/悬停掠过信标，由原生拾取（航速 ≤13 节、离海面 ≤0.2495 Unity、水平 ≤0.15 nm）
// 完成搜救。鱼鹰档位数组无加力，为 [Landing,Loiter,Cruise,Max]=[0.18,0.22,0.35,0.42]。
//
// 分档（距离基准 = 到当前信标，不是到航点）：
//   d > 3 nm          高度 2000 ft，速度 最大（0.42 M ≈275 kn）
//   0.8 < d ≤ 3 nm    高度   20 ft，速度 巡弋（0.22 M ≈144 kn，>100 kn 不触发悬停）
//   d ≤ 0.8 nm        高度   20 ft，速度 10 kn（<100 kn → OspreyMechanics 悬停接管）
//
// 航点沿用直升机自己的 0.5 nm 外推（沿"机→信标"连线越过信标，高度档 Current）：
// 指向信标本身的航点会在高压缩下的原生容差内被提前完成，外推后航线穿越信标，
// 拾取发生在过顶过程，信标移除后由 Core.Update 派发下一个。
//
// 依赖：RescueCoordinator.Helicopter.cs（选靶/航点复用）、RescueCoordinator.Support.cs（通用）。
// ============================================================================

using System;
using SeaPower;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 单位是否为可自动 SAR 的 VTOL 鱼鹰：Aircraft 且 Ap._isVTOL，且
        // OspreyMechanics(OspreyRig) 的每机悬停组件在场（低速悬停接管的唯一依据）。
        // 只适配创意工坊 3806466625，不宣称支持任意 VTOL：没有 OspreyMechanics
        // 的 Aircraft 不会被接纳（原生固定翼模型无法悬停，任务必然失败）。
        // ------------------------------------------------------------------
        internal static bool IsVtolSarAircraft(ObjectBase unit)
        {
            Aircraft aircraft = unit as Aircraft;
            return aircraft != null
                && !IsNull(aircraft)
                && aircraft.Ap != null
                && aircraft.Ap._isVTOL
                && HasOspreyHoverMechanics(aircraft);
        }

        // ------------------------------------------------------------------
        // OspreyMechanics(OspreyMechanics.dll) 是独立的 AnchorChain 插件，本模组
        // 不引用其程序集，故按类型全名 "OspreyRig.Controller" 探测。该组件由
        // OspreyMechanics 的 Controller 在 Aircraft.OnUpdateEveryFrame 首帧 eager
        // AddComponent 到单位 GameObject，登录即存在；HoverFlight 的每个钩子都以
        // Hooks.Get(unit) != null（即该组件在场）为先决条件。
        //
        // 解析方式：只扫描该机自身的 MonoBehaviour 组件比对类型全名，**不用**
        // AccessTools.TypeByName——后者要遍历全部程序集并 GetTypes()，在右键打开
        // 菜单（GetContextMenuItems 后置补丁）首次调用时会造成明显卡顿。类型只在
        // VTOL 飞机上首次查询时解析一次并缓存。
        // ------------------------------------------------------------------
        private const string OspreyControllerTypeName = "OspreyRig.Controller";

        private static Type _ospreyControllerType;
        private static bool _ospreyControllerTypeResolved;

        private static void ResolveOspreyControllerType(ObjectBase unit)
        {
            if (_ospreyControllerTypeResolved)
            {
                return;
            }

            MonoBehaviour[] components = ((Component)unit).gameObject.GetComponents<MonoBehaviour>();
            for (int i = 0; i < components.Length; i++)
            {
                MonoBehaviour component = components[i];
                if (component != null && component.GetType().FullName == OspreyControllerTypeName)
                {
                    _ospreyControllerType = component.GetType();
                    _ospreyControllerTypeResolved = true;
                    return;
                }
            }
        }

        private static bool HasOspreyHoverMechanics(ObjectBase unit)
        {
            if (IsNull(unit))
            {
                return false;
            }

            ResolveOspreyControllerType(unit);
            if (_ospreyControllerType == null)
            {
                return false;
            }

            return ((Component)unit).gameObject.GetComponent(_ospreyControllerType) != null;
        }

        // ------------------------------------------------------------------
        // VTOL 任务每帧驱动：速度/高度分档由物理步 ApplyVtolApproachControl 承担，
        // 本方法只做外推航点被完成后的兜底重发（与直升机同构，共用
        // UpdateRaftWaypointRescue）。
        // ------------------------------------------------------------------
        private static void UpdateVtolAircraftRescue(ObjectBase aircraft, RescueJob job)
        {
            UpdateRaftWaypointRescue(aircraft, job);
        }

        // ------------------------------------------------------------------
        // VTOL 判档与下发（每物理步，Aircraft.OnFixedUpdate 前缀驱动）。
        //
        // 为什么放物理步而不是每渲染帧：100× 时间压缩下一渲染帧可能跨整个档位，
        // 只在帧上判档会让鱼鹰带着旧档飞过信标。物理步与飞机速度/高度更新同频，
        // 与舰船/潜艇的幂等制动规则同一节奏。
        //
        // 覆盖范围只限"正在执行自动 SAR 的鱼鹰"，其余 Aircraft（含 AI/敌机/民航）
        // 与直升机一律不碰（Helicopter 有自己的 OnFixedUpdate 重载，本前缀不会对其触发）。
        // ------------------------------------------------------------------
        internal static void ApplyVtolApproachControl(Aircraft aircraft)
        {
            if (Jobs.Count == 0)
            {
                return;
            }

            ModCommandContextEnter();
            try
            {
                if (IsNull(aircraft) || !aircraft.HasControl)
                {
                    return;
                }

                RescueJob job;
                if (!Jobs.TryGetValue(aircraft, out job) || !job.UsesVtolAircraftTargets)
                {
                    return;
                }

                // 停车/等待（地形等待、失败停车）与对敌对齐期间不干预。
                if (job.Parked || aircraft.Aligning)
                {
                    return;
                }

                ObjectBase raft = job.CurrentTarget;
                if (raft == null || IsNull(raft) || raft.IsDestroyed)
                {
                    return;
                }

                // 完成行为若为返回基地，交回原生着陆逻辑。
                if (aircraft.CurrentOrder.HasValue
                    && aircraft.CurrentOrder.Value != null
                    && aircraft.CurrentOrder.Value.OrderType == Order.Type.ReturnToBase)
                {
                    return;
                }

                float distanceMeters = DistanceInMeters(aircraft, raft);
                bool cruise = distanceMeters > VtolCruiseDistanceNm * 1852f;

                SetVtolAltitude(aircraft, cruise ? VtolCruiseAltitudeFeet : VtolLowAltitudeFeet);

                if (cruise)
                {
                    SetVtolMachSpeed(aircraft, VtolMaxSpeedMachIndex);
                }
                else if (distanceMeters > VtolRescueDistanceNm * 1852f)
                {
                    SetVtolMachSpeed(aircraft, VtolLoiterSpeedMachIndex);
                }
                else
                {
                    SetVtolKnotSpeed(aircraft, VtolRescueSpeedInKnots);
                }
            }
            finally
            {
                ModCommandContextExit();
            }
        }

        // ------------------------------------------------------------------
        // 幂等设置高度（Unity 单位）：DesiredAltitude 已等于目标档时不下发。
        // 英尺 → Unity = ÷220.47266。
        // ------------------------------------------------------------------
        private static void SetVtolAltitude(Aircraft aircraft, float altitudeFeet)
        {
            float targetUnityAltitude = altitudeFeet / UnityAltitudeToFeet;
            if (Mathf.Abs(aircraft.DesiredAltitude.Value - targetUnityAltitude) < 0.0001f)
            {
                return;
            }

            aircraft.DesiredAltitude.Value = targetUnityAltitude;
        }

        // ------------------------------------------------------------------
        // 幂等设置马赫速度命令：当前命令已是同一马赫值时不下发。
        // 数组越界（非鱼鹰档位表）时退化为按最大前进速度定速，避免 IndexOutOfRange。
        // ------------------------------------------------------------------
        private static void SetVtolMachSpeed(Aircraft aircraft, int machIndex)
        {
            float[] speedValuesInMach = aircraft.Ap != null ? aircraft.Ap._speedValuesInMach : null;
            if (speedValuesInMach == null || machIndex < 0 || machIndex >= speedValuesInMach.Length)
            {
                // 档位表缺失（非鱼鹰配置）：退化为按最大前进速度定速；Ap 也缺失时不下发。
                if (aircraft.Ap != null)
                {
                    SetVtolKnotSpeed(aircraft, aircraft.MaxForwardSpeedInKnots);
                }

                return;
            }

            float speedInMach = speedValuesInMach[machIndex];
            if (IsSpeedRequestAt(aircraft, SpeedKind.Mach, speedInMach, 0.0001f))
            {
                return;
            }

            SpeedRequest request = SpeedRequest.Mach(speedInMach);
            aircraft.SetSpeedCommand(in request);
        }

        // ------------------------------------------------------------------
        // 幂等设置定速命令（节）：当前命令已是同一速度时不下发。
        // ------------------------------------------------------------------
        private static void SetVtolKnotSpeed(Aircraft aircraft, float speedInKnots)
        {
            if (IsSpeedRequestAt(aircraft, SpeedKind.Constant, speedInKnots, 0.01f))
            {
                return;
            }

            SpeedRequest request = SpeedRequest.Knots(speedInKnots);
            aircraft.SetSpeedCommand(in request);
        }
    }
}
