// ============================================================================
// 文件：RescueCoordinator.Claims.cs
// 职责：全局目标认领注册表（TargetClaims）与相关辅助方法。
//
// 设计：
//   - 现有 RescueCoordinator 已经是全模组唯一的静态协调器，因此不需要新建
//     后台服务；只需给现有 Jobs 增加一层“目标认领”软状态。
//   - 沉船/沉没潜艇目标：独占认领（一个 claimant），避免多艘舰船/潜艇抢同一
//     沉船区域导致重复航线和潜在碰撞。
//   - 信标目标：按容量认领。已认领空中单位（直升机/VTOL 鱼鹰）的剩余座位数之和
//     小于信标幸存者数时，允许再增加一架；否则认为已有足够运力，避免无谓的额外派发。
//   - 所有 Jobs.Remove 出口统一走 RemoveJob()，确保认领随任务退出释放。
//   - 认领只是软状态：每帧 Update 前做一次 PruneStaleClaims()，清理不再活动
//     的单位，避免异常路径导致目标被永久封锁。
// ============================================================================

using System;
using System.Collections.Generic;
using SeaPower;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // ------------------------------------------------------------------
        // 目标认领注册表：目标（沉船或信标）→ 当前认领该目标的单位列表。
        // 与 Jobs 一样是全局静态软状态，全模组唯一，主线程访问。
        // ------------------------------------------------------------------
        private static readonly Dictionary<ObjectBase, List<ObjectBase>> TargetClaims =
            new Dictionary<ObjectBase, List<ObjectBase>>();

        // ------------------------------------------------------------------
        // 统一移除任务入口：释放该单位全部目标认领，然后从 Jobs 移除。
        // 所有任务结束/取消/失败/销毁路径都必须经过这里，防止认领泄漏。
        // ------------------------------------------------------------------
        private static bool RemoveJob(ObjectBase unit)
        {
            if (IsNull(unit) || !Jobs.ContainsKey(unit))
            {
                return false;
            }

            ReleaseAllClaims(unit);
            Jobs.Remove(unit);
            return true;
        }

        // ------------------------------------------------------------------
        // 判断 unit 是否还能认领 target。
        //   沉船/沉没潜艇：未被任何人认领，或认领者就是 unit 自己。
        //   信标：已认领直升机的总剩余座位数不足以覆盖信标幸存者时允许再认领；
        //         unit 自己已经在认领列表中时恒为 true（重新派发同一目标场景）。
        // ------------------------------------------------------------------
        private static bool CanClaimTarget(ObjectBase unit, ObjectBase target)
        {
            if (IsNull(unit) || IsNull(target))
            {
                return false;
            }

            if (IsVesselOrSubmarine(target))
            {
                List<ObjectBase> claimants;
                return !TargetClaims.TryGetValue(target, out claimants) || claimants.Contains(unit);
            }

            // 舰船/潜艇搜救孤立信标（b 设置）：目标虽然是信标，但由舰船作为
            // 虚拟目标处理。舰船之间独占认领（一艘船去一个点），但忽略直升机
            // 对该信标的认领——船与直升机两类认领互不冲突。
            if (IsVesselOrSubmarine(unit))
            {
                List<ObjectBase> claimants;
                if (!TargetClaims.TryGetValue(target, out claimants))
                {
                    return true;
                }

                foreach (ObjectBase claimant in claimants)
                {
                    if (IsVesselOrSubmarine(claimant) && !ReferenceEquals(claimant, unit))
                    {
                        return false;
                    }
                }

                return true;
            }

            // 空中信标认领者：直升机与 VTOL 鱼鹰都按剩余运力认领（两者都不是
            // Vessel/Submarine，故前面两个分支不会命中）。
            bool isAirClaimant = unit is Helicopter || IsVtolSarAircraft(unit);
            if (!isAirClaimant)
            {
                return false;
            }

            // 容量为 0 的空中单位保留旧行为：没有可计算的剩余座位，不因认领被排除；
            // 只有明确配置了正容量且已满载的空中单位才禁止继续认领。
            bool hasConfiguredCapacity = unit._obp != null && unit._obp._transportCapacity > 0;
            if (hasConfiguredCapacity && GetRemainingTransportCapacity(unit) <= 0)
            {
                return false;
            }

            List<ObjectBase> raftClaimants;
            if (!TargetClaims.TryGetValue(target, out raftClaimants))
            {
                return true;
            }

            if (raftClaimants.Contains(unit))
            {
                return true;
            }

            int survivors = GetRaftSurvivorCount(target);
            bool hasAnyFullOrUncapacityClaimant = false;
            int coveredSeats = 0;
            foreach (ObjectBase claimant in raftClaimants)
            {
                if (!(claimant is Helicopter) && !IsVtolSarAircraft(claimant))
                {
                    continue;
                }

                bool hasCapacity = claimant._obp != null && claimant._obp._transportCapacity > 0;
                if (!hasCapacity)
                {
                    // 已有无容量配置的空中单位认领时，不做额外运力判断，
                    // 避免这类单位（旧行为）把目标容量判成 0 而永久排除其他机。
                    hasAnyFullOrUncapacityClaimant = true;
                    continue;
                }

                int remaining = GetRemainingTransportCapacity(claimant);
                if (remaining <= 0)
                {
                    hasAnyFullOrUncapacityClaimant = true;
                }
                else
                {
                    coveredSeats += remaining;
                }
            }

            // 只要已有任何无容量/已满载的直升机在认领，就允许继续派发，
            // 行为更接近原有“不限制多机前往同一信标”的宽松语义。
            if (hasAnyFullOrUncapacityClaimant)
            {
                return true;
            }

            return coveredSeats < survivors;
        }

        // ------------------------------------------------------------------
        // 登记单位对目标的一个认领。重复调用幂等。
        // ------------------------------------------------------------------
        private static void ClaimTarget(ObjectBase unit, ObjectBase target)
        {
            if (IsNull(unit) || IsNull(target))
            {
                return;
            }

            List<ObjectBase> claimants;
            if (!TargetClaims.TryGetValue(target, out claimants))
            {
                claimants = new List<ObjectBase>();
                TargetClaims[target] = claimants;
            }

            if (!claimants.Contains(unit))
            {
                claimants.Add(unit);
            }
        }

        // ------------------------------------------------------------------
        // 释放单位对单个目标的认领；列表为空时删除目标键。
        // ------------------------------------------------------------------
        private static void ReleaseTargetClaim(ObjectBase unit, ObjectBase target)
        {
            if (IsNull(unit) || IsNull(target))
            {
                return;
            }

            List<ObjectBase> claimants;
            if (!TargetClaims.TryGetValue(target, out claimants))
            {
                return;
            }

            claimants.Remove(unit);
            if (claimants.Count == 0)
            {
                TargetClaims.Remove(target);
            }
        }

        // ------------------------------------------------------------------
        // 释放单位持有的全部目标认领。在派发新目标/任务结束前调用。
        // ------------------------------------------------------------------
        private static void ReleaseAllClaims(ObjectBase unit)
        {
            if (IsNull(unit) || TargetClaims.Count == 0)
            {
                return;
            }

            List<ObjectBase> claimedTargets = null;
            foreach (KeyValuePair<ObjectBase, List<ObjectBase>> pair in TargetClaims)
            {
                if (pair.Value.Contains(unit))
                {
                    if (claimedTargets == null)
                    {
                        claimedTargets = new List<ObjectBase>();
                    }

                    claimedTargets.Add(pair.Key);
                }
            }

            if (claimedTargets == null)
            {
                return;
            }

            foreach (ObjectBase target in claimedTargets)
            {
                ReleaseTargetClaim(unit, target);
            }
        }

        // ------------------------------------------------------------------
        // 清理失效认领（软状态自修复）：
        //   - 认领单位已销毁/不在 Jobs 中；
        //   - 信标目标本身已销毁（沉船目标虽然 IsDestroyed=true，但仍是合法
        //     搜救区域，不能按销毁清理）。
        // 在每帧 Update 开始时调用，防止任何遗漏释放路径永久封锁目标。
        // ------------------------------------------------------------------
        private static void PruneStaleClaims()
        {
            if (TargetClaims.Count == 0)
            {
                return;
            }

            List<ObjectBase> targetsToRemove = null;
            foreach (KeyValuePair<ObjectBase, List<ObjectBase>> pair in TargetClaims)
            {
                ObjectBase target = pair.Key;
                bool targetInvalid = IsNull(target) || (!IsVesselOrSubmarine(target) && target.IsDestroyed);

                for (int index = pair.Value.Count - 1; index >= 0; index--)
                {
                    ObjectBase claimant = pair.Value[index];
                    if (targetInvalid
                        || IsNull(claimant)
                        || claimant.IsDestroyed
                        || !Jobs.ContainsKey(claimant))
                    {
                        pair.Value.RemoveAt(index);
                    }
                }

                if (pair.Value.Count == 0)
                {
                    if (targetsToRemove == null)
                    {
                        targetsToRemove = new List<ObjectBase>();
                    }

                    targetsToRemove.Add(target);
                }
            }

            if (targetsToRemove != null)
            {
                foreach (ObjectBase target in targetsToRemove)
                {
                    TargetClaims.Remove(target);
                }
            }
        }

        // ------------------------------------------------------------------
        // 信标上的幸存者数（与 CountActiveSurvivorsNear 使用同一属性）。
        // ------------------------------------------------------------------
        private static int GetRaftSurvivorCount(ObjectBase raft)
        {
            if (IsNull(raft))
            {
                return 0;
            }

            return Math.Max(0, raft._obp.CurrentTransportedOnBoard.Value);
        }

        // ------------------------------------------------------------------
        // 空中单位（直升机/VTOL 鱼鹰）当前剩余可载座位数（容量 - 已载人数，负数钳到 0）。
        // ------------------------------------------------------------------
        private static int GetRemainingTransportCapacity(ObjectBase unit)
        {
            if (IsNull(unit) || unit._obp == null)
            {
                return 0;
            }

            int capacity = unit._obp._transportCapacity;
            int transported = unit._obp.CurrentTransportedOnBoard.Value;
            return Math.Max(0, capacity - transported);
        }
    }
}
