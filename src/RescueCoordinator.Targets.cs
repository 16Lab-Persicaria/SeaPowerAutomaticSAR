// ============================================================================
// 文件：RescueCoordinator.Targets.cs
// 职责：目标（信标/沉船）的筛选、检测与活动性判定。
//
// 直升机信标选择（FindNearestActiveRaft）：
//   - 跳过陆地信标（坐标可能被战役存档损坏 + 原生拾取高度上限低于安全净空）；
//   - NearestDownedPilot 模式：优先选"不属于任何活动沉船区域"的孤立信标；
//   - NearestDistressBeacon 模式：直接选最近活动信标；
//   - 超出 RangeOnMap 航程的信标不进入候选。
//
// 沉船区域判定（IsActiveSunkVesselDistressTarget）：
//   - 沉船/沉没潜艇 + 0.4 海里（水平 XZ 距离，忽略 Y 深度）内有活动信标。
//
// 注意：区域匹配用 Unity 水平 XZ 距离而非 3D 距离，沉船沉底/倾覆后
// Y 轴可能相差数千米，但水平距离不变，必须继续保留该搜救目标。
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
        // 按当前直升机目标模式寻找最近活动信标（见文件头注释的规则）。
        // 返回 null 表示无候选（调用方据此结束任务）。
        // P2：遍历帧可达救生筏列表（非毁、非陆地，构建时已保证），消除每筏
        // 重复的 IsRaftOnLand 地形查询与全量列表构建。
        // ------------------------------------------------------------------
        private static ObjectBase FindNearestActiveRaft(ObjectBase unit)
        {
            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                return null;
            }

            ObjectBase nearest = null;
            ObjectBase nearestIsolated = null;
            float nearestSqrDistance = float.MaxValue;
            float nearestIsolatedSqrDistance = float.MaxValue;
            float rangeOnMap = unit.RangeOnMap.Value;
            float rangeOnMapSqr = rangeOnMap * rangeOnMap;
            bool useNearestDistressBeacon = HelicopterTargetMode == HelicopterSarTargetMode.NearestDistressBeacon;
            List<ObjectBase> reachableRafts = GetFrameReachableRafts();
            for (int i = 0; i < reachableRafts.Count; i++)
            {
                ObjectBase raft = reachableRafts[i];
                if (IsNull(raft) || raft.IsDestroyed)
                {
                    // 帧构建后原生可能销毁该筏；保守跳过（等价于原 IsDestroyed 判断）。
                    continue;
                }

                // 全局认领：已被足够直升机认领的信标不能派给下一架直升机。
                if (!CanClaimTarget(unit, raft))
                {
                    continue;
                }

                float distance = (((Component)raft).transform.position - ((Component)unit).transform.position).sqrMagnitude;
                if (!(rangeOnMap > 0f) || distance > rangeOnMapSqr)
                {
                    continue;
                }

                if (distance < nearestSqrDistance)
                {
                    nearestSqrDistance = distance;
                    nearest = raft;
                }

                bool belongsToSunkVesselSarArea = !useNearestDistressBeacon && IsRaftNearActiveSunkVesselDistress(raft);
                if (!belongsToSunkVesselSarArea && distance < nearestIsolatedSqrDistance)
                {
                    nearestIsolatedSqrDistance = distance;
                    nearestIsolated = raft;
                }
            }

            return nearestIsolated ?? nearest;
        }

        // ------------------------------------------------------------------
        // 沉船是否仍代表一个有效搜救区域：舰船/潜艇 + 已沉没 + 0.4 海里内
        // 存在活动信标（HasActiveRaftNear）。信标被原生拾取移除后返回 false，
        // 舰船/潜艇任务据此改派下一个目标。
        // ------------------------------------------------------------------
        private static bool IsActiveSunkVesselDistressTarget(ObjectBase vessel)
        {
            return IsVesselOrSubmarine(vessel) && !IsNull(vessel) && vessel.IsDestroyed && HasActiveRaftNear(vessel);
        }

        // ------------------------------------------------------------------
        // 信标是否属于任一活动沉船搜救区域（供直升机"孤立信标"判定）。
        // 陆地信标一律不属于任何沉船区域（坐标不可靠）。
        // P2：遍历帧活动沉船列表（每帧构建一次"0.4nm 内有可达筏的已毁沉船"），
        // 与原"逐艘实时 IsActiveSunkVesselDistressTarget 判定"使用同一帧数据，
        // 结果严格等价，但避免每筏 × 每沉船 × 每筏的三层扫描。
        // ------------------------------------------------------------------
        private static bool IsRaftNearActiveSunkVesselDistress(ObjectBase raft)
        {
            if (IsRaftOnLand(raft))
            {
                return false;
            }

            List<ObjectBase> activeSunkVessels = GetFrameActiveSunkVessels();
            for (int i = 0; i < activeSunkVessels.Count; i++)
            {
                ObjectBase vessel = activeSunkVessels[i];
                if (HorizontalDistanceInUnityUnits(vessel, raft) <= DistressRadiusUnity)
                {
                    return true;
                }
            }

            return false;
        }

        // ------------------------------------------------------------------
        // 信标是否为“孤立信标”（舰船/潜艇可搜救的落水飞行员）：
        //   活动、非陆地、不属于任何活动沉船搜救区域。
        // 仅当设置 RescueIsolatedPilots 开启时，舰船/潜艇才会把它作为虚拟目标。
        // ------------------------------------------------------------------
        private static bool IsIsolatedRaft(ObjectBase raft)
        {
            return !IsNull(raft)
                && !raft.IsDestroyed
                && !IsRaftOnLand(raft)
                && !IsRaftNearActiveSunkVesselDistress(raft);
        }

        // ------------------------------------------------------------------
        // 舰船/潜艇目标是否仍然有效：
        //   沉船/沉没潜艇 → 经典沉船区域判定；
        //   孤立信标       → 信标仍在活动列表且未被拾取移除。
        // ------------------------------------------------------------------
        private static bool IsActiveVesselTarget(ObjectBase target)
        {
            if (IsNull(target))
            {
                return false;
            }

            if (IsVesselOrSubmarine(target))
            {
                return IsActiveSunkVesselDistressTarget(target);
            }

            // 舰船目标可能是孤立信标（RescueIsolatedPilots 开启时派发）。
            return RaftIsStillActive(target) && IsIsolatedRaft(target);
        }

        // ------------------------------------------------------------------
        // 目标沉船 0.4 海里内是否有活动信标（重载：内部获取帧可达救生筏列表，
        // 供单次判定使用）。P2：走帧索引，避免重复全扫与地形查询。
        // ------------------------------------------------------------------
        private static bool HasActiveRaftNear(ObjectBase target)
        {
            return HasActiveRaftNear(target, GetReachableActiveRafts());
        }

        // ------------------------------------------------------------------
        // 目标沉船 0.4 海里内是否有活动信标（重载：使用调用方传入的
        // 活动信标快照，避免派发流程里多次重复扫描场景全部信标）。
        // ------------------------------------------------------------------
        private static bool HasActiveRaftNear(ObjectBase target, List<ObjectBase> activeRafts)
        {
            foreach (ObjectBase raft in activeRafts)
            {
                if (!IsNull(raft)
                    && HorizontalDistanceInUnityUnits(target, raft) <= DistressRadiusUnity
                    )
                {
                    return true;
                }
            }

            return false;
        }

        // ------------------------------------------------------------------
        // 获取沉船/沉没潜艇附近最近的活动信标坐标。
        // 舰船/潜艇路点不再直接使用沉船 getGeoPosition，而是使用该信标坐标，
        // 避免沉船坐标/显示偏移导致路点与真实救援点不一致。
        // 若目标本身是孤立信标，直接返回其自身坐标。
        // ------------------------------------------------------------------
        private static bool TryGetNearestActiveRaftPosition(ObjectBase target, out GeoPosition nearestPosition)
        {
            nearestPosition = default(GeoPosition);
            if (IsNull(target))
            {
                return false;
            }

            // 孤立信标作为虚拟目标：路点就是信标自身。
            if (!IsVesselOrSubmarine(target))
            {
                nearestPosition = target.getGeoPosition();
                return true;
            }

            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                return false;
            }

            bool found = false;
            float nearestSqr = float.MaxValue;
            Vector3 targetPosition = ((Component)target).transform.position;
            // P2：遍历帧可达救生筏列表（非毁、非陆地），等价于原"跳过毁坏/陆地"
            // 的实时全扫，但避免每个派发候选重复全扫与地形查询。
            List<ObjectBase> reachableRafts = GetFrameReachableRafts();
            for (int i = 0; i < reachableRafts.Count; i++)
            {
                ObjectBase raft = reachableRafts[i];
                if (IsNull(raft)
                    || raft.IsDestroyed
                    || HorizontalDistanceInUnityUnits(target, raft) > DistressRadiusUnity)
                {
                    continue;
                }

                float sqr = (((Component)raft).transform.position - targetPosition).sqrMagnitude;
                if (sqr < nearestSqr)
                {
                    nearestSqr = sqr;
                    nearestPosition = raft.getGeoPosition();
                    found = true;
                }
            }

            return found;
        }

        // ------------------------------------------------------------------
        // 获取可达（非陆地、未毁）活动信标快照列表，供目标筛选循环复用，
        // 避免每个候选重复遍历场景全部信标（平方级扫描）。
        // P2：返回帧内可达救生筏列表（EnsureFrameTargetIndex 惰性构建）。
        // 原实现每次调用全量重扫 + 逐筏地形查询；帧内多次调用等价且只查一次
        // 地形。返回的列表本帧内只读使用，调用方不得修改。
        // ------------------------------------------------------------------
        private static List<ObjectBase> GetReachableActiveRafts()
        {
            return GetFrameReachableRafts();
        }

        // ------------------------------------------------------------------
        // 统计目标附近仍载有幸存者的信标总数（跳过陆地信标）。
        // 用于处理阶段判断"是否拾取到新幸存者"（数量减少 → 重置 120 秒计时）。
        // 当目标本身是孤立信标时，直接读该信标的载员数。
        // ------------------------------------------------------------------
        private static int CountActiveSurvivorsNear(ObjectBase target)
        {
            if (IsNull(target))
            {
                return 0;
            }

            // 孤立信标作为舰船虚拟目标：目标本身就是信标，读自身载员。
            if (!IsVesselOrSubmarine(target))
            {
                return GetRaftSurvivorCount(target);
            }

            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                return 0;
            }

            int survivors = 0;
            // P2：遍历帧可达救生筏列表（非毁、非陆地），处理阶段每帧统计的
            // 地形查询与全扫合并为一次索引构建。
            List<ObjectBase> reachableRafts = GetFrameReachableRafts();
            for (int i = 0; i < reachableRafts.Count; i++)
            {
                ObjectBase raft = reachableRafts[i];
                if (!IsNull(raft)
                    && !raft.IsDestroyed
                    && HorizontalDistanceInUnityUnits(target, raft) <= DistressRadiusUnity)
                {
                    survivors += Math.Max(0, raft._obp.CurrentTransportedOnBoard.Value);
                }
            }

            return survivors;
        }

        // ------------------------------------------------------------------
        // 信标是否位于陆地：地形海拔 >0 视为不可达（直升机原生安全净空
        // 约 30 米，高于原生拾取高度上限约 17 米，物理上无法拾取）。
        // 地形查询异常时记 Warning 并视为不在陆地（保守）。
        //
        // P2：单次真实地形查询（core）。调用方优先走 IsRaftOnLand（帧缓存版），
        // 帧内同一筏只查询一次地形；IsRaftOnLandCore 是真正的查询逻辑。
        // ------------------------------------------------------------------
        private static bool IsRaftOnLand(ObjectBase raft)
        {
            return IsRaftOnLandCached(raft);
        }

        private static bool IsRaftOnLandCore(ObjectBase raft)
        {
            if (IsNull(raft))
            {
                return false;
            }

            try
            {
                return TerrainUtils.GetRealHeightInMetersAt(raft.getGeoPosition()) > 0f;
            }
            catch (Exception exception)
            {
                Debug.LogWarning("[AutomaticSAR] terrain check failed for " + ((Component)raft).name + ": " + exception.Message);
                return false;
            }
        }

        // ------------------------------------------------------------------
        // 信标是否仍在游戏的活动信标列表（未被原生拾取机制移除）。
        // 直升机任务每帧据此判断：信标消失 → 派发下一个目标。
        // P2：改为 O(1) 集合判定（帧索引 raftSet）；帧外（菜单 Start 等）首次
        // 访问会惰性构建索引，语义与实时全扫一致。
        // ------------------------------------------------------------------
        private static bool RaftIsStillActive(ObjectBase raft)
        {
            if (IsNull(raft) || raft.IsDestroyed)
            {
                return false;
            }

            return FrameRaftSetContains(raft);
        }

        // ------------------------------------------------------------------
        // 场景中是否存在至少一个可达（非陆地）活动信标。直升机启动时
        // 预检用：没有信标直接播报 NoActiveBeacons 结束。
        // P2：走帧可达列表（帧外调用惰性构建，语义一致）。
        // ------------------------------------------------------------------
        private static bool HasActiveRafts()
        {
            return GetFrameReachableRafts().Count > 0;
        }
    }
}
