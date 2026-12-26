// ============================================================================
// 文件：RescueCoordinator.FrameIndex.cs —— P2 帧级目标索引（阶段三 P2）
// 职责：在 RescueCoordinator.Update() 驱动帧内建立并复用救生筏/地形查询索引，
//   消除稳定任务中重复的全量信标扫描与地形查询。
//
// 索引内容（tmp.md 3.2）：
//   - activeRafts   ：非毁坏、非陆地救生筏引用列表（替代各查询点的重复全扫）；
//   - raftSet       ：全部活动救生筏引用集合，使 RaftIsStillActive() 从线性查找
//                     降为 O(1)；
//   - raftOnLand    ：帧内每个救生筏的地形查询结果缓存（同一筏同帧只查一次
//                     TerrainUtils，地形在同一帧内不可能变化，结果与实时一致）。
//
// 失效策略（关键——保证行为等价）：
//   - RescueCoordinator.Update() 是 SceneMapViewModel.Update 的 Postfix，同步
//     执行期间没有任何原生代码穿插（原生拾取/对象更新只发生在物理步或原生
//     自己的 Update，不会嵌套在本方法栈内）。因此在 Update 开头构建的索引
//     与本帧内任意点"实时扫描场景列表"完全等价；
//   - 索引每帧失效重建（Update 开头置空，首次访问时惰性构建），天然覆盖
//     "救生筏被原生拾取、对象毁坏或场景变化"——下一帧必然重建；
//   - Start/切换设置等由右键菜单触发、发生在 Update 之外的路径：索引为 null
//     时惰性重建（EnsureFrameTargetIndex），保证帧外调用也能拿到当前真实状态。
//     注意帧外调用会构建并留下索引，下一帧 Update 开头强制失效，不会跨帧复用。
//
// 本文件只维护索引状态与构建逻辑；查询方法（RaftIsStillActive / IsRaftOnLand /
// GetReachableActiveRafts 等）在 RescueCoordinator.Targets.cs 中改为使用本索引。
// ============================================================================

using System.Collections.Generic;
using SeaPower;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // 帧索引缓存（null = 本帧尚未构建；Update 开头强制失效）。
        private static HashSet<ObjectBase> _frameRaftSet;
        private static List<ObjectBase> _frameReachableRafts;
        private static List<ObjectBase> _frameActiveSunkVessels;
        private static readonly Dictionary<ObjectBase, bool> _frameRaftOnLandCache =
            new Dictionary<ObjectBase, bool>();

        // P2：每帧驱动开始时失效全部帧索引，保证下一帧读到最新对象状态。
        private static void InvalidateFrameTargetIndex()
        {
            _frameRaftSet = null;
            _frameReachableRafts = null;
            _frameActiveSunkVessels = null;
            _frameRaftOnLandCache.Clear();
        }

        // 确保本帧索引已构建（惰性）：全量扫描一次对象管理器的救生筏列表，
        // 填充 raftSet（全部非毁救生筏，含陆地）、reachableRafts（非毁且非陆地）、
        // 并把每个筏的地形查询结果缓存进 raftOnLand（同一筏同帧最多一次地形查询）。
        // 若管理器不可用则置空集合并返回 false，调用方按"无活动信标"处理。
        private static bool EnsureFrameTargetIndex()
        {
            if (_frameRaftSet != null)
            {
                return true;
            }

            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                _frameRaftSet = new HashSet<ObjectBase>();
                _frameReachableRafts = new List<ObjectBase>();
                return false;
            }

            _frameRaftSet = new HashSet<ObjectBase>();
            _frameReachableRafts = new List<ObjectBase>();
            List<ObjectBase> rafts = manager._listOfAllRafts;
            for (int i = 0; i < rafts.Count; i++)
            {
                ObjectBase raft = rafts[i];
                if (IsNull(raft) || raft.IsDestroyed)
                {
                    continue;
                }

                _frameRaftSet.Add(raft);
                bool onLand;
                if (!_frameRaftOnLandCache.TryGetValue(raft, out onLand))
                {
                    onLand = IsRaftOnLandCore(raft);
                    _frameRaftOnLandCache.Add(raft, onLand);
                }

                if (!onLand)
                {
                    _frameReachableRafts.Add(raft);
                }
            }

            return true;
        }

        // 帧内活动沉船列表（懒构建）：已毁舰船/潜艇且 0.4 海里内有可达救生筏。
        // 供 IsRaftNearActiveSunkVesselDistress 使用，把"每筏 × 每沉船 × 每筏"
        // 的三层扫描降为"每帧一次构建 + 每筏遍历活动沉船"。构建与实时逐筏
        // 计算 IsActiveSunkVesselDistressTarget 使用同一帧数据，结果严格等价。
        private static List<ObjectBase> GetFrameActiveSunkVessels()
        {
            if (_frameActiveSunkVessels != null)
            {
                return _frameActiveSunkVessels;
            }

            EnsureFrameTargetIndex();
            _frameActiveSunkVessels = new List<ObjectBase>();
            ObjectsManager manager = GetObjectsManager();
            if (manager == null)
            {
                return _frameActiveSunkVessels;
            }

            List<ObjectBase> vessels = manager._listOfAllVesselObjects;
            for (int i = 0; i < vessels.Count; i++)
            {
                ObjectBase vessel = vessels[i];
                if (IsVesselOrSubmarine(vessel)
                    && !IsNull(vessel)
                    && vessel.IsDestroyed
                    && HasActiveRaftNear(vessel, _frameReachableRafts))
                {
                    _frameActiveSunkVessels.Add(vessel);
                }
            }

            return _frameActiveSunkVessels;
        }

        // P2：活动救生筏引用集合（O(1) 判定）。由 EnsureFrameTargetIndex 填充。
        private static bool FrameRaftSetContains(ObjectBase raft)
        {
            if (IsNull(raft) || raft.IsDestroyed)
            {
                return false;
            }

            EnsureFrameTargetIndex();
            return _frameRaftSet != null && _frameRaftSet.Contains(raft);
        }

        // P2：可达（非陆地）救生筏列表（帧内复用，避免每个查询点重新全扫+查地形）。
        private static List<ObjectBase> GetFrameReachableRafts()
        {
            EnsureFrameTargetIndex();
            return _frameReachableRafts;
        }

        // P2：帧内救生筏陆地判定缓存（同帧同筏只查一次地形）。外部查 raft 是否
        // 在陆地时应优先走此入口；真正的单次地形查询逻辑在 IsRaftOnLandCore。
        private static bool IsRaftOnLandCached(ObjectBase raft)
        {
            if (IsNull(raft))
            {
                return false;
            }

            bool onLand;
            if (_frameRaftOnLandCache.TryGetValue(raft, out onLand))
            {
                return onLand;
            }

            onLand = IsRaftOnLandCore(raft);
            _frameRaftOnLandCache.Add(raft, onLand);
            return onLand;
        }
    }
}
