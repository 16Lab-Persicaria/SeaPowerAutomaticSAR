// ============================================================================
// 文件：RescueCoordinator.Terrain.cs
// 职责：地形高度查询的场级缓存，供寻路搜索层使用。
//
// 目标：搜索上限放宽到 200000 像素格点后，不能让每个格点（及其净空环采样）
// 都反复走带锁的 TerrainUtils.GetHeightAt。本文件提供全局原始高度缓存：
//
//   - 以 0.5 海里 DEM 网格固定坐标 (ix, iy) 为键、long 打包，缓存
//     GetHeightAt 的返回值（Unity 高度）。同一点跨目标、跨轮次复用；
//   - Unknown（≤ -9999f）不写入缓存，避免地形尚未加载时把暂时缺数据
//     永久当成安全或阻塞；
//   - 任务时间回退（missionSessionTime 变小 = 重开任务）时清空整表。
//
// 注：DEM 句柄直读（跳过 GetHeightAt 直接读 chunk._data）因 mod 引用集不含
// Unity.Collections / Unity.Mathematics（UncompressedDEMChunk 成员类型所需）
// 而不可行，仓库已知教训（CS0012）；缓存已提供跨搜索复用的大部分提速。
//
// 语义铁律：
//   - 缓存不得改变"一个格点需要检查哪些采样点"的规则；
//   - 搜索层可用本场，提交前的 ValidateRoute / SimplifyRoute 仍走
//     GetHeightAt 真查（本文件不介入线段验证）。
// ============================================================================

using System;
using System.Collections.Generic;
using SeaPower;
using UnityEngine;

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        /// <summary>缓存 TTL（游戏秒）：超过该时长的条目视为过期（地形加载可能
        /// 改变旧判定，尤其 Unknown 缺失后数据到达）。</summary>
        private const float TerrainCacheTtlSeconds = 120f;

        // 全局原始高度缓存：键 = (ix, iy) long 打包；值 = (高度, 记录时间)。
        private struct HeightCacheEntry
        {
            internal float Height;
            internal float RecordedAt;
        }

        private static readonly Dictionary<long, HeightCacheEntry> _terrainHeightCache = new Dictionary<long, HeightCacheEntry>();

        // ------------------------------------------------------------------
        // 0.5 海里 DEM 固定格点键（等距圆柱模型 1/60°=1nm）：直接由整数像素
        // 坐标打包，不再经过"像素 → 经纬度 → 除回像素"的往返。ix 向东、
        // iy 向北；允许负值（西经/南纬）。
        // ------------------------------------------------------------------
        private static long DemGridKeyOfPixel(int ix, int iy)
        {
            return ((long)ix << 32) | (uint)iy;
        }

        // ------------------------------------------------------------------
        // 取得地形高度（搜索层入口）：先查全局缓存（未过期），未命中则调
        // GetHeightAt 并写入缓存；Unknown 不写缓存。
        // 任务时间回退（missionSessionTime 变小）时清空整表，避免重开任务后
        // 旧数据污染新任务。
        // ------------------------------------------------------------------
        private static float GetCachedTerrainHeightAtPixel(int ix, int iy)
        {
            long key = DemGridKeyOfPixel(ix, iy);
            HeightCacheEntry entry;
            if (_terrainHeightCache.TryGetValue(key, out entry))
            {
                if (GameTime.missionSessionTime < entry.RecordedAt)
                {
                    // 时间回退：重开任务，清空后按新任务重新查询。
                    _terrainHeightCache.Clear();
                }
                else if (GameTime.missionSessionTime - entry.RecordedAt < TerrainCacheTtlSeconds)
                {
                    return entry.Height;
                }
            }

            float height = TerrainUtils.GetHeightAt(PixelToGeoPosition(ix, iy));

            // Unknown 不写缓存：地形数据可能稍后加载，写入会把暂时缺失
            // 永久当成安全/阻塞。
            if (height > -9999f)
            {
                _terrainHeightCache[key] = new HeightCacheEntry
                {
                    Height = height,
                    RecordedAt = GameTime.missionSessionTime
                };
            }

            return height;
        }
    }
}
