// ============================================================================
// 文件：RescueCoordinator.Constants.cs
// 职责：RescueCoordinator 全部常量集中定义（供各 partial 文件共享）。
// 单位说明：海里 = 1852 米；Unity 高度 → 米 = ×67.200066；
// 节 → 米/游戏秒 = ×0.514444。
// ============================================================================

namespace AutomaticSAR
{
    internal static partial class RescueCoordinator
    {
        // --------------------------------------------------------------
        // 沉船—信标区域匹配
        // --------------------------------------------------------------

        /// <summary>沉船搜救区域半径（米）：0.4 海里。</summary>
        private const float DistressRadiusMeters = 0.4f * 1852f;

        /// <summary>沉船搜救区域半径（Unity 单位，米 × 0.0148809375）。</summary>
        private const float DistressRadiusUnity = DistressRadiusMeters * 0.0148809375f;

        // --------------------------------------------------------------
        // 直升机流程
        // --------------------------------------------------------------

        /// <summary>直升机接近减速起点（海里）：距信标 ≤0.3 海里起，速度上限
        /// 随距离线性下降（原生的 distToTarget×20 曲线只在最后约 0.22 海里才
        /// 生效，且 0.11 海里内就不再减速）。</summary>
        private const float HelicopterSlowDownDistanceNm = 0.3f;

        /// <summary>直升机接近减速终点（海里）：距信标 0.05 海里处到达最低接近
        /// 速度，更近时保持该速度（飞掠信标完成拾取），随后由下一个信标的新
        /// 航点接管。</summary>
        private const float HelicopterSlowDownEndDistanceNm = 0.05f;

        /// <summary>直升机最低接近速度（节）：低于原生信标拾取门限
        /// （ObjectBase.CheckForRaftPickUp 要求航速 ≤13 节），使直升机可在
        /// 飞掠信标时直接完成拾取。</summary>
        private const float HelicopterApproachSpeedInKnots = 10f;

        /// <summary>直升机下降距离（海里）：距当前信标 ≤3 海里才降到最低高度，
        /// 否则保持 SAR 巡航高度（见 UpdateHelicopterSarAltitude）。</summary>
        private const float HelicopterDescendDistanceNm = 3f;

        /// <summary>直升机 SAR 巡航高度（英尺）：固定 1000 ft。不采用单位的原生档——
        /// 原生把 WaypointHeightState.Cruise / AltitudeCorrection.Cruise 映射到
        /// _presetAltitudes 的倒数第二档，而直升机该档只是 ini [Physics] Altitudes 表里
        /// 最大的那一项（SH-3H = 10000 ft，Ceiling = 14700），不是真正的巡航高度。
        /// 1000 ft 通常不在档位表内，故直写 DesiredAltitude（Unity = 英尺 ÷ 220.47266）。</summary>
        private const float HelicopterCruiseAltitudeFeet = 1000f;

        /// <summary>直升机 SAR 航点外推距离（海里）：航点 = 信标沿“直升机→信标”
        /// 连线再向外推该距离的点（而不是信标本身，也不再是信标前方短停点）。
        /// 原生航点容差在高时间压缩下会放大到约 10 Unity（≈0.36 海里），指向
        /// 信标的航点在远处就会被判定完成、直升机随即悬停等待；外推 0.5 海里后
        /// 航点在任何压缩下都不会被提前完成，直升机因此以 10 节飞掠信标完成
        /// 搜救，信标被拾取移除后由 Core.Update 派发下一个信标的新航点。</summary>
        private const float HelicopterWaypointOvershootNm = 0.5f;

        // --------------------------------------------------------------
        // VTOL 支路（V-22 鱼鹰，仅适配创意工坊 3806466625）
        // 分档以到当前信标的距离为准；高度单位为英尺，换算 Unity = 英尺 ÷ 220.47266。
        // --------------------------------------------------------------

        /// <summary>VTOL 巡航档距离（海里）：距信标 > 该值保持巡航高度与最大巡航速度。</summary>
        private const float VtolCruiseDistanceNm = 3f;

        /// <summary>VTOL 救助档距离（海里）：距信标 ≤ 该值降到 10 节救助速度，由
        /// OspreyMechanics 悬停接管（其门限为命令速度 &lt;100 节）完成低速掠过拾取。</summary>
        private const float VtolRescueDistanceNm = 0.8f;

        /// <summary>VTOL 巡航高度（英尺）：2000 英尺。不走原生 20000 英尺巡航档
        /// （鱼鹰档位表只有 1000/3000，2000 不在表内，须直写 DesiredAltitude）。</summary>
        private const float VtolCruiseAltitudeFeet = 2000f;

        /// <summary>VTOL 低空高度（英尺）：20 英尺（原生拾取要求离海面 ≤55 英尺，
        /// OspreyMechanics 悬停也以 20 英尺为高度下限）。</summary>
        private const float VtolLowAltitudeFeet = 20f;

        /// <summary>VTOL 救助速度（节）：10 节（＜原生拾取门限 13 节）。</summary>
        private const float VtolRescueSpeedInKnots = 10f;

        /// <summary>Unity 高度 ↔ 英尺换算：Unity = 英尺 ÷ 220.47266
        /// （Aircraft.setPresetHeight 返回值 ×220.47266 即英尺，两向一致）。</summary>
        private const float UnityAltitudeToFeet = 220.47266f;

        /// <summary>鱼鹰 _speedValuesInMach 下标：无加力时数组为
        /// [Landing,Loiter,Cruise,Max]=[0.18,0.22,0.35,0.42]，故 3 = 最大、1 = 巡弋。</summary>
        private const int VtolMaxSpeedMachIndex = 3;

        /// <summary>鱼鹰巡弋速度下标（0.22 M ≈144 kn，＞100 节不触发悬停接管）。</summary>
        private const int VtolLoiterSpeedMachIndex = 1;

        // --------------------------------------------------------------
        // 舰船/潜艇处理阶段
        // --------------------------------------------------------------

        /// <summary>地形数据未知时的停车等待（游戏秒，一次性）。</summary>
        private const float TerrainPlanningWaitSeconds = 30f;

        /// <summary>处理/停车边界（米）：0.1 海里（进入即开始信标处理）。</summary>
        private const float TargetProcessingRadiusMeters = 0.1f * 1852f;

        /// <summary>低速接近速度（节）：速度降到该值后转 10 节定速接近（原 8 节）。</summary>
        private const float ApproachSpeedInKnots = 10f;

        /// <summary>减速触发距离（海里）：距目标 ≤0.6 海里且未降速 → 全速倒车。
        /// 0.32 按用户实测从 1 海里改回 0.6 海里；倒车已改为原生 setTelegraph(-1)
        /// 档位，0.6 海里内即可完成减速，无需提前到 1 海里。</summary>
        private const float SlowDownDistanceNm = 0.6f;

        /// <summary>目标处理超时（游戏秒）：船进入 0.6nm 减速区后，若在此时长内
        /// 未完成对当前目标的处理（信标被全部拾取），则播报 NoSafeRecoveryRoute
        /// 并停止 SAR。5 分钟 = 300 秒。</summary>
        private const float VesselProcessingTimeoutSeconds = 300f;

        /// <summary>潜艇上浮距离（海里）：距目标 ≤0.4 海里 → 水面（preset 0），
        /// 其余时间潜望镜深度（preset 1）。幂等深度规则（0.24），与减速规则同构：
        /// 每物理步只看距离直接设深度，无状态标志。原生拾取要求非潜航
        /// （ObjectBase.cs:2139 isSubmerged() 直接 return）。</summary>
        private const float SurfaceDistanceNm = 0.4f;

        // --------------------------------------------------------------
        // 单位换算
        // --------------------------------------------------------------

        /// <summary>Unity 高度单位 → 米。</summary>
        private const float UnityHeightToMeters = 67.200066f;

        /// <summary>英尺 → 米。</summary>
        private const float FeetToMeters = 0.3048f;

        /// <summary>所需水深的统一安全余量（英尺）：潜艇与水面舰在自身潜望镜
        /// 深度/吃水之外额外要求的水深。</summary>
        private const float DepthSafetyMarginFeet = 50f;

        // --------------------------------------------------------------
        // 航线验证与绕陆寻路
        // --------------------------------------------------------------

        /// <summary>航线采样步长（海里）：线段/净空检查的采样间隔。</summary>
        private const float RouteSampleIntervalNm = 0.1f;

        /// <summary>DEM/寻路像素间距（度）：0.5 海里 = 1/120 度（等距圆柱模型
        /// 1/60° = 1 海里，1 像素 = 0.5 海里）。A* 格点 = DEM 像素，一个格点
        /// 恰好对应一个地形数据点，消除格点/数据错位。</summary>
        private const float DemCellDegrees = 1f / 120f;

        /// <summary>每度像素数（= 1 / DemCellDegrees）。</summary>
        private const int DemPixelsPerDegree = 120;

        /// <summary>绕行航线首点距载具的最小距离（海里）= 1 个像素格。A* 起点
        /// 是船位取整到格子角点的结果，与真实船位最多差 0.5 海里，方向由取整
        /// 决定；把它当首航点会让船去够一个贴脸且方向随机的点。</summary>
        private const float RouteStartMinDistanceNm = 0.5f;

        /// <summary>同上，米（= RouteStartMinDistanceNm × 1852）。</summary>
        private const float RouteStartMinDistanceMeters = RouteStartMinDistanceNm * 1852f;

        /// <summary>绕行搜索节点上限：单向全局 A* 最多扩展的"不同格点"数量。
        /// 无矩形搜索下这是唯一资源预算；开放表耗尽或扩展满该值仍未找到目标
        /// 即失败（不做任何 f/距离剪枝）。0.5nm 像素格点下 200000 个扩展格点
        /// 的等效覆盖半径约 126 海里（√(200000/π)×0.5），对 SAR 场景足够。</summary>
        private const int DetourSearchNodeLimit = 200000;

        /// <summary>净空检查方向采样数（圆上等分点数）。</summary>
        private const int ClearanceDirectionSamples = 8;

        // --------------------------------------------------------------
        // 分级净空与贴岸软代价：让 A* 在"绝对不能走"与"可以走但不优先"
        // 之间做代价选择，而不是二值封死。
        //   - 浮点组（HardMinClearanceNm/PreferredClearanceNm）：供
        //     ValidateRoute / SimplifyRoute / 派发的连续真查（浮点采样）使用；
        //   - 像素组（HardRingPixels/PreferredRingPixels）：供搜索层像素化
        //     净空（EvaluatePixelClearance）使用，档位阈值语义一一对应。
        // --------------------------------------------------------------

        /// <summary>绝对不可通行的净空下限（海里）：中心点 + 该半径内环任一
        /// 采样触陆即拒绝格点（真查版用，浮点采样）。</summary>
        private const float HardMinClearanceNm = 0.5f;

        /// <summary>无罚金净空（海里）：达到该净空则不加贴岸软代价（真查版用，
        /// 浮点采样）。</summary>
        private const float PreferredClearanceNm = 1f;

        /// <summary>硬净空内环（像素）：搜索层像素化净空的硬禁区半径。
        /// 1 像素 = 0.5nm，与 HardMinClearanceNm=0.5nm 语义一致。</summary>
        private const int HardRingPixels = 1;

        /// <summary>无罚金净空中环（像素）：搜索层像素化净空的无代价半径。
        /// 2 像素 = 1nm，与 PreferredClearanceNm=1nm 语义一致。</summary>
        private const int PreferredRingPixels = 2;

        /// <summary>端点斜坡长度（海里）：距起点/终点 ≤ 该距离的格子，净空
        /// 要求从 0 线性升到完整硬环（避免端点贴岸被自身规则拒绝）。</summary>
        private const float EndpointRampNm = 2f;

        /// <summary>贴岸软代价权重（海里代价/海里缺额）：净空低于 1nm 时，
        /// 每缺 1 海里在节点 g 上加该权重。</summary>
        private const float SoftClearanceCostPerNm = 1f;
    }
}
