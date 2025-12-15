"""
障礙物管理器模組 - 整合閉環檢測優化版
實現智能網格線分段避障，結合 Kimera VIO 風格的閉環檢測優化

核心功能：
1. 網格線智能分段避障
2. 閉環檢測（重複路徑識別）
3. 禁忌搜索遞迴優化
4. 路徑合理性驗證

作者: 維士曾
日期: 2025-12-15
"""

import math
from typing import List, Tuple, Optional, Dict
from logger_utils import logger

try:
    from config import Config
except ImportError:
    class Config:
        EARTH_RADIUS_M = 6378137.0

# 導入閉環檢測優化器
try:
    from path_loop_closure import PathLoopClosureOptimizer, PathOptimizationIntegration
    HAS_LOOP_CLOSURE = True
except ImportError:
    HAS_LOOP_CLOSURE = False
    logger.warning("閉環檢測模組未找到，部分功能可能不可用")


class Obstacle:
    """障礙物資料類"""
    def __init__(self, center: Tuple[float, float], radius: float, safe_distance: float = 1.0):
        self.center = center  # (lat, lon)
        self.radius = radius  # 公尺
        self.safe_distance = safe_distance  # 安全距離（公尺）
        self.marker = None  # 地圖標記
        self.circle = None  # 圓形顯示
        self.safe_circle = None # 安全範圍顯示
        
    @property
    def effective_radius(self):
        """有效半徑 = 障礙物半徑 + 安全距離"""
        return self.radius + self.safe_distance


class ObstacleManager:
    """
    障礙物管理器 - 整合閉環檢測優化版
    
    核心功能：
    1. 識別網格掃描線結構
    2. 檢測掃描線是否穿過障礙物
    3. 將穿過障礙物的掃描線分段
    4. 生成繞行路徑，保持最大偵察覆蓋率
    5. 閉環檢測與路徑優化（新增）
    """
    
    def __init__(self):
        self.obstacles: List[Obstacle] = []
        self.earth_radius_m = 111111.0  # 每度約111111公尺
        
        # 初始化閉環檢測優化器
        if HAS_LOOP_CLOSURE:
            self.loop_closure_optimizer = PathLoopClosureOptimizer(
                min_segment_distance=5.0,
                duplicate_threshold=2.0,
                proximity_threshold=3.0,
                max_iterations=30,
                tabu_tenure=5
            )
            self.optimization_enabled = True
        else:
            self.loop_closure_optimizer = None
            self.optimization_enabled = False
        
        # 優化設定
        self.optimization_mode = 'quick'  # 'quick', 'thorough', 'none'
        
        logger.info(f"ObstacleManager 初始化完成, 閉環檢測: {self.optimization_enabled}")
        
    def add_obstacle(self, center: Tuple[float, float], radius: float, 
                    safe_distance: float = 1.0) -> Obstacle:
        """添加障礙物"""
        obstacle = Obstacle(center, radius, safe_distance)
        self.obstacles.append(obstacle)
        logger.info(f"添加障礙物：中心{center}, 半徑{radius}m, 安全距離{safe_distance}m")
        return obstacle
    
    def remove_obstacle(self, obstacle: Obstacle):
        """移除障礙物"""
        if obstacle in self.obstacles:
            self.obstacles.remove(obstacle)
            logger.info(f"移除障礙物：{obstacle.center}")
            return True
        return False

    def remove_nearest_obstacle(self, coords: Tuple[float, float], threshold_m: float = 50.0):
        """移除指定座標最近的障礙物"""
        if not self.obstacles:
            return None
            
        nearest_obs = None
        min_dist = float('inf')
        
        for obs in self.obstacles:
            dist = self.calculate_distance(coords, obs.center)
            if dist < min_dist:
                min_dist = dist
                nearest_obs = obs
                
        if nearest_obs:
            self.remove_obstacle(nearest_obs)
            return nearest_obs
        return None
    
    def clear_all(self):
        """清除所有障礙物"""
        self.obstacles.clear()
        logger.info("清除所有障礙物")

    def set_optimization_mode(self, mode: str):
        """
        設定優化模式
        
        Args:
            mode: 'quick' - 快速修正（無迭代）
                  'thorough' - 完整禁忌搜索優化
                  'none' - 不優化
        """
        if mode in ['quick', 'thorough', 'none']:
            self.optimization_mode = mode
            logger.info(f"優化模式設定為: {mode}")

    def filter_waypoints_with_detour(self, waypoints: List[Tuple[float, float]],
                                     boundary_corners: List[Tuple[float, float]] = None,
                                     min_spacing: float = None) -> List[Tuple[float, float]]:
        """
        智能網格線分段避障演算法（整合閉環檢測優化）

        流程：
        1. 識別掃描線段（通過距離分析）
        2. 檢測掃描線是否穿過障礙物
        3. 如果穿過，將線段智能分段：前段 + 繞行段 + 後段
        4. 閉環檢測與路徑優化（新增）
        5. 保持最大偵察覆蓋率

        Args:
            waypoints: 航點列表
            boundary_corners: 邊界角點
            min_spacing: 最小航點間距（公尺），用於避免路徑點過密
        """
        if not waypoints:
            return waypoints

        # 第一階段：障礙物避讓處理
        if self.obstacles:
            result_waypoints = self._process_obstacle_avoidance(waypoints, boundary_corners, min_spacing)
        else:
            result_waypoints = list(waypoints)

        # 第二階段：閉環檢測與路徑優化
        if self.optimization_enabled and self.optimization_mode != 'none':
            result_waypoints = self._apply_loop_closure_optimization(
                result_waypoints, boundary_corners
            )

        return result_waypoints
    
    def _process_obstacle_avoidance(self, waypoints: List[Tuple[float, float]],
                                    boundary_corners: List[Tuple[float, float]] = None,
                                    min_spacing: float = None) -> List[Tuple[float, float]]:
        """
        處理障礙物避讓（原有邏輯）

        Args:
            waypoints: 航點列表
            boundary_corners: 邊界角點
            min_spacing: 最小航點間距（公尺），用於避免路徑點過密
        """
        # 識別掃描線段結構
        scan_segments = self._identify_scan_segments(waypoints)
        
        result_waypoints = []
        processed_indices = set()
        
        for seg_type, indices in scan_segments:
            if seg_type == "scan":
                # 這是一條掃描線段
                start_idx, end_idx = indices
                p1 = waypoints[start_idx]
                p2 = waypoints[end_idx]
                
                # 檢查是否穿過障礙物
                colliding_obstacles = self.check_segment_collision(p1, p2)
                
                if not colliding_obstacles:
                    # 無障礙物，正常添加掃描線兩端點
                    if start_idx not in processed_indices:
                        result_waypoints.append(p1)
                        processed_indices.add(start_idx)
                    if end_idx not in processed_indices:
                        result_waypoints.append(p2)
                        processed_indices.add(end_idx)
                else:
                    # 有障礙物，智能分段處理
                    segmented_waypoints = self._segment_scan_line(p1, p2, colliding_obstacles, boundary_corners)
                    
                    # 添加分段後的航點（去重）
                    for wp in segmented_waypoints:
                        if wp not in result_waypoints:
                            result_waypoints.append(wp)
                    
                    processed_indices.add(start_idx)
                    processed_indices.add(end_idx)
                    logger.info(f"掃描線 {start_idx}-{end_idx} 穿過障礙物，已分段處理，生成{len(segmented_waypoints)}個航點")
            
            elif seg_type == "turn":
                # 轉向段，直接添加未處理的點
                for idx in indices:
                    if idx not in processed_indices:
                        result_waypoints.append(waypoints[idx])
                        processed_indices.add(idx)
        
        # 確保所有未處理的點都被添加
        for i, wp in enumerate(waypoints):
            if i not in processed_indices:
                result_waypoints.append(wp)
                processed_indices.add(i)
        
        return result_waypoints
    
    def _apply_loop_closure_optimization(self, waypoints: List[Tuple[float, float]], 
                                         boundary_corners: List[Tuple[float, float]] = None) -> List[Tuple[float, float]]:
        """
        應用閉環檢測優化
        
        類似 Kimera VIO 的閉環檢測，識別並修正：
        1. 重複的路徑段
        2. 過於接近的路徑
        3. 共線點簡化
        """
        if not self.loop_closure_optimizer:
            return waypoints
        
        logger.info(f"開始閉環檢測優化: {len(waypoints)} 個航點, 模式: {self.optimization_mode}")
        
        # 首先進行閉環檢測
        closures = self.loop_closure_optimizer.detect_loop_closures(waypoints)
        if closures:
            logger.info(f"閉環檢測發現 {len(closures)} 處相似路徑")
        
        # 驗證當前路徑
        validation_result = self.loop_closure_optimizer.validate_path(
            waypoints, self.obstacles, boundary_corners
        )
        
        if not validation_result.is_valid:
            logger.info(f"路徑驗證不通過: {validation_result.issues}")
        
        # 根據模式進行優化
        if self.optimization_mode == 'quick':
            optimized = self.loop_closure_optimizer.quick_fix_path(
                waypoints, self.obstacles, boundary_corners
            )
        elif self.optimization_mode == 'thorough':
            optimized = self.loop_closure_optimizer.optimize_path_tabu_search(
                waypoints, self.obstacles, boundary_corners
            )
        else:
            optimized = waypoints
        
        # 輸出優化結果
        if len(optimized) != len(waypoints):
            logger.info(f"閉環優化完成: {len(waypoints)} → {len(optimized)} 個航點")
        
        return optimized
    
    def validate_path(self, waypoints: List[Tuple[float, float]], 
                     boundary_corners: List[Tuple[float, float]] = None) -> Dict:
        """
        驗證路徑並返回詳細報告
        
        Returns:
            包含驗證結果的字典
        """
        if not self.loop_closure_optimizer:
            return {
                'is_valid': True,
                'issues': [],
                'score': 0.0,
                'message': '閉環檢測器未啟用'
            }
        
        result = self.loop_closure_optimizer.validate_path(
            waypoints, self.obstacles, boundary_corners
        )
        
        return {
            'is_valid': result.is_valid,
            'issues': result.issues,
            'score': result.score,
            'duplicate_count': len(result.duplicate_indices),
            'proximity_violations': len(result.proximity_violations),
            'closures': len(self.loop_closure_optimizer.detect_loop_closures(waypoints))
        }
    
    def get_optimization_report(self, waypoints: List[Tuple[float, float]], 
                               boundary_corners: List[Tuple[float, float]] = None) -> str:
        """
        獲取優化報告
        
        Returns:
            格式化的報告字符串
        """
        if not self.loop_closure_optimizer:
            return "閉環檢測器未啟用"
        
        integration = PathOptimizationIntegration() if HAS_LOOP_CLOSURE else None
        if integration:
            return integration.validate_and_report(waypoints, self.obstacles, boundary_corners)
        
        return "無法生成報告"
    
    def _identify_scan_segments(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[str, Tuple[int, int]]]:
        """
        識別掃描線段結構
        
        基於距離分析：
        - 長距離段（>閾值）：掃描線
        - 短距離段（<閾值）：轉向段
        
        返回: [(segment_type, (start_index, end_index)), ...]
        segment_type: "scan" 或 "turn"
        """
        if len(waypoints) < 2:
            return []
        
        segments = []
        
        # 計算所有相鄰點之間的距離
        distances = []
        for i in range(len(waypoints) - 1):
            dist = self.calculate_distance(waypoints[i], waypoints[i + 1])
            distances.append((i, i + 1, dist))
        
        if not distances:
            return []
        
        # 找出距離中位數作為閾值
        sorted_dists = sorted([d[2] for d in distances])
        median_dist = sorted_dists[len(sorted_dists) // 2]
        max_dist = sorted_dists[-1]
        
        # 閾值：使用最大距離的50%，確保只識別真正的長掃描線
        threshold = max(median_dist * 0.6, max_dist * 0.5)
        
        # 識別掃描線段
        for idx_start, idx_end, dist in distances:
            if dist > threshold:
                segments.append(("scan", (idx_start, idx_end)))
            else:
                segments.append(("turn", (idx_start, idx_end)))
        
        logger.info(f"識別掃描結構：{len([s for s in segments if s[0]=='scan'])}條掃描線，閾值={threshold:.2f}m")
        return segments
    
    def _segment_scan_line(self, p1: Tuple[float, float], p2: Tuple[float, float],
                          obstacles: List[Obstacle], 
                          boundary_corners: Optional[List[Tuple[float, float]]]) -> List[Tuple[float, float]]:
        """
        將穿過障礙物的掃描線分段
        
        策略：
        1. 計算掃描線與障礙物的交點
        2. 生成繞行路徑（沿著障礙物安全邊界）
        3. 返回: [p1, 進入繞行點, 離開繞行點, p2]
        
        返回: 分段後的航點列表
        """
        # 處理第一個障礙物（如果有多個，優先處理最接近起點的）
        obstacle = obstacles[0]
        
        # 計算線段與圓的交點
        intersection_points = self._calculate_line_circle_intersection(p1, p2, obstacle)
        
        if len(intersection_points) < 2:
            # 沒有足夠的交點，可能只是擦過，返回原始線段
            return [p1, p2]
        
        # 生成繞行路徑（沿著障礙物安全邊界的切線）
        detour_points = self._generate_tangent_detour(p1, p2, obstacle, intersection_points[0], intersection_points[1])
        
        if not detour_points:
            logger.warning(f"繞行點生成失敗，掃描線長度可能太短")
            return [p1, p2]
        
        # 驗證繞行點是否在邊界內
        valid_detour = []
        for i, dp in enumerate(detour_points):
            if boundary_corners is None:
                valid_detour.append(dp)
                logger.info(f"繞行點{i+1}: 無邊界限制，直接接受")
            elif self.point_in_polygon(dp, boundary_corners):
                valid_detour.append(dp)
                logger.info(f"繞行點{i+1}: 在邊界內")
            else:
                logger.warning(f"繞行點{i+1}: ({dp[0]:.6f}, {dp[1]:.6f}) 超出邊界，嘗試調整")
        
        if not valid_detour:
            logger.warning(f"無法生成有效繞行路徑: p1={p1}, p2={p2}, 障礙物中心={obstacle.center}")
            return [p1, p2]
        
        logger.info(f"成功生成繞行路徑: {len(valid_detour)}個繞行點")
        return [p1] + valid_detour + [p2]
    
    def _calculate_line_circle_intersection(self, p1: Tuple[float, float], 
                                           p2: Tuple[float, float],
                                           obstacle: Obstacle) -> List[Tuple[float, float]]:
        """
        計算線段與圓形障礙物的交點
        """
        lat1, lon1 = p1
        lat2, lon2 = p2
        cx, cy = obstacle.center
        radius = obstacle.effective_radius
        
        cosLat0 = math.cos(math.radians(cx))
        
        def to_meters(lat, lon):
            x = (lon - cy) * self.earth_radius_m * cosLat0
            y = (lat - cx) * self.earth_radius_m
            return x, y
        
        def to_latlon(x, y):
            lat = y / self.earth_radius_m + cx
            lon = x / (self.earth_radius_m * cosLat0) + cy
            return lat, lon
        
        x1, y1 = to_meters(lat1, lon1)
        x2, y2 = to_meters(lat2, lon2)
        
        dx = x2 - x1
        dy = y2 - y1
        
        a = dx * dx + dy * dy
        b = 2 * (dx * x1 + dy * y1)
        c = x1 * x1 + y1 * y1 - radius * radius
        
        discriminant = b * b - 4 * a * c
        
        if discriminant < 0 or a == 0:
            return []
        
        t1 = (-b - math.sqrt(discriminant)) / (2 * a)
        t2 = (-b + math.sqrt(discriminant)) / (2 * a)
        
        intersections = []
        for t in [t1, t2]:
            if 0 <= t <= 1:
                x = x1 + t * dx
                y = y1 + t * dy
                intersections.append(to_latlon(x, y))
        
        return intersections
    
    def _generate_tangent_detour(self, p1: Tuple[float, float], p2: Tuple[float, float],
                                 obstacle: Obstacle,
                                 inter1: Tuple[float, float], 
                                 inter2: Tuple[float, float]) -> List[Tuple[float, float]]:
        """
        生成沿著障礙物邊界的繞行路徑（切線法）
        """
        cx, cy = obstacle.center
        radius = obstacle.effective_radius * 1.2
        
        cosLat0 = math.cos(math.radians(cx))
        
        def to_meters(lat, lon):
            x = (lon - cy) * self.earth_radius_m * cosLat0
            y = (lat - cx) * self.earth_radius_m
            return x, y
        
        def to_latlon(x, y):
            lat = y / self.earth_radius_m + cx
            lon = x / (self.earth_radius_m * cosLat0) + cy
            return lat, lon
        
        x1, y1 = to_meters(p1[0], p1[1])
        x2, y2 = to_meters(p2[0], p2[1])
        
        dx = x2 - x1
        dy = y2 - y1
        length = math.sqrt(dx * dx + dy * dy)
        
        if length < 0.001:
            return []
        
        ux = dx / length
        uy = dy / length
        
        perp_x = -uy
        perp_y = ux
        
        mid_x = (x1 + x2) / 2
        mid_y = (y1 + y2) / 2
        to_center_x = 0 - mid_x
        to_center_y = 0 - mid_y
        
        detour_offset = radius
        
        detour1_x = perp_x * detour_offset
        detour1_y = perp_y * detour_offset
        
        detour2_x = -perp_x * detour_offset
        detour2_y = -perp_y * detour_offset
        
        dot1 = -detour1_x * to_center_x - detour1_y * to_center_y
        dot2 = -detour2_x * to_center_x - detour2_y * to_center_y
        
        if dot1 > dot2:
            detour_x, detour_y = detour1_x, detour1_y
        else:
            detour_x, detour_y = detour2_x, detour2_y
        
        t_entry = 0.3
        t_exit = 0.7
        
        entry_x = x1 + ux * length * t_entry + detour_x
        entry_y = y1 + uy * length * t_entry + detour_y
        
        exit_x = x1 + ux * length * t_exit + detour_x
        exit_y = y1 + uy * length * t_exit + detour_y
        
        entry_point = to_latlon(entry_x, entry_y)
        exit_point = to_latlon(exit_x, exit_y)
        
        logger.info(f"繞行點生成: 掃描線長度={length:.2f}m, 繞行偏移={detour_offset:.2f}m")
        
        return [entry_point, exit_point]
    
    def point_in_polygon(self, point: Tuple[float, float], 
                        polygon: List[Tuple[float, float]]) -> bool:
        """射線法判斷點是否在多邊形內"""
        lat, lon = point
        n = len(polygon)
        inside = False
        
        p1_lat, p1_lon = polygon[0]
        for i in range(1, n + 1):
            p2_lat, p2_lon = polygon[i % n]
            if lon > min(p1_lon, p2_lon):
                if lon <= max(p1_lon, p2_lon):
                    if lat <= max(p1_lat, p2_lat):
                        if p1_lon != p2_lon:
                            xinters = (lon - p1_lon) * (p2_lat - p1_lat) / (p2_lon - p1_lon) + p1_lat
                        if p1_lat == p2_lat or lat <= xinters:
                            inside = not inside
            p1_lat, p1_lon = p2_lat, p2_lon
        
        return inside
    
    def check_waypoint_collision(self, waypoint: Tuple[float, float]) -> bool:
        """檢查航點是否與任何障礙物衝突"""
        for obstacle in self.obstacles:
            distance = self.calculate_distance(waypoint, obstacle.center)
            if distance < obstacle.effective_radius:
                return True
        return False
    
    def check_segment_collision(self, p1: Tuple[float, float], 
                               p2: Tuple[float, float]) -> List[Obstacle]:
        """檢查線段是否穿過障礙物"""
        colliding_obstacles = []
        for obstacle in self.obstacles:
            if self.line_intersects_circle(p1, p2, obstacle.center, 
                                          obstacle.effective_radius):
                colliding_obstacles.append(obstacle)
        return colliding_obstacles
    
    def calculate_distance(self, p1: Tuple[float, float], 
                          p2: Tuple[float, float]) -> float:
        """計算兩點間距離（公尺）"""
        lat1, lon1 = p1
        lat2, lon2 = p2
        
        avg_lat = (lat1 + lat2) / 2
        cos_lat = math.cos(math.radians(avg_lat))
        
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        
        dy = dlat * self.earth_radius_m
        dx = dlon * self.earth_radius_m * cos_lat
        
        distance = math.sqrt(dx*dx + dy*dy)
        return distance
    
    def line_intersects_circle(self, p1: Tuple[float, float], 
                               p2: Tuple[float, float],
                               center: Tuple[float, float], 
                               radius_m: float) -> bool:
        """檢測線段是否與圓相交"""
        lat1, lon1 = p1
        lat2, lon2 = p2
        cx, cy = center
        
        cosLat0 = math.cos(math.radians(cx))
        
        def to_meters(lat, lon):
            x = (lon - cy) * self.earth_radius_m * cosLat0
            y = (lat - cx) * self.earth_radius_m
            return x, y

        x1, y1 = to_meters(lat1, lon1)
        x2, y2 = to_meters(lat2, lon2)
        
        dx = x2 - x1
        dy = y2 - y1
        dr2 = dx*dx + dy*dy
        
        if dr2 == 0:
            return (x1*x1 + y1*y1) <= radius_m*radius_m

        t = -(x1*dx + y1*dy) / dr2
        t = max(0, min(1, t))
        
        closest_x = x1 + t * dx
        closest_y = y1 + t * dy
        
        dist_sq = closest_x*closest_x + closest_y*closest_y
        
        return dist_sq < (radius_m * radius_m)
