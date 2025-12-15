"""
路徑閉環檢測優化系統模組 - Path Loop Closure Optimizer
類似 Kimera VIO 閉環檢測概念，結合禁忌搜索迭代修正

核心功能：
1. 閉環檢測 (Loop Closure Detection) - 檢測重複或相似的路徑段
2. 路徑合理性驗證 (Path Validation) - 確保路徑安全合理
3. 鄰近度檢測 (Proximity Detection) - 檢測過於接近的路徑
4. 禁忌搜索優化 (Tabu Search Optimization) - 遞迴優化至全域最佳解

作者: 維士曾
日期: 2025-12-15
"""

import math
import threading
import time
from typing import List, Tuple, Optional, Set, Dict, Callable
from dataclasses import dataclass, field
from enum import Enum
from collections import deque
from logger_utils import logger


class OptimizationState(Enum):
    """優化狀態枚舉"""
    INITIAL = "initial"           # 初始解
    LOCAL_BEST = "local_best"     # 鄰近最佳解
    GLOBAL_BEST = "global_best"   # 全域最佳解
    CONVERGED = "converged"       # 已收斂


@dataclass
class PathSegment:
    """路徑段資料類"""
    start: Tuple[float, float]
    end: Tuple[float, float]
    index: int
    
    def length(self, earth_radius_m: float = 111111.0) -> float:
        """計算路徑段長度（公尺）"""
        lat1, lon1 = self.start
        lat2, lon2 = self.end
        avg_lat = (lat1 + lat2) / 2
        cos_lat = math.cos(math.radians(avg_lat))
        
        dlat = (lat2 - lat1) * earth_radius_m
        dlon = (lon2 - lon1) * earth_radius_m * cos_lat
        
        return math.sqrt(dlat**2 + dlon**2)
    
    def midpoint(self) -> Tuple[float, float]:
        """計算路徑段中點"""
        return (
            (self.start[0] + self.end[0]) / 2,
            (self.start[1] + self.end[1]) / 2
        )
    
    def direction_vector(self) -> Tuple[float, float]:
        """計算方向向量（單位化）"""
        dlat = self.end[0] - self.start[0]
        dlon = self.end[1] - self.start[1]
        length = math.sqrt(dlat**2 + dlon**2)
        if length < 1e-10:
            return (0, 0)
        return (dlat / length, dlon / length)


@dataclass
class ValidationResult:
    """驗證結果資料類"""
    is_valid: bool
    issues: List[str] = field(default_factory=list)
    duplicate_indices: List[Tuple[int, int]] = field(default_factory=list)
    proximity_violations: List[Tuple[int, int, float]] = field(default_factory=list)
    score: float = 0.0
    
    def add_issue(self, issue: str):
        self.issues.append(issue)
        self.is_valid = False


@dataclass
class TabuEntry:
    """禁忌表條目"""
    operation: str
    indices: Tuple[int, ...]
    iteration: int
    tenure: int = 5  # 禁忌期限


class PathLoopClosureOptimizer:
    """
    路徑閉環檢測優化器
    
    結合 Kimera VIO 閉環檢測概念與禁忌搜索算法，
    實現路徑的自動檢測、驗證和遞迴優化。
    
    工作流程：
    1. 閉環檢測 - 識別重複或相似路徑段
    2. 合理性驗證 - 檢查路徑安全性
    3. 鄰近度分析 - 檢測過於接近的路徑
    4. 禁忌搜索優化 - 迭代改進直到收斂
    """
    
    def __init__(self, 
                 min_segment_distance: float = 5.0,
                 duplicate_threshold: float = 2.0,
                 proximity_threshold: float = 3.0,
                 max_iterations: int = 50,
                 tabu_tenure: int = 5):
        """
        初始化優化器
        
        Args:
            min_segment_distance: 最小允許路徑段距離（公尺）
            duplicate_threshold: 重複判定閾值（公尺）
            proximity_threshold: 鄰近度閾值（公尺）
            max_iterations: 最大迭代次數
            tabu_tenure: 禁忌期限
        """
        self.min_segment_distance = min_segment_distance
        self.duplicate_threshold = duplicate_threshold
        self.proximity_threshold = proximity_threshold
        self.max_iterations = max_iterations
        self.tabu_tenure = tabu_tenure
        
        self.earth_radius_m = 111111.0
        
        # 禁忌表
        self.tabu_list: deque = deque(maxlen=100)
        
        # 優化歷史
        self.optimization_history: List[Dict] = []
        
        # 當前狀態
        self.current_state = OptimizationState.INITIAL
        self.best_solution: Optional[List[Tuple[float, float]]] = None
        self.best_score: float = float('inf')
        
        # 背景線程
        self._optimizer_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        
        # 回調函數
        self._progress_callback: Optional[Callable] = None
        self._completion_callback: Optional[Callable] = None
        
        logger.info("PathLoopClosureOptimizer 初始化完成")
    
    # ========================================
    # 閉環檢測（Loop Closure Detection）
    # ========================================
    
    def detect_loop_closures(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[int, int, float]]:
        """
        閉環檢測 - 識別重複或相似的路徑段
        
        類似 Kimera VIO 的閉環檢測，檢測航點序列中
        是否存在重複或過於相似的路徑段。
        
        Args:
            waypoints: 航點列表 [(lat, lon), ...]
            
        Returns:
            閉環列表 [(index1, index2, similarity_score), ...]
        """
        if len(waypoints) < 4:
            return []
        
        closures = []
        segments = self._extract_segments(waypoints)
        
        # 比較所有非相鄰段對
        for i, seg1 in enumerate(segments):
            for j, seg2 in enumerate(segments):
                # 跳過相鄰段和已比較的段對
                if j <= i + 1:
                    continue
                
                similarity = self._calculate_segment_similarity(seg1, seg2)
                
                if similarity < self.duplicate_threshold:
                    closures.append((i, j, similarity))
                    logger.info(f"閉環檢測: 段 {i} 和段 {j} 相似度 = {similarity:.2f}m")
        
        return closures
    
    def _extract_segments(self, waypoints: List[Tuple[float, float]]) -> List[PathSegment]:
        """提取路徑段"""
        segments = []
        for i in range(len(waypoints) - 1):
            seg = PathSegment(
                start=waypoints[i],
                end=waypoints[i + 1],
                index=i
            )
            segments.append(seg)
        return segments
    
    def _calculate_segment_similarity(self, seg1: PathSegment, seg2: PathSegment) -> float:
        """
        計算兩路徑段的相似度
        
        考慮因素：
        1. 中點距離
        2. 方向向量夾角
        3. 長度差異
        
        Returns:
            相似度分數（越小越相似，單位：公尺）
        """
        # 中點距離
        mid1 = seg1.midpoint()
        mid2 = seg2.midpoint()
        mid_distance = self._calculate_distance(mid1, mid2)
        
        # 方向向量夾角
        dir1 = seg1.direction_vector()
        dir2 = seg2.direction_vector()
        
        # 計算餘弦相似度（考慮反向平行）
        dot_product = dir1[0] * dir2[0] + dir1[1] * dir2[1]
        angle_factor = 1 - abs(dot_product)  # 0表示平行，1表示垂直
        
        # 長度差異
        len1 = seg1.length(self.earth_radius_m)
        len2 = seg2.length(self.earth_radius_m)
        length_diff = abs(len1 - len2)
        
        # 綜合相似度（加權）
        similarity = mid_distance + angle_factor * 10 + length_diff * 0.5
        
        return similarity
    
    # ========================================
    # 路徑合理性驗證（Path Validation）
    # ========================================
    
    def validate_path(self, waypoints: List[Tuple[float, float]], 
                     obstacles: List = None,
                     boundary: List[Tuple[float, float]] = None) -> ValidationResult:
        """
        路徑合理性驗證
        
        檢查項目：
        1. 重複路徑段
        2. 過於接近的路徑段
        3. 障礙物穿越
        4. 邊界違規
        
        Args:
            waypoints: 航點列表
            obstacles: 障礙物列表（可選）
            boundary: 邊界多邊形（可選）
            
        Returns:
            ValidationResult 驗證結果
        """
        result = ValidationResult(is_valid=True)
        
        if len(waypoints) < 2:
            result.add_issue("航點數量不足")
            return result
        
        # 1. 檢測重複路徑
        duplicates = self._detect_duplicate_waypoints(waypoints)
        if duplicates:
            result.duplicate_indices = duplicates
            result.add_issue(f"發現 {len(duplicates)} 組重複航點")
        
        # 2. 檢測鄰近度違規
        proximity_violations = self._detect_proximity_violations(waypoints)
        if proximity_violations:
            result.proximity_violations = proximity_violations
            result.add_issue(f"發現 {len(proximity_violations)} 組過於接近的路徑")
        
        # 3. 檢查障礙物穿越
        if obstacles:
            obstacle_crossings = self._detect_obstacle_crossings(waypoints, obstacles)
            if obstacle_crossings:
                result.add_issue(f"發現 {len(obstacle_crossings)} 處障礙物穿越")
        
        # 4. 檢查邊界違規
        if boundary:
            boundary_violations = self._detect_boundary_violations(waypoints, boundary)
            if boundary_violations:
                result.add_issue(f"發現 {len(boundary_violations)} 個航點超出邊界")
        
        # 計算整體分數（越低越好）
        result.score = self._calculate_path_score(waypoints, result)
        
        return result
    
    def _detect_duplicate_waypoints(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[int, int]]:
        """檢測重複航點"""
        duplicates = []
        
        for i in range(len(waypoints)):
            for j in range(i + 2, len(waypoints)):  # 跳過相鄰點
                dist = self._calculate_distance(waypoints[i], waypoints[j])
                if dist < self.duplicate_threshold:
                    duplicates.append((i, j))
        
        return duplicates
    
    def _detect_proximity_violations(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[int, int, float]]:
        """檢測過於接近的非相鄰路徑段"""
        violations = []
        segments = self._extract_segments(waypoints)
        
        for i, seg1 in enumerate(segments):
            for j, seg2 in enumerate(segments):
                if j <= i + 1:  # 跳過相鄰段
                    continue
                
                min_dist = self._segment_to_segment_distance(seg1, seg2)
                
                if min_dist < self.proximity_threshold:
                    violations.append((i, j, min_dist))
        
        return violations
    
    def _segment_to_segment_distance(self, seg1: PathSegment, seg2: PathSegment) -> float:
        """計算兩路徑段之間的最小距離"""
        # 簡化計算：使用端點和中點的最小距離
        points1 = [seg1.start, seg1.midpoint(), seg1.end]
        points2 = [seg2.start, seg2.midpoint(), seg2.end]
        
        min_dist = float('inf')
        for p1 in points1:
            for p2 in points2:
                dist = self._calculate_distance(p1, p2)
                min_dist = min(min_dist, dist)
        
        return min_dist
    
    def _detect_obstacle_crossings(self, waypoints: List[Tuple[float, float]], 
                                   obstacles: List) -> List[int]:
        """檢測障礙物穿越"""
        crossings = []
        segments = self._extract_segments(waypoints)
        
        for i, seg in enumerate(segments):
            for obs in obstacles:
                if hasattr(obs, 'center') and hasattr(obs, 'effective_radius'):
                    if self._segment_intersects_circle(seg, obs.center, obs.effective_radius):
                        crossings.append(i)
                        break
        
        return crossings
    
    def _segment_intersects_circle(self, seg: PathSegment, 
                                   center: Tuple[float, float], 
                                   radius: float) -> bool:
        """檢測路徑段是否與圓形障礙物相交"""
        cx, cy = center
        cosLat0 = math.cos(math.radians(cx))
        
        def to_meters(lat, lon):
            x = (lon - cy) * self.earth_radius_m * cosLat0
            y = (lat - cx) * self.earth_radius_m
            return x, y
        
        x1, y1 = to_meters(seg.start[0], seg.start[1])
        x2, y2 = to_meters(seg.end[0], seg.end[1])
        
        dx = x2 - x1
        dy = y2 - y1
        dr2 = dx*dx + dy*dy
        
        if dr2 == 0:
            return (x1*x1 + y1*y1) <= radius*radius
        
        t = -(x1*dx + y1*dy) / dr2
        t = max(0, min(1, t))
        
        closest_x = x1 + t * dx
        closest_y = y1 + t * dy
        
        dist_sq = closest_x*closest_x + closest_y*closest_y
        
        return dist_sq < (radius * radius)
    
    def _detect_boundary_violations(self, waypoints: List[Tuple[float, float]], 
                                    boundary: List[Tuple[float, float]]) -> List[int]:
        """檢測邊界違規"""
        violations = []
        
        for i, wp in enumerate(waypoints):
            if not self._point_in_polygon(wp, boundary):
                violations.append(i)
        
        return violations
    
    def _point_in_polygon(self, point: Tuple[float, float], 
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
    
    def _calculate_path_score(self, waypoints: List[Tuple[float, float]], 
                              result: ValidationResult) -> float:
        """
        計算路徑整體分數
        
        分數越低越好，考慮因素：
        1. 總路徑長度
        2. 重複段數量
        3. 鄰近度違規數量
        4. 路徑平滑度
        """
        score = 0.0
        
        # 總路徑長度
        total_length = 0.0
        segments = self._extract_segments(waypoints)
        for seg in segments:
            total_length += seg.length(self.earth_radius_m)
        score += total_length * 0.01  # 長度權重
        
        # 重複段懲罰
        score += len(result.duplicate_indices) * 100
        
        # 鄰近度違規懲罰
        for _, _, dist in result.proximity_violations:
            score += (self.proximity_threshold - dist) * 50
        
        # 路徑平滑度（角度變化）
        for i in range(len(segments) - 1):
            angle_change = self._calculate_angle_change(segments[i], segments[i + 1])
            if angle_change > 90:  # 銳角轉向懲罰
                score += (angle_change - 90) * 0.5
        
        return score
    
    def _calculate_angle_change(self, seg1: PathSegment, seg2: PathSegment) -> float:
        """計算兩路徑段之間的角度變化（度）"""
        dir1 = seg1.direction_vector()
        dir2 = seg2.direction_vector()
        
        dot = dir1[0] * dir2[0] + dir1[1] * dir2[1]
        dot = max(-1, min(1, dot))
        
        angle = math.degrees(math.acos(dot))
        return angle
    
    # ========================================
    # 禁忌搜索優化（Tabu Search Optimization）
    # ========================================
    
    def optimize_path_tabu_search(self, waypoints: List[Tuple[float, float]],
                                  obstacles: List = None,
                                  boundary: List[Tuple[float, float]] = None,
                                  callback: Callable = None) -> List[Tuple[float, float]]:
        """
        使用禁忌搜索進行路徑優化
        
        迭代過程：
        i=1: 初始解 → 鄰近次佳解 → 加入禁忌名單
        i=2: 鄰近最佳解 → 加入禁忌名單
        i=3: 全域最佳解（理論最佳解）
        
        Args:
            waypoints: 初始航點列表
            obstacles: 障礙物列表
            boundary: 邊界多邊形
            callback: 進度回調函數
            
        Returns:
            優化後的航點列表
        """
        if len(waypoints) < 3:
            return waypoints
        
        self._progress_callback = callback
        
        # 初始化
        current_solution = list(waypoints)
        self.best_solution = list(waypoints)
        
        # 初始驗證
        result = self.validate_path(current_solution, obstacles, boundary)
        current_score = result.score
        self.best_score = current_score
        
        self.current_state = OptimizationState.INITIAL
        self.tabu_list.clear()
        self.optimization_history.clear()
        
        logger.info(f"禁忌搜索開始: 初始分數 = {current_score:.2f}")
        
        # 迭代優化
        iteration = 0
        no_improvement_count = 0
        
        while iteration < self.max_iterations and no_improvement_count < 10:
            iteration += 1
            
            # 生成鄰域解
            neighbors = self._generate_neighbors(current_solution, obstacles, boundary)
            
            if not neighbors:
                logger.info(f"迭代 {iteration}: 無有效鄰域解")
                break
            
            # 選擇最佳非禁忌解
            best_neighbor = None
            best_neighbor_score = float('inf')
            best_move = None
            
            for neighbor, move in neighbors:
                # 檢查是否在禁忌表中
                if self._is_tabu(move, iteration):
                    # 特赦準則：若優於全域最佳，則允許
                    neighbor_result = self.validate_path(neighbor, obstacles, boundary)
                    if neighbor_result.score < self.best_score:
                        logger.info(f"迭代 {iteration}: 禁忌解特赦")
                    else:
                        continue
                
                neighbor_result = self.validate_path(neighbor, obstacles, boundary)
                
                if neighbor_result.score < best_neighbor_score:
                    best_neighbor = neighbor
                    best_neighbor_score = neighbor_result.score
                    best_move = move
            
            if best_neighbor is None:
                no_improvement_count += 1
                continue
            
            # 更新當前解
            current_solution = best_neighbor
            current_score = best_neighbor_score
            
            # 加入禁忌表
            if best_move:
                self._add_to_tabu(best_move, iteration)
            
            # 更新最佳解
            if current_score < self.best_score:
                self.best_solution = list(current_solution)
                self.best_score = current_score
                self.current_state = OptimizationState.LOCAL_BEST
                no_improvement_count = 0
                logger.info(f"迭代 {iteration}: 發現更佳解，分數 = {current_score:.2f}")
            else:
                no_improvement_count += 1
            
            # 記錄歷史
            self.optimization_history.append({
                'iteration': iteration,
                'score': current_score,
                'best_score': self.best_score,
                'state': self.current_state.value
            })
            
            # 回調
            if self._progress_callback:
                self._progress_callback(iteration, self.max_iterations, current_score)
        
        # 最終狀態
        if self.best_score < self.validate_path(waypoints, obstacles, boundary).score:
            self.current_state = OptimizationState.GLOBAL_BEST
        else:
            self.current_state = OptimizationState.CONVERGED
        
        logger.info(f"禁忌搜索完成: 最終分數 = {self.best_score:.2f}, "
                   f"迭代次數 = {iteration}, 狀態 = {self.current_state.value}")
        
        return self.best_solution
    
    def _generate_neighbors(self, waypoints: List[Tuple[float, float]],
                           obstacles: List = None,
                           boundary: List[Tuple[float, float]] = None) -> List[Tuple[List[Tuple[float, float]], str]]:
        """
        生成鄰域解
        
        鄰域操作：
        1. 刪除重複航點
        2. 合併過近航點
        3. 插入中間點
        4. 微調航點位置
        """
        neighbors = []
        
        # 1. 刪除重複航點
        duplicates = self._detect_duplicate_waypoints(waypoints)
        for i, j in duplicates[:3]:  # 限制數量
            new_waypoints = list(waypoints)
            del new_waypoints[j]  # 刪除後一個
            if len(new_waypoints) >= 2:
                neighbors.append((new_waypoints, f"delete_{j}"))
        
        # 2. 合併過近航點
        for i in range(len(waypoints) - 1):
            dist = self._calculate_distance(waypoints[i], waypoints[i + 1])
            if dist < self.min_segment_distance:
                new_waypoints = list(waypoints)
                # 使用中點替代
                mid = (
                    (waypoints[i][0] + waypoints[i + 1][0]) / 2,
                    (waypoints[i][1] + waypoints[i + 1][1]) / 2
                )
                new_waypoints[i] = mid
                del new_waypoints[i + 1]
                if len(new_waypoints) >= 2:
                    neighbors.append((new_waypoints, f"merge_{i}_{i+1}"))
        
        # 3. 處理鄰近度違規
        proximity_violations = self._detect_proximity_violations(waypoints)
        for i, j, dist in proximity_violations[:3]:
            # 嘗試將其中一段移開
            new_waypoints = list(waypoints)
            seg = self._extract_segments(waypoints)[j]
            
            # 計算垂直移動方向
            dir_vec = seg.direction_vector()
            perp_vec = (-dir_vec[1], dir_vec[0])  # 垂直向量
            
            # 移動距離
            move_dist = (self.proximity_threshold - dist + 1) / self.earth_radius_m
            
            # 移動航點
            new_waypoints[j] = (
                waypoints[j][0] + perp_vec[0] * move_dist,
                waypoints[j][1] + perp_vec[1] * move_dist
            )
            new_waypoints[j + 1] = (
                waypoints[j + 1][0] + perp_vec[0] * move_dist,
                waypoints[j + 1][1] + perp_vec[1] * move_dist
            )
            
            # 驗證邊界
            if boundary:
                if not all(self._point_in_polygon(wp, boundary) for wp in [new_waypoints[j], new_waypoints[j + 1]]):
                    continue
            
            neighbors.append((new_waypoints, f"move_{j}"))
        
        return neighbors
    
    def _is_tabu(self, move: str, current_iteration: int) -> bool:
        """檢查移動是否在禁忌表中"""
        for entry in self.tabu_list:
            if entry.operation == move:
                if current_iteration < entry.iteration + entry.tenure:
                    return True
        return False
    
    def _add_to_tabu(self, move: str, iteration: int):
        """加入禁忌表"""
        entry = TabuEntry(
            operation=move,
            indices=(),
            iteration=iteration,
            tenure=self.tabu_tenure
        )
        self.tabu_list.append(entry)
    
    # ========================================
    # 背景優化線程
    # ========================================
    
    def start_background_optimization(self, waypoints: List[Tuple[float, float]],
                                      obstacles: List = None,
                                      boundary: List[Tuple[float, float]] = None,
                                      on_complete: Callable = None):
        """
        啟動背景優化線程
        
        類似 Kimera VIO 的閉環檢測運行在獨立線程中
        """
        if self._optimizer_thread and self._optimizer_thread.is_alive():
            logger.warning("優化線程已在運行")
            return
        
        self._stop_event.clear()
        self._completion_callback = on_complete
        
        def optimization_task():
            try:
                result = self.optimize_path_tabu_search(waypoints, obstacles, boundary)
                
                if self._completion_callback and not self._stop_event.is_set():
                    self._completion_callback(result, self.best_score, self.optimization_history)
                    
            except Exception as e:
                logger.error(f"背景優化失敗: {e}")
        
        self._optimizer_thread = threading.Thread(target=optimization_task, daemon=True)
        self._optimizer_thread.start()
        logger.info("背景優化線程已啟動")
    
    def stop_background_optimization(self):
        """停止背景優化"""
        self._stop_event.set()
        if self._optimizer_thread:
            self._optimizer_thread.join(timeout=2.0)
        logger.info("背景優化已停止")
    
    # ========================================
    # 快速修正方法（無迭代）
    # ========================================
    
    def quick_fix_path(self, waypoints: List[Tuple[float, float]],
                       obstacles: List = None,
                       boundary: List[Tuple[float, float]] = None) -> List[Tuple[float, float]]:
        """
        快速路徑修正（單次修正，無迭代）

        適用於需要快速結果的場景

        修正順序：
        1. 移除完全重複的航點
        2. 合併過近的航點
        3. 簡化共線航點
        4. 優化轉彎航點
        """
        if len(waypoints) < 2:
            return waypoints

        result = list(waypoints)
        original_count = len(result)

        # 1. 移除完全重複的航點（0.5m閾值）
        result = self._remove_duplicates(result)
        removed_dup = original_count - len(result)
        if removed_dup > 0:
            logger.info(f"移除重複: 刪除 {removed_dup} 個航點")

        # 2. 合併過近的航點（使用動態閾值）
        before_merge = len(result)
        result = self._merge_close_waypoints_dynamic(result)
        merged = before_merge - len(result)
        if merged > 0:
            logger.info(f"合併過近: 刪除 {merged} 個航點")

        # 3. 簡化共線航點（更積極的簡化）
        before_simplify = len(result)
        result = self._simplify_collinear_aggressive(result)
        simplified = before_simplify - len(result)
        if simplified > 0:
            logger.info(f"簡化共線: 刪除 {simplified} 個航點")

        # 4. 優化轉彎航點（減少不必要的停留點）
        before_turn = len(result)
        result = self._optimize_turns(result)
        optimized_turns = before_turn - len(result)
        if optimized_turns > 0:
            logger.info(f"優化轉彎: 刪除 {optimized_turns} 個航點")

        # 5. 確保邊界內
        if boundary:
            result = self._ensure_within_boundary(result, boundary)

        total_removed = original_count - len(result)
        if total_removed > 0:
            logger.info(f"快速優化完成: {original_count} → {len(result)} 個航點 (優化了 {total_removed} 個)")
        else:
            logger.info(f"快速優化: 路徑已是最優，無需修改 ({len(result)} 個航點)")

        return result
    
    def _remove_duplicates(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """移除完全重複的航點"""
        if len(waypoints) < 2:
            return waypoints
        
        result = [waypoints[0]]
        
        for i in range(1, len(waypoints)):
            dist = self._calculate_distance(waypoints[i], result[-1])
            if dist > 0.5:  # 0.5公尺閾值
                result.append(waypoints[i])
        
        return result
    
    def _merge_close_waypoints(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """合併過近的航點"""
        if len(waypoints) < 3:
            return waypoints
        
        result = [waypoints[0]]
        
        i = 1
        while i < len(waypoints):
            dist = self._calculate_distance(waypoints[i], result[-1])
            
            if dist < self.min_segment_distance and i < len(waypoints) - 1:
                # 跳過這個點，但檢查是否需要保留轉折
                if i + 1 < len(waypoints):
                    segments = self._extract_segments([result[-1], waypoints[i], waypoints[i + 1]])
                    if len(segments) >= 2:
                        angle = self._calculate_angle_change(segments[0], segments[1])
                        if angle > 30:  # 保留大於30度的轉折
                            result.append(waypoints[i])
                i += 1
            else:
                result.append(waypoints[i])
                i += 1
        
        return result
    
    def _simplify_collinear(self, waypoints: List[Tuple[float, float]], 
                           angle_threshold: float = 5.0) -> List[Tuple[float, float]]:
        """簡化共線航點"""
        if len(waypoints) < 3:
            return waypoints
        
        result = [waypoints[0]]
        
        for i in range(1, len(waypoints) - 1):
            seg1 = PathSegment(result[-1], waypoints[i], 0)
            seg2 = PathSegment(waypoints[i], waypoints[i + 1], 1)
            
            angle = self._calculate_angle_change(seg1, seg2)
            
            if angle > angle_threshold:
                result.append(waypoints[i])
        
        result.append(waypoints[-1])
        return result
    
    def _ensure_within_boundary(self, waypoints: List[Tuple[float, float]], 
                                boundary: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """確保航點在邊界內"""
        result = []
        
        for wp in waypoints:
            if self._point_in_polygon(wp, boundary):
                result.append(wp)
            else:
                # 找最近的邊界點
                closest = self._find_closest_boundary_point(wp, boundary)
                # 稍微向內移動
                center_lat = sum(p[0] for p in boundary) / len(boundary)
                center_lon = sum(p[1] for p in boundary) / len(boundary)
                
                adjusted = (
                    closest[0] + (center_lat - closest[0]) * 0.1,
                    closest[1] + (center_lon - closest[1]) * 0.1
                )
                result.append(adjusted)
        
        return result
    
    def _find_closest_boundary_point(self, point: Tuple[float, float], 
                                     boundary: List[Tuple[float, float]]) -> Tuple[float, float]:
        """找到最近的邊界點"""
        min_dist = float('inf')
        closest = boundary[0]
        
        for bp in boundary:
            dist = self._calculate_distance(point, bp)
            if dist < min_dist:
                min_dist = dist
                closest = bp
        
        return closest
    
    # ========================================
    # 工具方法
    # ========================================
    
    def _calculate_distance(self, p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
        """計算兩點距離（公尺）"""
        lat1, lon1 = p1
        lat2, lon2 = p2

        avg_lat = (lat1 + lat2) / 2
        cos_lat = math.cos(math.radians(avg_lat))

        dlat = (lat2 - lat1) * self.earth_radius_m
        dlon = (lon2 - lon1) * self.earth_radius_m * cos_lat

        return math.sqrt(dlat**2 + dlon**2)

    def _merge_close_waypoints_dynamic(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """
        動態合併過近的航點
        使用更智能的判斷：保留重要轉折點，合併冗餘點
        """
        if len(waypoints) < 3:
            return waypoints

        result = [waypoints[0]]
        i = 1

        while i < len(waypoints):
            dist_to_last = self._calculate_distance(waypoints[i], result[-1])

            # 如果是最後一個點，必須保留
            if i == len(waypoints) - 1:
                result.append(waypoints[i])
                break

            # 動態閾值：根據前後點判斷
            if i + 1 < len(waypoints):
                # 計算三點形成的角度
                seg1 = PathSegment(result[-1], waypoints[i], 0)
                seg2 = PathSegment(waypoints[i], waypoints[i + 1], 1)
                angle = self._calculate_angle_change(seg1, seg2)

                # 如果角度變化大（轉折點），使用較小閾值保留
                # 如果角度變化小（直線），使用較大閾值合併
                if angle > 45:  # 大轉折
                    threshold = 2.0
                elif angle > 15:  # 中等轉折
                    threshold = 3.0
                else:  # 直線段
                    threshold = 5.0

                if dist_to_last < threshold:
                    # 太近，跳過這個點（除非是重要轉折）
                    if angle > 45:
                        result.append(waypoints[i])
                    i += 1
                else:
                    result.append(waypoints[i])
                    i += 1
            else:
                result.append(waypoints[i])
                i += 1

        return result

    def _simplify_collinear_aggressive(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """
        更積極的共線簡化
        對於掃描路徑特別有效
        """
        if len(waypoints) < 3:
            return waypoints

        result = [waypoints[0]]

        for i in range(1, len(waypoints) - 1):
            seg1 = PathSegment(result[-1], waypoints[i], 0)
            seg2 = PathSegment(waypoints[i], waypoints[i + 1], 1)

            angle = self._calculate_angle_change(seg1, seg2)

            # 更積極的閾值：只保留角度變化 > 10度的點
            if angle > 10:
                result.append(waypoints[i])

        result.append(waypoints[-1])
        return result

    def _optimize_turns(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """
        優化轉彎航點
        移除轉彎處的冗餘點，使轉彎更流暢
        """
        if len(waypoints) < 4:
            return waypoints

        result = [waypoints[0]]
        i = 1

        while i < len(waypoints) - 1:
            # 檢查當前點是否是轉彎點
            if i > 0 and i < len(waypoints) - 1:
                seg_before = PathSegment(waypoints[i - 1], waypoints[i], 0)
                seg_after = PathSegment(waypoints[i], waypoints[i + 1], 1)
                angle = self._calculate_angle_change(seg_before, seg_after)

                # 如果角度變化很小（< 10度），可能是冗餘轉彎點
                if angle < 10:
                    dist_direct = self._calculate_distance(waypoints[i - 1], waypoints[i + 1])
                    dist_via_current = (
                        self._calculate_distance(waypoints[i - 1], waypoints[i]) +
                        self._calculate_distance(waypoints[i], waypoints[i + 1])
                    )

                    # 如果繞道距離不比直達距離長很多，可以跳過這個點
                    if dist_via_current < dist_direct * 1.05:
                        i += 1
                        continue

                result.append(waypoints[i])
            else:
                result.append(waypoints[i])

            i += 1

        result.append(waypoints[-1])
        return result

    def get_optimization_summary(self) -> Dict:
        """獲取優化摘要"""
        return {
            'state': self.current_state.value,
            'best_score': self.best_score,
            'iterations': len(self.optimization_history),
            'tabu_list_size': len(self.tabu_list),
            'final_waypoints': len(self.best_solution) if self.best_solution else 0
        }


# ========================================
# 整合介面類
# ========================================

class PathOptimizationIntegration:
    """
    路徑優化整合介面
    
    提供與現有系統的無縫整合
    """
    
    def __init__(self, app=None):
        """
        初始化整合介面
        
        Args:
            app: 主應用程式實例（DronePathPlannerApp）
        """
        self.app = app
        self.optimizer = PathLoopClosureOptimizer()
        
        # 自動優化設定
        self.auto_optimize = True
        self.optimization_mode = 'quick'  # 'quick', 'thorough', 'background'
        
    def set_optimization_mode(self, mode: str):
        """設定優化模式"""
        if mode in ['quick', 'thorough', 'background']:
            self.optimization_mode = mode
            logger.info(f"優化模式設定為: {mode}")
    
    def optimize_waypoints(self, waypoints: List[Tuple[float, float]],
                          obstacles: List = None,
                          boundary: List[Tuple[float, float]] = None) -> List[Tuple[float, float]]:
        """
        優化航點列表
        
        根據設定的模式進行優化
        """
        if not waypoints:
            return waypoints
        
        logger.info(f"開始路徑優化: {len(waypoints)} 個航點, 模式: {self.optimization_mode}")
        
        if self.optimization_mode == 'quick':
            return self.optimizer.quick_fix_path(waypoints, obstacles, boundary)
        
        elif self.optimization_mode == 'thorough':
            return self.optimizer.optimize_path_tabu_search(waypoints, obstacles, boundary)
        
        elif self.optimization_mode == 'background':
            # 先返回快速修正結果，同時啟動背景優化
            quick_result = self.optimizer.quick_fix_path(waypoints, obstacles, boundary)
            
            def on_complete(result, score, history):
                logger.info(f"背景優化完成: 分數 = {score:.2f}")
                if self.app:
                    # 更新UI（需要在主線程中執行）
                    self.app.after(0, lambda: self._update_optimized_path(result))
            
            self.optimizer.start_background_optimization(waypoints, obstacles, boundary, on_complete)
            return quick_result
        
        return waypoints
    
    def _update_optimized_path(self, optimized_waypoints: List[Tuple[float, float]]):
        """更新優化後的路徑（UI回調）"""
        if self.app:
            logger.info("更新UI顯示優化後的路徑")
            # 可以在這裡添加UI更新邏輯
    
    def validate_and_report(self, waypoints: List[Tuple[float, float]],
                           obstacles: List = None,
                           boundary: List[Tuple[float, float]] = None) -> str:
        """
        驗證路徑並生成報告
        
        Returns:
            驗證報告字符串
        """
        result = self.optimizer.validate_path(waypoints, obstacles, boundary)
        
        report = "=" * 40 + "\n"
        report += "路徑驗證報告\n"
        report += "=" * 40 + "\n\n"
        
        report += f"航點數量: {len(waypoints)}\n"
        report += f"驗證結果: {'通過' if result.is_valid else '不通過'}\n"
        report += f"整體分數: {result.score:.2f}\n\n"
        
        if result.issues:
            report += "發現問題:\n"
            for issue in result.issues:
                report += f"  ⚠️ {issue}\n"
            report += "\n"
        
        if result.duplicate_indices:
            report += f"重複航點: {len(result.duplicate_indices)} 組\n"
            for i, j in result.duplicate_indices[:5]:
                report += f"  - 航點 {i} 和 {j}\n"
            report += "\n"
        
        if result.proximity_violations:
            report += f"鄰近度違規: {len(result.proximity_violations)} 組\n"
            for i, j, dist in result.proximity_violations[:5]:
                report += f"  - 段 {i} 和段 {j}, 距離 {dist:.2f}m\n"
            report += "\n"
        
        # 閉環檢測
        closures = self.optimizer.detect_loop_closures(waypoints)
        if closures:
            report += f"閉環檢測: 發現 {len(closures)} 處相似路徑\n"
            for i, j, sim in closures[:5]:
                report += f"  - 段 {i} 和段 {j}, 相似度 {sim:.2f}\n"
        else:
            report += "閉環檢測: 無相似路徑\n"
        
        report += "\n" + "=" * 40
        
        return report


# 導出
__all__ = [
    'PathLoopClosureOptimizer',
    'PathOptimizationIntegration',
    'OptimizationState',
    'ValidationResult',
    'PathSegment'
]
