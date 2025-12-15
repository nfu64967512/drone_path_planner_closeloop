"""
障礙物UI擴展模組 - 整合閉環檢測優化版
修復顏色格式、改進繞行演算法、圖層管理
新增：閉環檢測優化控制面板

作者: 維士曾
日期: 2025-12-15
"""

import tkinter as tk
from tkinter import ttk, messagebox
from typing import Optional, Tuple, List
from obstacle_manager import ObstacleManager, Obstacle
from logger_utils import logger


class ObstacleUIExtension:
    """障礙物UI擴展 - 整合閉環檢測優化版"""
    
    def __init__(self, app):
        self.app = app
        self.obstacle_manager = ObstacleManager()
        
        # 創建狀態
        self.creating_mode = False
        self.delete_mode = False
        self.selected_obstacle: Optional[Obstacle] = None
        
        # 默認參數
        self.default_radius = 5.0
        self.default_safe_distance = 1.0
        
        # 保存原始地圖點擊處理器
        self.original_map_click_handler = None
        
        # 閉環檢測優化設定
        self.optimization_mode_var = None
        self.auto_optimize_var = None
    
    def add_obstacle_ui(self, parent_frame):
        """添加障礙物管理UI"""
        obstacle_frame = ttk.LabelFrame(parent_frame, text="障礙物管理", 
                                       padding="10", style='Modern.TLabelframe')
        obstacle_frame.pack(fill=tk.X, pady=(0, 10))
        
        # 說明
        info = "🛑 點擊地圖創建障礙物\n   選中後可調整大小"
        ttk.Label(obstacle_frame, text=info, justify=tk.LEFT,
                 font=("Segoe UI", 8), 
                 foreground=self.app.colors['text_secondary']).pack(anchor=tk.W, pady=(0, 5))
        
        # 半徑設定
        ttk.Label(obstacle_frame, text="障礙物半徑:").pack(anchor=tk.W, pady=(5, 0))
        from ui_components import ModernSlider
        self.radius_slider = ModernSlider(
            obstacle_frame, label="半徑", from_=1, to=100,
            value=self.default_radius, resolution=0.5,
            command=self.on_radius_change, unit="m"
        )
        self.radius_slider.pack(fill=tk.X, pady=2)
        self.app.modern_sliders['obstacle_radius'] = self.radius_slider
        
        # 安全距離
        ttk.Label(obstacle_frame, text="安全距離:").pack(anchor=tk.W, pady=(5, 0))
        self.safe_slider = ModernSlider(
            obstacle_frame, label="安全距離", from_=0.5, to=10,
            value=self.default_safe_distance, resolution=0.5,
            command=self.on_safe_distance_change, unit="m"
        )
        self.safe_slider.pack(fill=tk.X, pady=2)
        self.app.modern_sliders['obstacle_safe_dist'] = self.safe_slider
        
        # 按鈕
        button_frame = tk.Frame(obstacle_frame, bg='white')
        button_frame.pack(fill=tk.X, pady=(10, 0))
        
        self.create_btn = ttk.Button(button_frame, text="創建障礙物", 
                                     command=self.toggle_create_mode,
                                     style='Primary.TButton', width=14)
        self.create_btn.pack(side=tk.LEFT, padx=(0, 5))
        
        ttk.Button(button_frame, text="刪除障礙物", 
                  command=self.toggle_delete_mode,
                  style='Warning.TButton', width=14).pack(side=tk.LEFT)
        
        # 計數
        self.info_label = ttk.Label(obstacle_frame, text="目前障礙物: 0 個",
                                    font=("Segoe UI", 8),
                                    foreground=self.app.colors['text_secondary'])
        self.info_label.pack(anchor=tk.W, pady=(10, 0))
        
        # ====== 新增：閉環檢測優化控制 ======
        self.add_loop_closure_ui(parent_frame)
    
    def add_loop_closure_ui(self, parent_frame):
        """添加閉環檢測優化控制UI"""
        loop_frame = ttk.LabelFrame(parent_frame, text="🔄 路徑閉環檢測優化", 
                                   padding="10", style='Modern.TLabelframe')
        loop_frame.pack(fill=tk.X, pady=(0, 10))
        
        # 說明
        info_text = (
            "類似 Kimera VIO 閉環檢測\n"
            "• 識別重複路徑段\n"
            "• 檢測過於接近的路徑\n"
            "• 禁忌搜索遞迴優化"
        )
        ttk.Label(loop_frame, text=info_text, justify=tk.LEFT,
                 font=("Segoe UI", 8), 
                 foreground=self.app.colors['text_secondary']).pack(anchor=tk.W, pady=(0, 8))
        
        # 優化模式選擇
        mode_frame = tk.Frame(loop_frame, bg='white')
        mode_frame.pack(fill=tk.X, pady=(0, 5))
        
        ttk.Label(mode_frame, text="優化模式:").pack(side=tk.LEFT)
        
        self.optimization_mode_var = tk.StringVar(value="quick")
        mode_combo = ttk.Combobox(
            mode_frame, 
            textvariable=self.optimization_mode_var,
            values=["none", "quick", "thorough"],
            state="readonly", 
            width=12,
            style='Modern.TCombobox'
        )
        mode_combo.pack(side=tk.LEFT, padx=(5, 0))
        mode_combo.bind('<<ComboboxSelected>>', self.on_optimization_mode_change)
        
        # 模式說明
        self.mode_info_label = ttk.Label(
            loop_frame, 
            text="⚡ 快速修正：移除重複、合併過近點",
            font=("Segoe UI", 8),
            foreground=self.app.colors['success']
        )
        self.mode_info_label.pack(anchor=tk.W, pady=(0, 5))
        
        # 參數設定
        param_frame = tk.Frame(loop_frame, bg='white')
        param_frame.pack(fill=tk.X, pady=(5, 0))
        
        # 重複閾值
        ttk.Label(param_frame, text="重複閾值:").pack(side=tk.LEFT)
        self.duplicate_threshold_var = tk.DoubleVar(value=2.0)
        duplicate_spin = ttk.Spinbox(
            param_frame, 
            from_=0.5, to=10.0, 
            increment=0.5,
            textvariable=self.duplicate_threshold_var,
            width=6
        )
        duplicate_spin.pack(side=tk.LEFT, padx=(5, 10))
        ttk.Label(param_frame, text="m").pack(side=tk.LEFT)
        
        # 鄰近閾值
        ttk.Label(param_frame, text="鄰近閾值:").pack(side=tk.LEFT, padx=(10, 0))
        self.proximity_threshold_var = tk.DoubleVar(value=3.0)
        proximity_spin = ttk.Spinbox(
            param_frame, 
            from_=1.0, to=20.0, 
            increment=0.5,
            textvariable=self.proximity_threshold_var,
            width=6
        )
        proximity_spin.pack(side=tk.LEFT, padx=(5, 0))
        ttk.Label(param_frame, text="m").pack(side=tk.LEFT)
        
        # 操作按鈕
        btn_frame = tk.Frame(loop_frame, bg='white')
        btn_frame.pack(fill=tk.X, pady=(10, 0))
        
        ttk.Button(
            btn_frame, 
            text="驗證路徑", 
            command=self.validate_current_path,
            style='Primary.TButton', 
            width=10
        ).pack(side=tk.LEFT, padx=(0, 5))
        
        ttk.Button(
            btn_frame, 
            text="手動優化", 
            command=self.manual_optimize_path,
            style='Success.TButton', 
            width=10
        ).pack(side=tk.LEFT, padx=(0, 5))
        
        ttk.Button(
            btn_frame, 
            text="查看報告", 
            command=self.show_optimization_report,
            width=10
        ).pack(side=tk.LEFT)
        
        # 優化結果顯示
        self.optimization_result_label = ttk.Label(
            loop_frame, 
            text="尚未執行優化",
            font=("Segoe UI", 8),
            foreground=self.app.colors['text_secondary']
        )
        self.optimization_result_label.pack(anchor=tk.W, pady=(10, 0))
    
    def on_optimization_mode_change(self, event=None):
        """優化模式改變事件"""
        mode = self.optimization_mode_var.get()
        
        # 更新障礙物管理器的優化模式
        self.obstacle_manager.set_optimization_mode(mode)
        
        # 更新模式說明
        mode_descriptions = {
            "none": "⏸️ 不優化：保持原始路徑",
            "quick": "⚡ 快速修正：移除重複、合併過近點",
            "thorough": "🔬 完整優化：禁忌搜索迭代修正"
        }
        self.mode_info_label.config(text=mode_descriptions.get(mode, ""))
        
        # 更新閾值設定
        if self.obstacle_manager.loop_closure_optimizer:
            self.obstacle_manager.loop_closure_optimizer.duplicate_threshold = self.duplicate_threshold_var.get()
            self.obstacle_manager.loop_closure_optimizer.proximity_threshold = self.proximity_threshold_var.get()
        
        logger.info(f"優化模式切換為: {mode}")
    
    def validate_current_path(self):
        """驗證當前路徑"""
        if not hasattr(self.app, 'current_waypoint_results') or not self.app.current_waypoint_results:
            messagebox.showinfo("提示", "請先預覽路徑")
            return
        
        # 收集所有航點
        all_waypoints = []
        for lines, waypoints, loiter_time in self.app.current_waypoint_results:
            all_waypoints.extend(waypoints)
        
        if not all_waypoints:
            messagebox.showinfo("提示", "無可驗證的航點")
            return
        
        # 執行驗證
        validation = self.obstacle_manager.validate_path(
            all_waypoints, 
            self.app.corners if hasattr(self.app, 'corners') else None
        )
        
        # 顯示結果
        result_text = f"驗證結果: {'✅ 通過' if validation['is_valid'] else '❌ 不通過'}\n"
        result_text += f"分數: {validation['score']:.2f}\n"
        
        if validation['issues']:
            result_text += f"問題: {', '.join(validation['issues'][:3])}"
        else:
            result_text += "無問題發現"
        
        self.optimization_result_label.config(text=result_text)
        
        # 詳細訊息框
        detail_msg = f"""
路徑驗證報告
================
航點總數: {len(all_waypoints)}
驗證結果: {'通過' if validation['is_valid'] else '不通過'}
整體分數: {validation['score']:.2f}

重複航點: {validation.get('duplicate_count', 0)} 組
鄰近違規: {validation.get('proximity_violations', 0)} 組
閉環檢測: {validation.get('closures', 0)} 處

問題列表:
"""
        for issue in validation.get('issues', []):
            detail_msg += f"  • {issue}\n"
        
        if not validation.get('issues'):
            detail_msg += "  （無問題）"
        
        messagebox.showinfo("驗證結果", detail_msg)
    
    def manual_optimize_path(self):
        """手動執行路徑優化"""
        if not hasattr(self.app, 'current_waypoint_results') or not self.app.current_waypoint_results:
            messagebox.showinfo("提示", "請先預覽路徑")
            return
        
        # 確認優化模式
        mode = self.optimization_mode_var.get()
        if mode == "none":
            messagebox.showinfo("提示", "請先選擇優化模式（quick 或 thorough）")
            return
        
        # 收集所有航點
        all_waypoints = []
        for lines, waypoints, loiter_time in self.app.current_waypoint_results:
            all_waypoints.extend(waypoints)
        
        if not all_waypoints:
            messagebox.showinfo("提示", "無可優化的航點")
            return
        
        # 更新優化器參數
        if self.obstacle_manager.loop_closure_optimizer:
            self.obstacle_manager.loop_closure_optimizer.duplicate_threshold = self.duplicate_threshold_var.get()
            self.obstacle_manager.loop_closure_optimizer.proximity_threshold = self.proximity_threshold_var.get()
        
        original_count = len(all_waypoints)
        
        # 執行優化
        try:
            if mode == "quick":
                optimized = self.obstacle_manager.loop_closure_optimizer.quick_fix_path(
                    all_waypoints,
                    self.obstacle_manager.obstacles,
                    self.app.corners if hasattr(self.app, 'corners') else None
                )
            else:  # thorough
                optimized = self.obstacle_manager.loop_closure_optimizer.optimize_path_tabu_search(
                    all_waypoints,
                    self.obstacle_manager.obstacles,
                    self.app.corners if hasattr(self.app, 'corners') else None
                )
            
            optimized_count = len(optimized)
            
            # 更新結果顯示
            result_text = f"✅ 優化完成: {original_count} → {optimized_count} 航點\n"
            result_text += f"減少: {original_count - optimized_count} 個 "
            result_text += f"({((original_count - optimized_count) / original_count * 100):.1f}%)"
            
            self.optimization_result_label.config(text=result_text)
            
            # 獲取優化摘要
            summary = self.obstacle_manager.loop_closure_optimizer.get_optimization_summary()
            
            messagebox.showinfo("優化完成", f"""
路徑優化完成
================
原始航點: {original_count}
優化後: {optimized_count}
減少: {original_count - optimized_count} 個 ({((original_count - optimized_count) / original_count * 100):.1f}%)

優化狀態: {summary['state']}
最終分數: {summary['best_score']:.2f}
迭代次數: {summary['iterations']}
            """)
            
            logger.info(f"手動優化完成: {original_count} → {optimized_count}")
            
        except Exception as e:
            logger.error(f"優化失敗: {e}")
            messagebox.showerror("錯誤", f"優化失敗: {str(e)}")
    
    def show_optimization_report(self):
        """顯示優化報告"""
        if not hasattr(self.app, 'current_waypoint_results') or not self.app.current_waypoint_results:
            messagebox.showinfo("提示", "請先預覽路徑")
            return
        
        # 收集所有航點
        all_waypoints = []
        for lines, waypoints, loiter_time in self.app.current_waypoint_results:
            all_waypoints.extend(waypoints)
        
        if not all_waypoints:
            messagebox.showinfo("提示", "無可報告的航點")
            return
        
        # 生成報告
        report = self.obstacle_manager.get_optimization_report(
            all_waypoints,
            self.app.corners if hasattr(self.app, 'corners') else None
        )
        
        # 創建報告視窗
        report_window = tk.Toplevel(self.app)
        report_window.title("路徑優化報告")
        report_window.geometry("500x600")
        
        # 報告文本框
        text_frame = tk.Frame(report_window)
        text_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        text_widget = tk.Text(text_frame, wrap=tk.WORD, font=("Consolas", 10))
        scrollbar = ttk.Scrollbar(text_frame, orient=tk.VERTICAL, command=text_widget.yview)
        text_widget.configure(yscrollcommand=scrollbar.set)
        
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        text_widget.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        text_widget.insert(tk.END, report)
        text_widget.configure(state=tk.DISABLED)
        
        # 關閉按鈕
        ttk.Button(
            report_window, 
            text="關閉", 
            command=report_window.destroy
        ).pack(pady=10)
    
    def toggle_create_mode(self):
        """切換創建模式"""
        if self.creating_mode:
            self.exit_create_mode()
        else:
            self.enter_create_mode()
    
    def enter_create_mode(self):
        """進入創建模式"""
        self.creating_mode = True
        self.delete_mode = False
        self.create_btn.config(text="取消創建")
        
        # 替換地圖點擊處理器
        self.original_map_click_handler = self.app.on_map_click
        self.app.map.add_left_click_map_command(self.on_create_click)
        
        logger.info("進入障礙物創建模式 - 點擊地圖創建")
    
    def exit_create_mode(self):
        """退出創建模式"""
        self.creating_mode = False
        self.create_btn.config(text="創建障礙物")
        
        # 恢復原始處理器
        if self.original_map_click_handler:
            self.app.map.add_left_click_map_command(self.original_map_click_handler)
            self.original_map_click_handler = None
    
    def on_create_click(self, coords):
        """創建障礙物（點擊即創建）"""
        lat, lon = coords
        
        # 創建障礙物對象
        obstacle = self.obstacle_manager.add_obstacle(
            (lat, lon), 
            self.default_radius,
            self.default_safe_distance
        )
        
        # 創建顯示
        self.create_obstacle_display(obstacle)
        
        # 設為選中
        self.selected_obstacle = obstacle
        
        # 更新計數
        self.update_info()
        
        logger.info(f"創建障礙物: 中心({lat:.6f}, {lon:.6f}), "
                   f"半徑{self.default_radius}m")
    
    def create_obstacle_display(self, obstacle: Obstacle):
        """創建障礙物顯示（修復顏色格式）"""
        try:
            lat, lon = obstacle.center
            
            # 標記
            obstacle.marker = self.app.map.set_marker(
                lat, lon,
                text=f"🛑\n{obstacle.radius:.1f}m",
                marker_color_circle="#8B0000",
                marker_color_outside="#8B0000"
            )
            
            # 安全範圍圓圈（使用純色，不帶透明度）
            safe_points = self.generate_circle_points(lat, lon, obstacle.effective_radius, 36)
            obstacle.safe_circle = self.app.map.set_polygon(
                safe_points,
                fill_color="#FFCC99",  # 淺橘色替代半透明
                outline_color="#FF8C00",
                border_width=1
            )
            
            # 障礙物圓圈（使用純色）
            circle_points = self.generate_circle_points(lat, lon, obstacle.radius, 36)
            obstacle.circle = self.app.map.set_polygon(
                circle_points,
                fill_color="#CD5C5C",  # 紅色替代半透明
                outline_color="#8B0000",
                border_width=2
            )
            
            # 加入paths以支持縮放
            self.app.paths.append(obstacle.safe_circle)
            self.app.paths.append(obstacle.circle)
            
        except Exception as e:
            logger.error(f"創建障礙物顯示失敗: {e}")
    
    def on_radius_change(self, value):
        """半徑改變"""
        self.default_radius = value
        
        # 如果有選中的障礙物，更新它
        if self.selected_obstacle:
            self.selected_obstacle.radius = value
            self.update_obstacle_display(self.selected_obstacle)
    
    def on_safe_distance_change(self, value):
        """安全距離改變"""
        self.default_safe_distance = value
        
        if self.selected_obstacle:
            self.selected_obstacle.safe_distance = value
            self.update_obstacle_display(self.selected_obstacle)
    
    def update_obstacle_display(self, obstacle: Obstacle):
        """更新障礙物顯示"""
        try:
            # 刪除舊圓圈
            if obstacle.circle:
                if obstacle.circle in self.app.paths:
                    self.app.paths.remove(obstacle.circle)
                obstacle.circle.delete()
            
            if obstacle.safe_circle:
                if obstacle.safe_circle in self.app.paths:
                    self.app.paths.remove(obstacle.safe_circle)
                obstacle.safe_circle.delete()
            
            # 更新標記文字
            if obstacle.marker:
                obstacle.marker.delete()
            
            lat, lon = obstacle.center
            obstacle.marker = self.app.map.set_marker(
                lat, lon,
                text=f"🛑\n{obstacle.radius:.1f}m",
                marker_color_circle="#8B0000",
                marker_color_outside="#8B0000"
            )
            
            # 重新創建圓圈（使用純色）
            safe_points = self.generate_circle_points(lat, lon, obstacle.effective_radius, 36)
            obstacle.safe_circle = self.app.map.set_polygon(
                safe_points,
                fill_color="#FFCC99",
                outline_color="#FF8C00",
                border_width=1
            )
            
            circle_points = self.generate_circle_points(lat, lon, obstacle.radius, 36)
            obstacle.circle = self.app.map.set_polygon(
                circle_points,
                fill_color="#CD5C5C",
                outline_color="#8B0000",
                border_width=2
            )
            
            # 重新加入paths
            self.app.paths.append(obstacle.safe_circle)
            self.app.paths.append(obstacle.circle)
            
        except Exception as e:
            logger.error(f"更新障礙物顯示失敗: {e}")
    
    def generate_circle_points(self, center_lat, center_lon, radius_m, num_points=36):
        """生成圓形點（正確的公尺轉度數）"""
        import math
        points = []
        
        for i in range(num_points + 1):
            angle = 2 * math.pi * i / num_points
            dlat = (radius_m / 111111.0) * math.cos(angle)
            dlon = (radius_m / 111111.0) * math.sin(angle) / math.cos(math.radians(center_lat))
            points.append((center_lat + dlat, center_lon + dlon))
        
        return points
    
    def toggle_delete_mode(self):
        """切換刪除模式"""
        if self.delete_mode:
            self.exit_delete_mode()
        else:
            self.enter_delete_mode()
    
    def enter_delete_mode(self):
        """進入刪除模式"""
        self.delete_mode = True
        self.creating_mode = False
        
        self.original_map_click_handler = self.app.on_map_click
        self.app.map.add_left_click_map_command(self.on_delete_click)
        
        logger.info("進入刪除模式 - 點擊障礙物刪除")
    
    def exit_delete_mode(self):
        """退出刪除模式"""
        self.delete_mode = False
        
        if self.original_map_click_handler:
            self.app.map.add_left_click_map_command(self.original_map_click_handler)
            self.original_map_click_handler = None
    
    def on_delete_click(self, coords):
        """刪除障礙物"""
        lat, lon = coords
        removed = self.obstacle_manager.remove_nearest_obstacle((lat, lon), threshold_m=100.0)
        
        if removed:
            # 從paths移除
            if removed.circle in self.app.paths:
                self.app.paths.remove(removed.circle)
            if removed.safe_circle in self.app.paths:
                self.app.paths.remove(removed.safe_circle)
            
            # 刪除顯示
            try:
                if removed.marker:
                    removed.marker.delete()
                if removed.circle:
                    removed.circle.delete()
                if removed.safe_circle:
                    removed.safe_circle.delete()
            except:
                pass
            
            if self.selected_obstacle == removed:
                self.selected_obstacle = None
            
            self.update_info()
            logger.info(f"已刪除障礙物: {removed.center}")
        
        # 退出刪除模式
        self.exit_delete_mode()
    
    def clear_all_obstacles(self):
        """清除所有障礙物"""
        for obstacle in self.obstacle_manager.obstacles[:]:
            # 從paths移除
            if obstacle.circle in self.app.paths:
                self.app.paths.remove(obstacle.circle)
            if obstacle.safe_circle in self.app.paths:
                self.app.paths.remove(obstacle.safe_circle)
            
            # 刪除顯示
            try:
                if obstacle.marker:
                    obstacle.marker.delete()
                if obstacle.circle:
                    obstacle.circle.delete()
                if obstacle.safe_circle:
                    obstacle.safe_circle.delete()
            except:
                pass
        
        self.obstacle_manager.clear_all()
        self.selected_obstacle = None
        self.update_info()
        logger.info("已清除所有障礙物")
    
    def update_info(self):
        """更新信息"""
        count = len(self.obstacle_manager.obstacles)
        self.info_label.config(text=f"目前障礙物: {count} 個")
    
    def apply_obstacle_avoidance(self, waypoints, boundary_corners=None, min_spacing=None):
        """應用障礙物避讓（傳入邊界和最小間距）"""
        if not self.obstacle_manager.obstacles:
            # 即使沒有障礙物，也可以進行閉環檢測優化
            if self.obstacle_manager.optimization_enabled and self.obstacle_manager.optimization_mode != 'none':
                logger.info("無障礙物，僅執行閉環檢測優化")
                return self.obstacle_manager._apply_loop_closure_optimization(waypoints, boundary_corners)
            return waypoints

        logger.info(f"應用障礙物繞行: {len(self.obstacle_manager.obstacles)} 個")
        return self.obstacle_manager.filter_waypoints_with_detour(waypoints, boundary_corners, min_spacing)
