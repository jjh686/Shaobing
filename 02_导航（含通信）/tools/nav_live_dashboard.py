#!/usr/bin/env python3
"""Standalone live 2D dashboard for the sentry navigation stack.

Default topics match ``scripts/pb_real_nav.launch.py`` / ``local/pb_real_nav2.yaml``.
Run through ``bash scripts/nav_dashboard.sh`` on the robot's Ubuntu desktop so
ROS 2 Humble is sourced.  ``--demo`` previews the GUI with synthetic data and is
always badged DEMO; it is not real-robot evidence.

The default remains a read-only observer.  ``--allow-goals`` explicitly enables
manual map clicks and an ordered single-goal NavigateToPose mission (one goal
at a time, advancing only after a confirmed success).  It never enables the
chassis and is not a hardware emergency stop.
"""

from __future__ import annotations

import argparse
import base64
import math
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

try:
    import tkinter as tk
    import tkinter.font as tkfont
    from tkinter import messagebox
    import numpy as np
except Exception as exc:  # pragma: no cover - depends on host packages
    sys.stderr.write(
        "缺少图形/数组依赖: %s\n"
        "Ubuntu 上安装: sudo apt install python3-tk python3-numpy\n" % exc
    )
    raise SystemExit(2)

from nav_dashboard_core import (
    DashboardSnapshot,
    DashboardState,
    NAV_STATUS_ZH,
    MAX_ROUTE_WAYPOINTS,
    RouteEditor,
    SceneRenderer,
    TelemetryWriter,
    ViewTransform,
    grid_world_bounds,
    rgb_to_png,
)


# ---- palette (dark instrument panel around a light occupancy map) ----------
BG = "#070B12"
PANEL = "#0D1520"
PANEL_2 = "#111C2B"
LINE = "#1E2D40"
TEXT = "#E9EFF8"
MUTED = "#8292A8"
GREEN = "#3DF58B"
CYAN = "#35D0FF"
ORANGE = "#FFB020"
YELLOW = "#FFE066"
AMBER = "#FFB84D"
RED = "#FF5C6C"
ROUTE_COLOR = "#FF7AD9"
ROUTE_DARK = "#32122D"
DEFAULT_WAYPOINT_SPACING_M = 0.9

MAP_FREE_LEGEND = "#C8CFD8"
MAP_OCC_LEGEND = "#394352"
GLOBAL_LEGEND = "#FFB84D"
LOCAL_LEGEND = "#FF4D6D"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="烧饼哨兵独立实时导航看板（默认只读，可选手动航点写入）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--demo", action="store_true", help="合成数据预览界面（明确标注 DEMO，非实车）")
    parser.add_argument(
        "--ros",
        action="store_true",
        help="显式选择真实 ROS 2 模式（本来就是默认模式；与 --demo 二选一）",
    )
    parser.add_argument("--demo-seconds", type=float, default=0.0, help=argparse.SUPPRESS)
    parser.add_argument("--geometry", default="1400x860", help="窗口大小 WxH")
    parser.add_argument("--fullscreen", action="store_true", help="全屏显示")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--global-costmap-topic", default="/global_costmap/costmap")
    parser.add_argument("--local-costmap-topic", default="/local_costmap/costmap")
    parser.add_argument("--plan-topic", default="/plan")
    parser.add_argument("--action-status-topic", default="/navigate_to_pose/_action/status")
    parser.add_argument("--fixed-frame", default="map")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--csv-dir", default=None, help="遥测 CSV 目录（默认 local/dashboard_logs）")
    parser.add_argument("--no-csv", action="store_true", help="不写遥测 CSV")
    parser.add_argument(
        "--allow-goals",
        action="store_true",
        help="显式开启写入：点击地图添加航点，逐点发送 NavigateToPose（成功才发下一点）；不使能底盘、不替代急停",
    )
    parser.add_argument(
        "--goal-action",
        default="/navigate_to_pose",
        help="Nav2 单点动作名（仅 --allow-goals 时使用）",
    )
    parser.add_argument(
        "--through-action",
        dest="goal_action",
        help=argparse.SUPPRESS,
    )
    args = parser.parse_args(argv)
    if args.ros and args.demo:
        parser.error("--ros 与 --demo 不能同时使用")
    return args


class DashboardApp:
    TICK_MS = 50
    REBUILD_MIN_INTERVAL = 0.18

    def __init__(self, root: tk.Tk, state: DashboardState, feed, args):
        self.root = root
        self.state = state
        self.feed = feed
        self.args = args
        self.demo = getattr(feed, "mode", "ros") == "demo"
        self._closed = False

        self._renderer = SceneRenderer()
        self._photo = None
        self._image_item = None
        self._view: ViewTransform | None = None
        self._canvas_size = (0, 0)
        self._auto_fit = True
        self._fitted_map_seq = None
        self._dirty = True
        self._layer_sig = None
        self._last_rebuild = 0.0
        self._last_snapshot = state.snapshot()
        self._last_csv = 0.0
        self._writer: TelemetryWriter | None = None
        self._csv_var = tk.StringVar(master=root, value="CSV：—")
        self._last_error = ("", 0.0)
        self._pan_anchor = None
        self._badge_state = None
        self._state_color = None
        self._csv_status = ""
        self._root_dir = Path(__file__).resolve().parent.parent
        self.allow_goals = bool(getattr(args, "allow_goals", False))
        self._route = RouteEditor()
        self._pan_origin = None
        self._pan_moved = False
        self._route_notice = ("", 0.0, MUTED)
        self._route_button_sig = None
        self._route_text_sig = None

        self._configure_window()
        self._configure_fonts()
        self._build_ui()
        self._init_csv()
        self._bind_events()

    # ---- setup -------------------------------------------------------------
    def _configure_window(self):
        self.root.title("烧饼哨兵 · 导航实时看板")
        self.root.geometry(self.args.geometry)
        self.root.minsize(1100, 720)
        self.root.configure(bg=BG)
        if self.args.fullscreen:
            self.root.attributes("-fullscreen", True)

    def _pick_family(self, candidates):
        families = set(tkfont.families(self.root))
        for name in candidates:
            if name in families:
                return name
        return tkfont.nametofont("TkDefaultFont").actual("family")

    def _configure_fonts(self):
        ui = self._pick_family(
            (
                "Noto Sans CJK SC",
                "Noto Sans SC",
                "WenQuanYi Micro Hei",
                "Source Han Sans SC",
                "Source Han Sans CN",
                "Microsoft YaHei UI",
                "Microsoft YaHei",
                "PingFang SC",
                "Ubuntu",
                "DejaVu Sans",
            )
        )
        mono = self._pick_family(
            (
                "JetBrains Mono",
                "Cascadia Mono",
                "DejaVu Sans Mono",
                "Liberation Mono",
                "Consolas",
                "Courier New",
            )
        )
        cjk_candidates = (
            "Noto Sans CJK SC",
            "Noto Sans SC",
            "WenQuanYi Micro Hei",
            "Source Han Sans SC",
            "Microsoft YaHei UI",
            "Microsoft YaHei",
            "PingFang SC",
            "Droid Sans Fallback",
        )
        if ui not in set(tkfont.families(self.root)) or not any(
            c in set(tkfont.families(self.root)) for c in cjk_candidates
        ):
            print("提示：未检测到中文字体，中文可能显示为方框；可安装 fonts-noto-cjk。", file=sys.stderr)
        self.f_title = tkfont.Font(root=self.root, family=ui, size=17, weight="bold")
        self.f_sub = tkfont.Font(root=self.root, family=ui, size=8, weight="bold")
        self.f_clock = tkfont.Font(root=self.root, family=mono, size=15, weight="bold")
        self.f_date = tkfont.Font(root=self.root, family=mono, size=8)
        self.f_badge = tkfont.Font(root=self.root, family=ui, size=10, weight="bold")
        self.f_section = tkfont.Font(root=self.root, family=ui, size=9, weight="bold")
        self.f_state = tkfont.Font(root=self.root, family=ui, size=17, weight="bold")
        self.f_note = tkfont.Font(root=self.root, family=ui, size=9)
        self.f_small = tkfont.Font(root=self.root, family=ui, size=9)
        self.f_tiny = tkfont.Font(root=self.root, family=ui, size=8)
        self.f_value = tkfont.Font(root=self.root, family=mono, size=10, weight="bold")
        self.f_number = tkfont.Font(root=self.root, family=mono, size=15, weight="bold")
        self.f_layer = tkfont.Font(root=self.root, family=ui, size=9)
        self.f_button = tkfont.Font(root=self.root, family=ui, size=9, weight="bold")

    def _section(self, parent, text):
        tk.Label(parent, text=text, font=self.f_section, bg=PANEL, fg="#9FB4CD").pack(
            anchor="w", pady=(8, 3)
        )
        tk.Frame(parent, bg=LINE, height=1).pack(fill="x", pady=(0, 5))

    def _value_row(self, parent, label, key, initial="—", font=None):
        row = tk.Frame(parent, bg=PANEL)
        row.pack(fill="x", pady=2)
        tk.Label(row, text=label, font=self.f_small, bg=PANEL, fg=MUTED).pack(side="left")
        var = tk.StringVar(master=self.root, value=initial)
        label_widget = tk.Label(
            row,
            textvariable=var,
            font=font or self.f_value,
            bg=PANEL,
            fg=TEXT,
            anchor="e",
        )
        label_widget.pack(side="right")
        self.hud_vars[key] = var
        self.hud_labels[key] = label_widget

    def _build_ui(self):
        self.hud_vars = {}
        self.hud_labels = {}
        # ----- header -----
        header = tk.Frame(self.root, bg=PANEL, height=66)
        header.grid(row=0, column=0, sticky="ew")
        header.grid_propagate(False)
        tk.Frame(header, bg=GREEN, width=4, height=38).pack(side="left", padx=(18, 12), pady=14)
        title_box = tk.Frame(header, bg=PANEL)
        title_box.pack(side="left", pady=(9, 6))
        tk.Label(
            title_box, text="烧饼哨兵 · 导航实时看板", font=self.f_title, bg=PANEL, fg=TEXT
        ).pack(anchor="w")
        tk.Label(
            title_box,
            text=(
                "SENTRY NAV LIVE DASHBOARD  ·  MANUAL WAYPOINT CONTROL  ·  OPT-IN"
                if self.allow_goals
                else "SENTRY NAV LIVE DASHBOARD  ·  READ-ONLY ROS 2 VISUALIZER"
            ),
            font=self.f_sub,
            bg=PANEL,
            fg=MUTED,
        ).pack(anchor="w")
        right = tk.Frame(header, bg=PANEL)
        right.pack(side="right", padx=18)
        self.badge = tk.Label(
            right,
            text="● 等待实时数据",
            font=self.f_badge,
            bg="#26191C",
            fg="#FF9B9B",
            padx=14,
            pady=7,
        )
        self.badge.pack(side="right", padx=(18, 0))
        clock_box = tk.Frame(right, bg=PANEL)
        clock_box.pack(side="right")
        self.clock_var = tk.StringVar(master=self.root, value="--:--:--")
        self.date_var = tk.StringVar(master=self.root, value="----/--/--")
        tk.Label(
            clock_box, textvariable=self.clock_var, font=self.f_clock, bg=PANEL, fg=TEXT
        ).pack(anchor="e")
        tk.Label(
            clock_box, textvariable=self.date_var, font=self.f_date, bg=PANEL, fg=MUTED
        ).pack(anchor="e")
        # 只清除看板里累计的实际轨迹；不重置机器人定位，也不影响 Nav2 目标。
        # 它与快捷键 C 走同一个入口，只读模式下也保持可用。
        self.clear_trail_button = self._route_button(
            right,
            "清除行动轨迹",
            self._clear_trail,
            always_enabled=True,
        )
        self.clear_trail_button.pack(side="right", padx=(14, 0))

        # ----- main area -----
        main = tk.Frame(self.root, bg=BG)
        main.grid(row=1, column=0, sticky="nsew")
        self.root.rowconfigure(1, weight=1)
        self.root.columnconfigure(0, weight=1)
        main.rowconfigure(0, weight=1)
        main.columnconfigure(0, weight=1)
        main.columnconfigure(1, minsize=334)

        canvas_wrap = tk.Frame(main, bg=BG)
        canvas_wrap.grid(row=0, column=0, sticky="nsew", padx=(14, 10), pady=(12, 8))
        canvas_wrap.rowconfigure(0, weight=1)
        canvas_wrap.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(
            canvas_wrap,
            bg=BG,
            highlightthickness=1,
            highlightbackground="#223147",
            bd=0,
        )
        self.canvas.grid(row=0, column=0, sticky="nsew")
        canvas_wrap.rowconfigure(0, weight=1)
        canvas_wrap.rowconfigure(1, weight=0)
        self._build_route_bar(canvas_wrap)

        sidebar = tk.Frame(main, bg=PANEL, width=334)
        sidebar.grid(row=0, column=1, sticky="ns", padx=(0, 14), pady=(12, 8))
        sidebar.grid_propagate(False)
        inner = tk.Frame(sidebar, bg=PANEL)
        inner.pack(fill="both", expand=True, padx=18, pady=10)

        # ----- run state -----
        self._section(inner, "运行状态  /  NAV STATE")
        self.state_var = tk.StringVar(master=self.root, value="等待数据")
        self.state_label = tk.Label(
            inner, textvariable=self.state_var, font=self.f_state, bg=PANEL, fg=MUTED
        )
        self.state_label.pack(anchor="w")
        self.state_note_var = tk.StringVar(master=self.root, value="等待导航节点发布实时数据")
        self.state_note = tk.Label(
            inner,
            textvariable=self.state_note_var,
            font=self.f_note,
            bg=PANEL,
            fg=MUTED,
            justify="left",
            anchor="w",
        )
        self.state_note.pack(anchor="w", pady=(2, 0))

        # ----- pose -----
        self._section(inner, "位姿与速度  /  POSE & VELOCITY")
        pose_grid = tk.Frame(inner, bg=PANEL)
        pose_grid.pack(fill="x", pady=(0, 3))
        for column, (caption, key) in enumerate((("X  [m]", "x"), ("Y  [m]", "y"), ("YAW  [°]", "yaw"))):
            pose_grid.columnconfigure(column, weight=1, uniform="pose")
            cell = tk.Frame(pose_grid, bg=PANEL)
            cell.grid(row=0, column=column, sticky="w")
            tk.Label(cell, text=caption, font=self.f_tiny, bg=PANEL, fg=MUTED).pack(anchor="w")
            var = tk.StringVar(master=self.root, value="—")
            label = tk.Label(
                cell, textvariable=var, font=self.f_number, bg=PANEL, fg=TEXT, anchor="w"
            )
            label.pack(anchor="w")
            self.hud_vars[key] = var
            self.hud_labels[key] = label
        self._value_row(inner, "线速度  /  linear", "speed")
        self._value_row(inner, "角速度  /  angular", "omega")
        self._value_row(inner, "距目标  /  distance to goal", "distance")

        # ----- path -----
        self._section(inner, "路径规划  /  PATH")
        self._value_row(inner, "规划长度  /  plan length", "plan_length")
        self._value_row(inner, "路径点  /  waypoints", "plan_points")
        self._value_row(inner, "规划更新  /  plan updates", "plan_updates")
        self._value_row(inner, "目标点  /  goal (x, y)", "goal_xy", font=self.f_small)

        # ----- data layers -----
        self._section(inner, "数据图层  /  LIVE LAYERS")
        self.layer_vars = {}
        self.layer_widgets = {}
        for key, caption in (
            ("map", "静态地图  /map"),
            ("global", "全局代价  global costmap"),
            ("local", "局部代价  local costmap"),
            ("tf", "位姿  TF fixed←base"),
            ("plan", "全局路径  /plan"),
        ):
            row = tk.Frame(inner, bg=PANEL)
            row.pack(fill="x", pady=1)
            dot = tk.Label(row, text="●", font=self.f_small, bg=PANEL, fg="#4A5668", width=2)
            dot.pack(side="left")
            tk.Label(row, text=caption, font=self.f_layer, bg=PANEL, fg=MUTED).pack(side="left")
            var = tk.StringVar(master=self.root, value="等待")
            value = tk.Label(
                row,
                textvariable=var,
                font=self.f_layer,
                bg=PANEL,
                fg="#A8B6C9",
                anchor="e",
            )
            value.pack(side="right")
            self.layer_vars[key] = var
            self.layer_widgets[key] = (dot, value)

        # ----- legend -----
        self._section(inner, "图例  /  LEGEND")
        legend = tk.Frame(inner, bg=PANEL)
        legend.pack(fill="x")
        items = (
            ("━", "全局路径 /plan", GREEN),
            ("━", "实际轨迹 TF", CYAN),
            ("▲", "机器人位姿", ORANGE),
            ("◎", "目标点", YELLOW),
            ("■", "全局代价地图", GLOBAL_LEGEND),
            ("■", "局部代价地图", LOCAL_LEGEND),
            ("■", "地图空闲区", MAP_FREE_LEGEND),
            ("■", "占有/墙体", MAP_OCC_LEGEND),
        )
        for index, (symbol, caption, color) in enumerate(items):
            box = tk.Frame(legend, bg=PANEL)
            box.grid(row=index // 2, column=index % 2, sticky="w", padx=(0, 8), pady=2)
            tk.Label(box, text=symbol, font=self.f_small, bg=PANEL, fg=color).pack(side="left")
            tk.Label(box, text=caption, font=self.f_tiny, bg=PANEL, fg="#A6B4C7").pack(
                side="left", padx=(4, 0)
            )

        tk.Label(
            inner,
            text="滚轮 缩放  ·  拖动 平移  ·  F 自适应  ·  C 清轨迹  ·  Q 退出",
            font=self.f_tiny,
            bg=PANEL,
            fg=MUTED,
            anchor="w",
        ).pack(anchor="w", pady=(12, 0))

        # ----- footer -----
        bar = tk.Frame(self.root, bg="#060A10", height=27)
        bar.grid(row=2, column=0, sticky="ew")
        bar.grid_propagate(False)
        tk.Label(
            bar,
            text=(
                "手动航点模式 · 仅发送 Nav2 多航点目标 · 不使能底盘 · 不能让车辆立即停止，硬件急停优先"
                if self.allow_goals
                else "只读观察器 · 仅订阅话题与 TF · 不发布控制、目标或使能指令"
            ),
            font=self.f_tiny,
            bg="#060A10",
            fg="#6E8098",
        ).pack(side="left", padx=14)
        tk.Label(
            bar, textvariable=self._csv_var, font=self.f_tiny, bg="#060A10", fg="#8FA4BE"
        ).pack(side="right", padx=14)

    def _build_route_bar(self, parent):
        bar = tk.Frame(
            parent,
            bg=PANEL_2,
            highlightthickness=1,
            highlightbackground=LINE,
        )
        bar.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        bar.columnconfigure(0, weight=1)

        top = tk.Frame(bar, bg=PANEL_2)
        top.grid(row=0, column=0, sticky="ew", padx=12, pady=(8, 4))
        tk.Label(
            top,
            text="手动航点  /  MANUAL ROUTE",
            font=self.f_section,
            bg=PANEL_2,
            fg=ROUTE_COLOR,
        ).pack(side="left")
        if not self.allow_goals:
            chip_text, chip_bg, chip_fg = "只读", "#132131", MUTED
        elif self.demo:
            chip_text, chip_bg, chip_fg = "DEMO 写入预览", "#3A2A0A", ORANGE
        else:
            chip_text, chip_bg, chip_fg = "写入已开启", "#3A2A0A", AMBER
        tk.Label(
            top,
            text=chip_text,
            font=self.f_tiny,
            bg=chip_bg,
            fg=chip_fg,
            padx=8,
            pady=2,
        ).pack(side="left", padx=(10, 0))
        self.route_metrics_var = tk.StringVar(master=self.root, value="0 / 50 点 · 0.00 m")
        tk.Label(
            top,
            textvariable=self.route_metrics_var,
            font=self.f_small,
            bg=PANEL_2,
            fg="#B8C6D9",
        ).pack(side="right")

        actions = tk.Frame(bar, bg=PANEL_2)
        actions.grid(row=1, column=0, sticky="ew", padx=12, pady=(0, 5))
        self.undo_button = self._route_button(
            actions, "撤销上一步", self._undo_waypoint
        )
        self.undo_button.pack(side="left")
        self.clear_button = self._route_button(actions, "清空航点", self._clear_waypoints)
        self.clear_button.pack(side="left", padx=(6, 0))
        self.send_button = self._route_button(
            actions, "发送航点", self._send_waypoints, primary=True
        )
        self.send_button.pack(side="left", padx=(6, 0))
        self.cancel_button = self._route_button(
            actions, "取消任务", self._cancel_mission, danger=True
        )
        self.cancel_button.pack(side="left", padx=(6, 0))
        tk.Label(
            actions,
            text=(
                "左键点击加航点 · 拖动平移 · 滚轮缩放"
                if self.allow_goals
                else "只读模式：不选点、不发送"
            ),
            font=self.f_tiny,
            bg=PANEL_2,
            fg=MUTED,
        ).pack(side="right")

        self.route_state_var = tk.StringVar(
            master=self.root,
            value=(
                "写入已开启 · 等待地图与新鲜位姿"
                if self.allow_goals
                else "只读 · 加 --allow-goals 后可点击地图选点并发送"
            ),
        )
        self.route_state_label = tk.Label(
            bar,
            textvariable=self.route_state_var,
            font=self.f_small,
            bg=PANEL_2,
            fg=MUTED,
            anchor="w",
        )
        self.route_state_label.grid(
            row=2, column=0, sticky="ew", padx=12, pady=(0, 8)
        )
        self._update_route_buttons(False, False, False, False)

    def _route_button(
        self,
        parent,
        text,
        command,
        primary=False,
        danger=False,
        always_enabled=False,
    ):
        if danger:
            bg, active_bg, fg = "#4A2028", "#6A2C38", "#FFC1C9"
        elif primary:
            bg, active_bg, fg = "#17583D", "#247A54", "#B9FFD5"
        else:
            bg, active_bg, fg = "#17263A", "#243B57", TEXT
        return tk.Button(
            parent,
            text=text,
            command=command,
            font=self.f_button,
            bg=bg,
            fg=fg,
            activebackground=active_bg,
            activeforeground=fg,
            disabledforeground="#5D6B7E",
            relief="flat",
            bd=0,
            highlightthickness=0,
            padx=12,
            pady=5,
            cursor="hand2",
            state=tk.NORMAL if (always_enabled or self.allow_goals) else tk.DISABLED,
        )

    def _init_csv(self):
        if self.demo:
            self._csv_var.set("CSV：未启用（DEMO 合成数据，不能作为实车证据）")
            return
        if self.args.no_csv:
            self._csv_var.set("CSV：已关闭 (--no-csv)")
            return
        csv_dir = (
            Path(self.args.csv_dir).expanduser()
            if self.args.csv_dir
            else self._root_dir / "local" / "dashboard_logs"
        )
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = csv_dir / f"nav_{stamp}.csv"
        suffix = 1
        while path.exists():
            path = csv_dir / f"nav_{stamp}_{suffix}.csv"
            suffix += 1
        try:
            self._writer = TelemetryWriter(path)
            try:
                shown = str(path.relative_to(self._root_dir))
            except ValueError:
                shown = str(path)
            self._csv_var.set(f"● 记录中  {shown}")
        except Exception as exc:
            self._writer = None
            self._csv_var.set("CSV：写入不可用（见终端提示）")
            print(f"无法创建遥测 CSV {path}: {exc}", file=sys.stderr)

    def _bind_events(self):
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind_all("<KeyPress-q>", lambda _event: self.close())
        self.root.bind_all("<KeyPress-Q>", lambda _event: self.close())
        self.root.bind_all("<Escape>", lambda _event: self.close())
        self.root.bind_all("<KeyPress-f>", self._fit_now)
        self.root.bind_all("<KeyPress-F>", self._fit_now)
        self.root.bind_all("<KeyPress-c>", self._clear_trail)
        self.root.bind_all("<KeyPress-C>", self._clear_trail)
        self.root.bind_all("<Control-z>", self._undo_waypoint)
        self.root.bind_all("<Control-Z>", self._undo_waypoint)
        self.root.bind_all("<KeyPress-plus>", lambda _event: self._zoom_by(1.18))
        self.root.bind_all("<KeyPress-equal>", lambda _event: self._zoom_by(1.18))
        self.root.bind_all("<KeyPress-minus>", lambda _event: self._zoom_by(1 / 1.18))
        self.canvas.bind("<Configure>", self._on_configure)
        self.canvas.bind("<MouseWheel>", self._on_mousewheel)
        self.canvas.bind("<Button-4>", self._on_mousewheel)
        self.canvas.bind("<Button-5>", self._on_mousewheel)
        self.canvas.bind("<ButtonPress-1>", self._pan_start)
        self.canvas.bind("<B1-Motion>", self._pan_move)
        self.canvas.bind("<ButtonRelease-1>", self._pan_end)
        self.canvas.bind("<Button-3>", self._undo_waypoint)

    # ---- view control ------------------------------------------------------
    def _default_view(self):
        width, height = self._canvas_size
        width = max(width, 100)
        height = max(height, 100)
        return ViewTransform.fit_bounds(width, height, -6.0, -4.0, 6.0, 4.0)

    def _fit_view_for(self, snapshot: DashboardSnapshot) -> ViewTransform:
        width, height = self._canvas_size
        width = max(width, 100)
        height = max(height, 100)
        map_layer = snapshot.map
        if map_layer is not None:
            frame_tf = self.feed.transform_for(map_layer.frame_id)
            if frame_tf is not None:
                xmin, ymin, xmax, ymax = grid_world_bounds(map_layer, frame_tf)
                return ViewTransform.fit_bounds(width, height, xmin, ymin, xmax, ymax, padding=0.035)
        return ViewTransform.fit_bounds(width, height, -6.0, -4.0, 6.0, 4.0)

    def _on_configure(self, event):
        width, height = max(int(event.width), 1), max(int(event.height), 1)
        if (width, height) == self._canvas_size:
            return
        self._canvas_size = (width, height)
        if self._view is None or self._auto_fit:
            snapshot = self.state.snapshot()
            self._view = self._fit_view_for(snapshot)
            self._fitted_map_seq = snapshot.map.seq if snapshot.map else None
        else:
            self._view = self._view.with_size(width, height)
        self._dirty = True

    def _fit_now(self, _event=None):
        snapshot = self.state.snapshot()
        self._view = self._fit_view_for(snapshot)
        self._fitted_map_seq = snapshot.map.seq if snapshot.map else None
        self._auto_fit = True
        self._dirty = True

    def _zoom_by(self, factor):
        if self._view is None:
            return
        self._view = self._view.zoomed(factor)
        self._auto_fit = False
        self._dirty = True

    def _on_mousewheel(self, event):
        if getattr(event, "num", None) == 4:
            self._zoom_by(1.12)
        elif getattr(event, "num", None) == 5:
            self._zoom_by(1 / 1.12)
        elif getattr(event, "delta", 0) > 0:
            self._zoom_by(1.12)
        elif getattr(event, "delta", 0) < 0:
            self._zoom_by(1 / 1.12)

    def _pan_start(self, event):
        self._pan_anchor = (event.x, event.y)
        self._pan_origin = (event.x, event.y)
        self._pan_moved = False

    def _pan_move(self, event):
        if self._pan_anchor is None or self._pan_origin is None or self._view is None:
            return
        if not self._pan_moved:
            if math.hypot(
                event.x - self._pan_origin[0], event.y - self._pan_origin[1]
            ) < 5.0:
                return
            self._pan_moved = True
        dx = event.x - self._pan_anchor[0]
        dy = event.y - self._pan_anchor[1]
        self._pan_anchor = (event.x, event.y)
        if dx or dy:
            self._view = self._view.panned(dx, dy)
            self._auto_fit = False
            self._dirty = True

    def _pan_end(self, event):
        moved = self._pan_moved
        self._pan_anchor = None
        self._pan_origin = None
        self._pan_moved = False
        if not moved:
            self._on_map_click(event.x, event.y)

    def _clear_trail(self, _event=None):
        self.state.clear_trail()
        mission = self._mission_snapshot()
        if mission is None or not mission.busy:
            self._set_route_notice(
                "已清除行动轨迹（只清看板显示，不重置机器人定位）",
                CYAN,
                2.5,
            )

    # ---- optional manual waypoint editing ----------------------------------
    def _mission_snapshot(self):
        getter = getattr(self.feed, "mission_status", None)
        if getter is None:
            return None
        try:
            return getter()
        except Exception:
            return None

    def _set_route_notice(self, text, color=AMBER, duration=4.0):
        self._route_notice = (str(text), time.monotonic() + float(duration), color)

    def _route_frame(self, snapshot: DashboardSnapshot):
        layer = snapshot.map
        if layer is None:
            return None
        frame = (layer.frame_id or self.args.fixed_frame).strip().lstrip("/")
        return frame or None

    def _on_map_click(self, px, py):
        if not self.allow_goals:
            self._set_route_notice(
                "当前为只读模式；请用 --allow-goals 重新启动后再点击选点", AMBER, 4.5
            )
            return
        mission = self._mission_snapshot()
        if mission is not None and mission.busy:
            self._set_route_notice("航点任务执行中，路线已锁定；可点击“取消任务”", AMBER, 3.5)
            return
        snapshot = self.state.snapshot()
        if self._view is None or snapshot.map is None:
            self._set_route_notice("等待静态地图 /map 后再点击选点", AMBER, 3.5)
            return
        width, height = self._canvas_size
        if not (0 <= px < width and 0 <= py < height):
            return
        frame = self._route_frame(snapshot)
        if frame is None:
            self._set_route_notice("地图缺少坐标系，无法选点", RED, 4.0)
            return
        tf = self.feed.transform_for(frame)
        if tf is None:
            self._set_route_notice(f"等待 TF {self.args.fixed_frame}←{frame}", AMBER, 3.5)
            return
        fixed_x, fixed_y = self._view.pixel_to_world(px, py)
        xmin, ymin, xmax, ymax = grid_world_bounds(snapshot.map, tf)
        if not (xmin <= fixed_x <= xmax and ymin <= fixed_y <= ymax):
            self._set_route_notice("点击位置不在静态地图范围内，未添加航点", RED, 3.5)
            return
        tx, ty, yaw = tf
        dx, dy = fixed_x - tx, fixed_y - ty
        c, s = math.cos(yaw), math.sin(yaw)
        map_x = c * dx + s * dy
        map_y = -s * dx + c * dy
        ok, message = self._route.add(map_x, map_y)
        if ok:
            self._set_route_notice(
                f"{message}（{frame} {map_x:+.2f}, {map_y:+.2f} m）", ROUTE_COLOR, 3.5
            )
        else:
            self._set_route_notice(message, RED, 3.5)
        self._route_button_sig = None

    def _undo_waypoint(self, _event=None):
        mission = self._mission_snapshot()
        if mission is not None and mission.busy:
            self._set_route_notice("航点任务执行中，路线已锁定", AMBER, 3.0)
            return
        if not self.allow_goals:
            return
        if self._route.undo():
            self._set_route_notice(f"已撤销，剩余 {len(self._route.points)} 个航点", MUTED, 2.5)
        else:
            self._set_route_notice("没有可撤销的航点", MUTED, 2.0)
        self._route_button_sig = None

    def _clear_waypoints(self):
        mission = self._mission_snapshot()
        if mission is not None and mission.busy:
            self._set_route_notice("航点任务执行中，路线已锁定", AMBER, 3.0)
            return
        if not self.allow_goals:
            return
        count = len(self._route.points)
        if count == 0:
            self._set_route_notice("当前没有手动航点", MUTED, 2.0)
            return
        self._route.clear()
        self._set_route_notice(f"已清空 {count} 个手动航点", MUTED, 2.5)
        self._route_button_sig = None

    def _send_waypoints(self):
        if not self.allow_goals:
            self._set_route_notice("当前为只读模式，不能发送航点", AMBER, 4.0)
            return
        mission = self._mission_snapshot()
        if mission is not None and mission.busy:
            self._set_route_notice("已有航点任务正在执行，请等待结束或先取消", AMBER, 4.0)
            return
        snapshot = self.state.snapshot()
        if snapshot.map is None:
            self._set_route_notice("等待静态地图 /map 后再发送", AMBER, 4.0)
            return
        if not self._route.points:
            self._set_route_notice("请先在地图上左键点击添加至少一个航点", AMBER, 4.0)
            return
        pose = snapshot.pose
        if pose is None or snapshot.now_mono - pose.received_mono > 1.0:
            self._set_route_notice("当前位姿 TF 未就绪或已过期，暂不发送", AMBER, 4.0)
            return
        if not self.demo:
            status = snapshot.action_status
            age = (
                snapshot.now_mono - snapshot.action_status_mono
                if snapshot.action_status_mono is not None
                else None
            )
            if status in (1, 2, 3) and age is not None and age <= 15.0:
                self._set_route_notice(
                    "检测到 NavigateToPose 单目标正在执行；请等待结束或先在 RViz 取消", AMBER, 4.5
                )
                return
        available = False
        try:
            available = bool(self.feed.goals_available())
        except Exception:
            available = False
        if not available:
            action_name = getattr(self.args, "goal_action", "/navigate_to_pose")
            self._set_route_notice(
                f"Nav2 动作服务器 {action_name} 尚未就绪，航点未发送", RED, 4.5
            )
            return
        frame = self._route_frame(snapshot)
        if frame is None:
            self._set_route_notice("地图缺少坐标系，无法发送", RED, 4.0)
            return
        poses = self._route.execution_poses(
            fallback_yaw=pose.yaw,
            max_segment_length=DEFAULT_WAYPOINT_SPACING_M,
        )
        if len(poses) > MAX_ROUTE_WAYPOINTS:
            self._set_route_notice(
                f"按 {DEFAULT_WAYPOINT_SPACING_M:.1f} m 加密后需要 {len(poses)} 个目标，"
                f"超过上限 {MAX_ROUTE_WAYPOINTS}；请减少航点",
                RED,
                5.0,
            )
            return
        last = poses[-1]
        message = (
            f"将把 {len(self._route.points)} 个手动航点展开为 {len(poses)} 个目标"
            f"（坐标系 {frame}，相邻目标最多约 {DEFAULT_WAYPOINT_SPACING_M:.1f} m）。\n"
            f"路线折线长度约 {self._route.length:.2f} m；终点 "
            f"({last.x:+.2f}, {last.y:+.2f})，终点朝向保持当前 "
            f"{math.degrees(pose.yaw):.1f}°。\n\n"
            "执行方式：每次只发送一个 NavigateToPose，确认到达后才发送下一个；\n"
            "任一点失败、中止或取消都会停止后续发送，不会自动重试或盲退。\n"
            "确认底盘已使能、场地清空且硬件急停可用。\n"
            "确认后车辆会立即按 Nav2 规划行驶；本看板不会使能底盘，"
            "也不能让车辆立即停止。"
        )
        if not messagebox.askokcancel(
            "发送航点路线？",
            message,
            icon="warning",
            parent=self.root,
            default=messagebox.CANCEL,
        ):
            self._set_route_notice("已取消发送，手动航点保留", AMBER, 3.0)
            return
        try:
            ok, result = self.feed.send_route(poses, frame)
        except Exception as exc:
            ok, result = False, f"发送异常: {exc}"
        if not ok:
            self._set_route_notice(result, RED, 5.0)
        else:
            self._route_notice = ("", 0.0, MUTED)
        self._route_button_sig = None

    def _cancel_mission(self):
        if not self.allow_goals:
            self._set_route_notice("当前为只读模式", AMBER, 3.0)
            return
        mission = self._mission_snapshot()
        if mission is None or not mission.busy:
            self._set_route_notice("当前没有正在处理的航点任务", MUTED, 2.5)
            return
        try:
            ok, result = self.feed.cancel_route()
        except Exception as exc:
            ok, result = False, f"取消请求异常: {exc}"
        if not ok:
            self._set_route_notice(result, RED, 4.5)
        else:
            self._route_notice = ("", 0.0, MUTED)
        self._route_button_sig = None

    def _update_route_buttons(self, can_edit, can_send, can_cancel, _initial=False):
        states = (
            (self.undo_button, can_edit and bool(self._route.points), "撤销上一步"),
            (self.clear_button, can_edit and bool(self._route.points), "清空航点"),
            (
                self.send_button,
                can_send and bool(self._route.points),
                f"发送 {len(self._route.points)} 个航点"
                if self._route.points
                else "发送航点",
            ),
            (self.cancel_button, can_cancel, "取消任务"),
        )
        for button, enabled, text in states:
            if button.cget("text") != text:
                button.config(text=text)
            state = tk.NORMAL if enabled else tk.DISABLED
            if button.cget("state") != state:
                button.config(state=state)

    def _refresh_route_bar(self, snapshot: DashboardSnapshot, now: float):
        mission = self._mission_snapshot()
        busy = bool(mission is not None and mission.busy)
        goals_ok = False
        if self.allow_goals:
            try:
                goals_ok = bool(self.feed.goals_available())
            except Exception:
                goals_ok = False
        pose = snapshot.pose
        pose_fresh = pose is not None and snapshot.now_mono - pose.received_mono <= 1.0
        external_active = False
        if self.allow_goals and not self.demo:
            age = (
                snapshot.now_mono - snapshot.action_status_mono
                if snapshot.action_status_mono is not None
                else None
            )
            external_active = (
                snapshot.action_status in (1, 2, 3) and age is not None and age <= 15.0
            )
        can_edit = (
            self.allow_goals and not busy and snapshot.map is not None
        )
        can_send = (
            can_edit
            and bool(self._route.points)
            and goals_ok
            and pose_fresh
            and not external_active
        )
        can_cancel = self.allow_goals and busy
        signature = (
            can_edit,
            can_send,
            can_cancel,
            len(self._route.points),
            self.allow_goals,
            goals_ok,
            pose_fresh,
            external_active,
            busy,
            mission.phase if mission is not None else "",
        )
        if signature != self._route_button_sig:
            self._route_button_sig = signature
            self._update_route_buttons(can_edit, can_send, can_cancel)
        metrics = f"{len(self._route.points)} / {self._route.max_points} 点 · {self._route.length:.2f} m"
        self._set_var(self.route_metrics_var, metrics)

        notice_text, notice_until, notice_color = self._route_notice
        if notice_text and now < notice_until:
            text, color = notice_text, notice_color
        elif not self.allow_goals:
            text = "只读 · 加 --allow-goals 后可点击地图选点并发送"
            color = MUTED
        elif busy and mission is not None:
            text = mission.message or "航点任务处理中…"
            color = CYAN if mission.phase == "active" else AMBER
        elif external_active:
            text = "检测到 NavigateToPose 单目标正在执行；多航点发送已锁定"
            color = AMBER
        elif not goals_ok:
            action_name = getattr(self.args, "goal_action", "/navigate_to_pose")
            text = f"动作服务器 {action_name} 未就绪；可先选点，暂不能发送"
            color = AMBER
        elif not pose_fresh:
            text = "等待新鲜位姿 TF；可先选点，暂不能发送"
            color = AMBER
        elif not self._route.points:
            if self.demo:
                text = "DEMO 航点控制预览（未连接 ROS）· 左键点击地图添加航点"
            else:
                text = "写入已开启 · 左键点击地图添加航点；拖动仍为平移"
            color = ROUTE_COLOR
        else:
            text = (
                f"已选 {len(self._route.points)} 个航点 · 点击“发送”并确认后由 Nav2 规划执行"
            )
            color = TEXT
        if self._route_text_sig != (text, color):
            self._route_text_sig = (text, color)
            self._set_var(self.route_state_var, text)
            self.route_state_label.config(fg=color)

    # ---- drawing -----------------------------------------------------------
    def _rebuild_scene(self, snapshot: DashboardSnapshot):
        if self._view is None or self._canvas_size[0] < 2 or self._canvas_size[1] < 2:
            return
        transforms = {}
        for layer in (snapshot.map, snapshot.global_costmap, snapshot.local_costmap):
            if layer is not None and layer.frame_id not in transforms:
                transforms[layer.frame_id] = self.feed.transform_for(layer.frame_id)
        rgb = self._renderer.render(
            snapshot.map,
            snapshot.global_costmap,
            snapshot.local_costmap,
            self._view,
            transforms,
        )
        png = rgb_to_png(rgb)
        photo = tk.PhotoImage(data=base64.b64encode(png).decode("ascii"))
        if self._image_item is None:
            self._image_item = self.canvas.create_image(
                0, 0, anchor="nw", image=photo, tags=("scene",)
            )
        else:
            self.canvas.itemconfigure(self._image_item, image=photo)
        self._photo = photo

    @staticmethod
    def _decimate(points, limit=1600):
        if len(points) <= limit:
            return points
        stride = int(math.ceil(len(points) / float(limit)))
        sampled = list(points[::stride])
        if sampled[-1] != points[-1]:
            sampled.append(points[-1])
        return tuple(sampled)

    def _draw_overlay(self, snapshot: DashboardSnapshot):
        canvas = self.canvas
        canvas.delete("dyn")
        view = self._view
        if view is None:
            return
        width, height = self._canvas_size
        if width < 2 or height < 2:
            return

        if snapshot.map is None and snapshot.pose is None and not snapshot.plan.points:
            canvas.create_text(
                width / 2,
                height / 2,
                text="等待实时数据…\n请确认 pb_real_nav 已启动，且与本程序 ROS_DOMAIN_ID 一致",
                fill="#8FA1B8",
                font=self.f_note,
                justify="center",
                tags=("dyn",),
            )
            return

        # Actual TF trajectory: wide cyan with a dark halo for contrast on the
        # light occupancy map.  The planned path is the thinner green line on top.
        trail = self._decimate(snapshot.trail)
        if len(trail) >= 2:
            flat = []
            for x, y in trail:
                px, py = view.world_to_pixel(x, y)
                flat.extend((px, py))
            canvas.create_line(
                *flat, fill="#062C3F", width=7, capstyle="round", joinstyle="round", tags=("dyn",)
            )
            canvas.create_line(
                *flat, fill=CYAN, width=4, capstyle="round", joinstyle="round", tags=("dyn",)
            )

        plan = snapshot.plan
        if len(plan.points) >= 2:
            flat = []
            for x, y in plan.points:
                px, py = view.world_to_pixel(x, y)
                flat.extend((px, py))
            canvas.create_line(
                *flat, fill=GREEN, width=2.4, capstyle="round", joinstyle="round", tags=("dyn",)
            )

        if plan.points:
            gx, gy = plan.points[-1]
            px, py = view.world_to_pixel(gx, gy)
            canvas.create_oval(
                px - 10, py - 10, px + 10, py + 10, outline="#12200F", width=5, tags=("dyn",)
            )
            canvas.create_oval(
                px - 9, py - 9, px + 9, py + 9, outline=YELLOW, width=2.5, tags=("dyn",)
            )
            canvas.create_line(px - 14, py, px + 14, py, fill="#17260F", width=4, tags=("dyn",))
            canvas.create_line(px, py - 14, px, py + 14, fill="#17260F", width=4, tags=("dyn",))
            canvas.create_line(px - 13, py, px + 13, py, fill=YELLOW, width=1.5, tags=("dyn",))
            canvas.create_line(px, py - 13, px, py + 13, fill=YELLOW, width=1.5, tags=("dyn",))

        manual_points = self._route.points
        if manual_points:
            manual_poses = self._route.poses(
                fallback_yaw=snapshot.pose.yaw if snapshot.pose is not None else 0.0
            )
            if len(manual_poses) >= 2:
                flat = []
                for waypoint in manual_poses:
                    px, py = view.world_to_pixel(waypoint.x, waypoint.y)
                    flat.extend((px, py))
                canvas.create_line(
                    *flat,
                    fill=ROUTE_DARK,
                    width=6,
                    dash=(7, 5),
                    capstyle="round",
                    tags=("dyn",),
                )
                canvas.create_line(
                    *flat,
                    fill=ROUTE_COLOR,
                    width=2.2,
                    dash=(7, 5),
                    capstyle="round",
                    tags=("dyn",),
                )
            for index, waypoint in enumerate(manual_poses, start=1):
                px, py = view.world_to_pixel(waypoint.x, waypoint.y)
                radius = 11.0
                canvas.create_oval(
                    px - radius,
                    py - radius,
                    px + radius,
                    py + radius,
                    fill="#2B1228",
                    outline=ROUTE_COLOR,
                    width=2.2,
                    tags=("dyn",),
                )
                canvas.create_text(
                    px,
                    py,
                    text=str(index),
                    fill="#FFF2FB",
                    font=self.f_date,
                    tags=("dyn",),
                )
                ux = math.cos(waypoint.yaw)
                uy = -math.sin(waypoint.yaw)
                canvas.create_line(
                    px + ux * (radius + 1),
                    py + uy * (radius + 1),
                    px + ux * (radius + 11),
                    py + uy * (radius + 11),
                    fill=ROUTE_COLOR,
                    width=2.2,
                    arrow="last",
                    arrowshape=(7, 9, 3),
                    tags=("dyn",),
                )

        pose = snapshot.pose
        if pose is not None:
            fresh = snapshot.now_mono - pose.received_mono <= 1.0
            fill = ORANGE if fresh else "#8C6424"
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            # Body footprint about 0.56 m long, 0.48 m wide, scaled with the view.
            corners = (
                (pose.x + c * 0.34, pose.y + s * 0.34),
                (pose.x - c * 0.22 - s * 0.24, pose.y - s * 0.22 + c * 0.24),
                (pose.x - c * 0.10, pose.y - s * 0.10),
                (pose.x - c * 0.22 + s * 0.24, pose.y - s * 0.22 - c * 0.24),
            )
            flat = []
            for x, y in corners:
                px, py = view.world_to_pixel(x, y)
                flat.extend((px, py))
            canvas.create_polygon(
                *flat,
                fill=fill,
                outline="#FFF3D6" if fresh else "#B9A27E",
                width=2,
                tags=("dyn",),
            )

        # Scale bar, bottom-left.
        ppm = view.pixels_per_m
        choice = 1.0
        for candidate in (0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0):
            choice = candidate
            if candidate * ppm >= 90:
                break
        bar_px = choice * ppm
        x0, y0 = 26.0, height - 26.0
        x1 = x0 + bar_px
        canvas.create_rectangle(
            x0 - 12, y0 - 36, x1 + 12, y0 + 12, fill="#0A111B", outline="#26364B", tags=("dyn",)
        )
        canvas.create_line(x0, y0, x1, y0, fill="#E9EFF8", width=2, tags=("dyn",))
        canvas.create_line(x0, y0 - 6, x0, y0 + 6, fill="#E9EFF8", width=2, tags=("dyn",))
        canvas.create_line(x1, y0 - 6, x1, y0 + 6, fill="#E9EFF8", width=2, tags=("dyn",))
        canvas.create_text(
            (x0 + x1) / 2,
            y0 - 17,
            text=f"{choice:g} m",
            fill="#E9EFF8",
            font=self.f_date,
            tags=("dyn",),
        )

    # ---- HUD / telemetry ---------------------------------------------------
    @staticmethod
    def _set_var(var: tk.StringVar, text: str):
        if var.get() != text:
            var.set(text)

    def _set_badge(self, text, bg, fg):
        key = (text, bg, fg)
        if key != self._badge_state:
            self._badge_state = key
            self.badge.config(text=text, bg=bg, fg=fg)

    def _set_state_color(self, color):
        if color != self._state_color:
            self._state_color = color
            self.state_label.config(fg=color)

    def _set_layer(self, key, text, color, value_color=TEXT):
        var = self.layer_vars[key]
        if var.get() != text:
            var.set(text)
        dot, value = self.layer_widgets[key]
        if value.cget("fg") != value_color:
            value.config(fg=value_color)
        if dot.cget("fg") != color:
            dot.config(fg=color)

    def _refresh_hud(self, snapshot: DashboardSnapshot, now: float):
        now_dt = datetime.now().astimezone()
        self._set_var(self.clock_var, now_dt.strftime("%H:%M:%S"))
        self._set_var(self.date_var, now_dt.strftime("%Y-%m-%d"))

        pose = snapshot.pose
        pose_age = now - pose.received_mono if pose is not None else None
        pose_fresh = pose_age is not None and pose_age <= 1.0

        if self.demo:
            self._set_badge(
                "● DEMO 航点控制 · 非实车"
                if self.allow_goals
                else "● DEMO 合成预览 · 非实车",
                "#3A2A0A",
                ORANGE,
            )
        elif pose_fresh and snapshot.map is not None:
            self._set_badge("● LIVE 实时数据", "#0D2B20", GREEN)
        elif pose_fresh:
            self._set_badge("● LIVE · 等待 /map", "#2B2310", AMBER)
        else:
            self._set_badge("● 等待实时数据", "#26191C", "#FF9B9B")

        status = snapshot.action_status
        status_age = (
            now - snapshot.action_status_mono if snapshot.action_status_mono is not None else None
        )
        if status is not None and status_age is not None and status_age <= 15.0:
            self._set_var(self.state_var, NAV_STATUS_ZH.get(status, f"状态 {status}"))
            colors = {1: CYAN, 2: GREEN, 3: AMBER, 4: YELLOW, 6: RED}
            self._set_state_color(colors.get(status, MUTED))
        elif status is None:
            self._set_var(self.state_var, "等待动作状态")
            self._set_state_color(MUTED)
        else:
            self._set_var(self.state_var, "空闲 / 无活动目标")
            self._set_state_color(MUTED)
        if self.demo:
            self._set_var(self.state_note_var, "合成预览数据 · 不能作为实车运行证据")
            if self.state_note.cget("fg") != "#B99360":
                self.state_note.config(fg="#B99360")
        else:
            self._set_var(
                self.state_note_var,
                f"路径更新 {snapshot.plan_count} 次 · 实际轨迹 {len(snapshot.trail)} 点",
            )
            if self.state_note.cget("fg") != MUTED:
                self.state_note.config(fg=MUTED)

        if pose_fresh:
            self._set_var(self.hud_vars["x"], f"{pose.x:+.3f}")
            self._set_var(self.hud_vars["y"], f"{pose.y:+.3f}")
            self._set_var(self.hud_vars["yaw"], f"{math.degrees(pose.yaw):+.1f}")
            self._set_var(self.hud_vars["speed"], f"{pose.speed:.2f} m/s")
            self._set_var(self.hud_vars["omega"], f"{math.degrees(pose.omega):+.1f} °/s")
            for key in ("x", "y", "yaw", "speed", "omega"):
                if self.hud_labels[key].cget("fg") != TEXT:
                    self.hud_labels[key].config(fg=TEXT)
        else:
            for key in ("x", "y", "yaw", "speed", "omega"):
                self._set_var(self.hud_vars[key], "—")
                if self.hud_labels[key].cget("fg") != "#67778D":
                    self.hud_labels[key].config(fg="#67778D")

        plan = snapshot.plan
        goal = plan.points[-1] if plan.points else None
        if goal is not None:
            self._set_var(self.hud_vars["goal_xy"], f"({goal[0]:+.2f}, {goal[1]:+.2f}) m")
        else:
            self._set_var(self.hud_vars["goal_xy"], "—")
        if pose_fresh and goal is not None:
            dist = math.hypot(pose.x - goal[0], pose.y - goal[1])
            self._set_var(self.hud_vars["distance"], f"{dist:.2f} m")
        else:
            self._set_var(self.hud_vars["distance"], "—")
        if plan.points:
            self._set_var(self.hud_vars["plan_length"], f"{plan.length:.2f} m")
            self._set_var(self.hud_vars["plan_points"], str(len(plan.points)))
            self._set_var(self.hud_vars["plan_updates"], str(snapshot.plan_count))
        else:
            for key in ("plan_length", "plan_points", "plan_updates"):
                self._set_var(self.hud_vars[key], "—")

        # Layer freshness dots.
        map_layer = snapshot.map
        if map_layer is not None:
            self._set_layer("map", f"已加载 {map_layer.width}×{map_layer.height}", GREEN)
        else:
            self._set_layer("map", "等待 /map", "#4A5668", MUTED)
        for key, layer, fresh_limit in (
            ("global", snapshot.global_costmap, 3.0),
            ("local", snapshot.local_costmap, 1.5),
        ):
            if layer is None:
                self._set_layer(key, "等待", "#4A5668", MUTED)
            else:
                age = now - layer.received_mono
                color = GREEN if age <= fresh_limit else AMBER
                self._set_layer(key, f"{age:.1f} s 前", color)
        if pose is not None:
            age = now - pose.received_mono
            color = GREEN if age <= 0.6 else (AMBER if age <= 2.0 else RED)
            self._set_layer("tf", f"{age:.2f} s 前", color)
        else:
            self._set_layer("tf", "等待 TF", "#4A5668", MUTED)
        if plan.points:
            age = now - plan.received_mono
            color = GREEN if age <= 10.0 else "#8A9AAE"
            self._set_layer("plan", f"{age:.1f} s 前 · {len(plan.points)} 点", color)
        else:
            self._set_layer("plan", "等待 /plan", "#4A5668", MUTED)

    def _maybe_write_csv(self, snapshot: DashboardSnapshot, now: float):
        if self._writer is None or now - self._last_csv < 0.1:
            return
        self._last_csv = now
        pose = snapshot.pose
        if pose is None or now - pose.received_mono > 1.0:
            return
        try:
            self._writer.write(snapshot, datetime.now().astimezone())
        except Exception as exc:
            print(f"遥测 CSV 写入失败: {exc}", file=sys.stderr)
            try:
                self._writer.close()
            except Exception:
                pass
            self._writer = None
            self._csv_var.set("CSV：写入失败，已停止记录")

    # ---- main loop ---------------------------------------------------------
    def _report_error(self, exc: Exception, now: float):
        text = repr(exc)
        last_text, last_time = self._last_error
        if text != last_text or now - last_time >= 2.0:
            traceback.print_exc()
            self._last_error = (text, now)

    def _tick(self):
        if self._closed:
            return
        now = time.monotonic()
        try:
            snapshot = self.state.snapshot()
            self._last_snapshot = snapshot
            self._refresh_hud(snapshot, now)
            self._refresh_route_bar(snapshot, now)
            self._maybe_write_csv(snapshot, now)
            if self._view is None:
                self._view = self._fit_view_for(snapshot)
                self._fitted_map_seq = snapshot.map.seq if snapshot.map else None
                self._dirty = True
            if self._auto_fit and snapshot.map is not None and snapshot.map.seq != self._fitted_map_seq:
                self._view = self._fit_view_for(snapshot)
                self._fitted_map_seq = snapshot.map.seq
                self._dirty = True
            sig = tuple(
                layer.seq if layer is not None else None
                for layer in (snapshot.map, snapshot.global_costmap, snapshot.local_costmap)
            )
            if sig != self._layer_sig:
                self._layer_sig = sig
                self._dirty = True
            if self._dirty and now - self._last_rebuild >= self.REBUILD_MIN_INTERVAL:
                self._rebuild_scene(snapshot)
                self._dirty = False
                self._last_rebuild = now
            self._draw_overlay(snapshot)
        except Exception as exc:
            self._report_error(exc, now)
        finally:
            if not self._closed:
                self.root.after(self.TICK_MS, self._tick)

    def run(self, auto_close_seconds: float = 0.0):
        self.feed.start()
        if auto_close_seconds > 0:
            self.root.after(max(1, int(auto_close_seconds * 1000)), self.close)
        self.root.after(self.TICK_MS, self._tick)
        try:
            self.root.mainloop()
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            self.feed.stop()
        except Exception:
            pass
        if self._writer is not None:
            try:
                self._writer.close()
            except Exception:
                pass
            self._writer = None
        try:
            self.root.quit()
        except Exception:
            pass
        try:
            self.root.destroy()
        except Exception:
            pass


def _make_feed(state: DashboardState, args):
    if args.demo:
        from nav_dashboard_demo import DemoFeed

        return DemoFeed(state, allow_goals=bool(getattr(args, "allow_goals", False)))
    try:
        from nav_dashboard_ros import RosFeed
    except Exception as exc:
        raise SystemExit(
            "无法导入 ROS 2 Python 模块（rclpy / tf2_ros / action_msgs）。\n"
            "请在已烧录导航环境的小电脑上，通过 "
            "`bash scripts/nav_dashboard.sh` 启动；详情: %s" % exc
        ) from exc
    try:
        return RosFeed(state, args)
    except Exception as exc:
        raise SystemExit(
            "无法初始化 ROS 2 看板节点: %s\n"
            "请确认已 source /opt/ros/humble/setup.bash 且 ROS_DOMAIN_ID 与导航一致。" % exc
        ) from exc


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        sys.stderr.write(
            "无法打开图形界面（%s）。请在机器人 Ubuntu 桌面会话中运行，"
            "不要在没有 DISPLAY 的纯 SSH 会话里启动。\n" % exc
        )
        return 2
    state = DashboardState()
    try:
        feed = _make_feed(state, args)
    except SystemExit as exc:
        print(str(exc), file=sys.stderr)
        try:
            root.destroy()
        except Exception:
            pass
        return 2
    try:
        app = DashboardApp(root, state, feed, args)
    except Exception:
        feed.stop()
        try:
            root.destroy()
        except Exception:
            pass
        raise
    app.run(auto_close_seconds=args.demo_seconds if args.demo else 0.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
