#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import base64
import math
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

from .sdk import DEFAULT_CURRENT_MA, GripperSDK, MAX_SAFE_CURRENT_MA
from .vision import StereoVision, default_calibration_path, list_camera_devices, split_stereo_frame


BG = "#07111f"
SIDEBAR = "#0a1628"
PANEL = "#0e1b2e"
PANEL_2 = "#10243a"
BORDER = "#1d3955"
TEXT = "#edf6ff"
MUTED = "#8ea4ba"
CYAN = "#25d8ff"
BLUE = "#2b7cff"
GREEN = "#34d399"
ORANGE = "#fb923c"
RED = "#ef4444"
INPUT = "#091827"
DEFAULT_CALIBRATION_LABEL = "默认内置标定文件"


def rounded_rect(canvas: tk.Canvas, x1: int, y1: int, x2: int, y2: int, radius: int, **kwargs) -> int:
    points = [
        x1 + radius,
        y1,
        x2 - radius,
        y1,
        x2,
        y1,
        x2,
        y1 + radius,
        x2,
        y2 - radius,
        x2,
        y2,
        x2 - radius,
        y2,
        x1 + radius,
        y2,
        x1,
        y2,
        x1,
        y2 - radius,
        x1,
        y1 + radius,
        x1,
        y1,
    ]
    return canvas.create_polygon(points, smooth=True, **kwargs)


class RoundedPanel(tk.Canvas):
    def __init__(
        self,
        parent,
        *,
        title: str | None = None,
        bg: str = PANEL,
        border: str = BORDER,
        radius: int = 20,
        padding: int = 18,
        **kwargs,
    ) -> None:
        super().__init__(parent, bg=parent.cget("bg"), highlightthickness=0, bd=0, **kwargs)
        self.title = title
        self.panel_bg = bg
        self.border = border
        self.radius = radius
        self.padding = padding
        self.title_height = 34 if title else 0
        self.body = tk.Frame(self, bg=bg)
        self._window = self.create_window(padding, padding + self.title_height, anchor="nw", window=self.body)
        self.bind("<Configure>", self._redraw)

    def _redraw(self, _event=None) -> None:
        self.delete("panel")
        w = max(2, self.winfo_width())
        h = max(2, self.winfo_height())
        rounded_rect(self, 1, 1, w - 2, h - 2, self.radius, fill=self.panel_bg, outline=self.border, width=1, tags="panel")
        if self.title:
            self.create_text(
                self.padding,
                self.padding + 2,
                text=self.title,
                fill=TEXT,
                anchor="nw",
                font=("Microsoft YaHei UI", 12, "bold"),
                tags="panel",
            )
            self.create_line(
                self.padding,
                self.padding + 27,
                w - self.padding,
                self.padding + 27,
                fill="#17334f",
                tags="panel",
            )
        self.tag_lower("panel")
        self.coords(self._window, self.padding, self.padding + self.title_height)
        self.itemconfigure(
            self._window,
            width=max(1, w - self.padding * 2),
            height=max(1, h - self.padding * 2 - self.title_height),
        )


class GlowButton(tk.Canvas):
    def __init__(
        self,
        parent,
        text: str,
        command,
        *,
        accent: str = BLUE,
        width: int = 128,
        height: int = 40,
        bg: str = PANEL,
    ) -> None:
        super().__init__(parent, width=width, height=height, bg=bg, highlightthickness=0, bd=0, cursor="hand2")
        self.text = text
        self.command = command
        self.accent = accent
        self.bg_color = bg
        self.hover = False
        self.bind("<Enter>", self._enter)
        self.bind("<Leave>", self._leave)
        self.bind("<Button-1>", self._click)
        self.bind("<Configure>", lambda _event: self._draw())
        self._draw()

    def _draw(self) -> None:
        self.delete("all")
        fill = self.accent if self.hover else "#112b46"
        outline = self.accent
        fg = "#06101b" if self.hover else TEXT
        rounded_rect(self, 1, 1, int(self["width"]) - 2, int(self["height"]) - 2, 14, fill=fill, outline=outline, width=1)
        if not self.hover:
            self.create_line(18, int(self["height"]) - 5, int(self["width"]) - 18, int(self["height"]) - 5, fill=self.accent, width=1)
        self.create_text(
            int(self["width"]) // 2,
            int(self["height"]) // 2,
            text=self.text,
            fill=fg,
            font=("Microsoft YaHei UI", 10, "bold"),
        )

    def _enter(self, _event) -> None:
        self.hover = True
        self._draw()

    def _leave(self, _event) -> None:
        self.hover = False
        self._draw()

    def _click(self, _event) -> None:
        self.command()


class GripperControlUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Mark Gripper Vision Control")
        self.root.geometry("1220x780")
        self.root.minsize(1080, 680)
        self.root.resizable(True, True)
        self.root.configure(bg=BG)

        self.sdk: GripperSDK | None = None
        self._busy = False
        self._active_page = "gripper"

        self.port_var = tk.StringVar(value="COM31")
        self.baud_var = tk.StringVar(value="115200")
        self.current_var = tk.IntVar(value=DEFAULT_CURRENT_MA)
        self.current_input_var = tk.StringVar(value=str(DEFAULT_CURRENT_MA))
        self.status_var = tk.StringVar(value="未连接")

        self.voltage_var = tk.StringVar(value="-- V")
        self.current_a_var = tk.StringVar(value="-- A")
        self.temperature_var = tk.StringVar(value="-- C")

        self.camera_id_var = tk.StringVar(value="1")
        self.camera_width_var = tk.StringVar(value="1280")
        self.camera_height_var = tk.StringVar(value="480")
        self.calibration_path_var = tk.StringVar(value=DEFAULT_CALIBRATION_LABEL)
        self.depth_enabled_var = tk.BooleanVar(value=True)
        self.vision_status_var = tk.StringVar(value="视觉未启动")
        self.camera_info_var = tk.StringVar(value="相机信息：--")
        self.depth_point_var = tk.StringVar(value="启动双目视觉后，点击左目画面获取局部深度")

        self._camera = None
        self._camera_running = False
        self._camera_thread: threading.Thread | None = None
        self._vision: StereoVision | None = None
        self._latest_left = None
        self._latest_right = None
        self._latest_disparity = None
        self._latest_depth = None
        self._photo_refs: dict[str, tk.PhotoImage] = {}

        self._configure_ttk()
        self._build_layout()
        self._update_telemetry_loop()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _configure_ttk(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(".", font=("Microsoft YaHei UI", 10), background=PANEL, foreground=TEXT)
        style.configure("Tech.Horizontal.TScale", background=PANEL, troughcolor="#071a2d", bordercolor=BORDER, lightcolor=CYAN, darkcolor=CYAN)
        style.configure("Tech.TCheckbutton", background=PANEL, foreground=TEXT, focuscolor=PANEL)
        style.map("Tech.TCheckbutton", background=[("active", PANEL)], foreground=[("active", TEXT)])

    def _build_layout(self) -> None:
        shell = tk.Frame(self.root, bg=BG)
        shell.pack(fill=tk.BOTH, expand=True, padx=16, pady=16)
        shell.columnconfigure(1, weight=1)
        shell.rowconfigure(0, weight=1)

        self.sidebar = tk.Frame(shell, bg=SIDEBAR, width=230)
        self.sidebar.grid(row=0, column=0, sticky="nsw", padx=(0, 14))
        self.sidebar.grid_propagate(False)

        self.main = tk.Frame(shell, bg=BG)
        self.main.grid(row=0, column=1, sticky="nsew")
        self.main.columnconfigure(0, weight=1)
        self.main.rowconfigure(1, weight=1)

        self._build_sidebar()
        self._build_header()
        self.page_container = tk.Frame(self.main, bg=BG)
        self.page_container.grid(row=1, column=0, sticky="nsew")
        self.page_container.columnconfigure(0, weight=1)
        self.page_container.rowconfigure(0, weight=1)

        self.gripper_page = tk.Frame(self.page_container, bg=BG)
        self.vision_page = tk.Frame(self.page_container, bg=BG)
        for page in (self.gripper_page, self.vision_page):
            page.grid(row=0, column=0, sticky="nsew")

        self._build_gripper_page(self.gripper_page)
        self._build_vision_page(self.vision_page)
        self._show_page("gripper")

    def _build_sidebar(self) -> None:
        logo = tk.Canvas(self.sidebar, width=176, height=84, bg=SIDEBAR, highlightthickness=0)
        logo.pack(anchor="w", padx=22, pady=(24, 18))
        rounded_rect(logo, 0, 4, 58, 62, 18, fill="#102d4a", outline=CYAN, width=1)
        logo.create_text(29, 32, text="M", fill=CYAN, font=("Segoe UI", 24, "bold"))
        logo.create_text(74, 18, text="MARK", fill=TEXT, anchor="w", font=("Segoe UI", 12, "bold"))
        logo.create_text(74, 42, text="GRIPPER VISION", fill=MUTED, anchor="w", font=("Segoe UI", 8, "bold"))

        self.nav_buttons: dict[str, tk.Label] = {}
        self._nav_item("gripper", "夹爪控制")
        self._nav_item("vision", "双目视觉")

        tk.Frame(self.sidebar, bg="#10223a", height=1).pack(fill=tk.X, padx=18, pady=18)
        self.sidebar_status = tk.Label(
            self.sidebar,
            text="SYSTEM READY",
            bg=SIDEBAR,
            fg=GREEN,
            font=("Segoe UI", 9, "bold"),
        )
        self.sidebar_status.pack(anchor="w", padx=24)
        tk.Label(
            self.sidebar,
            text="COM + Stereo Depth\nStandalone Toolkit",
            bg=SIDEBAR,
            fg=MUTED,
            justify=tk.LEFT,
            font=("Segoe UI", 9),
        ).pack(anchor="w", padx=24, pady=(8, 0))

    def _nav_item(self, page: str, text: str) -> None:
        label = tk.Label(
            self.sidebar,
            text=text,
            bg=SIDEBAR,
            fg=MUTED,
            anchor="w",
            padx=18,
            pady=12,
            font=("Microsoft YaHei UI", 11, "bold"),
            cursor="hand2",
        )
        label.pack(fill=tk.X, padx=14, pady=4)
        label.bind("<Button-1>", lambda _event, name=page: self._show_page(name))
        self.nav_buttons[page] = label

    def _build_header(self) -> None:
        header = tk.Frame(self.main, bg=BG)
        header.grid(row=0, column=0, sticky="ew", pady=(0, 14))
        header.columnconfigure(0, weight=1)

        tk.Label(
            header,
            text="Mark 夹爪视觉联调台",
            bg=BG,
            fg=TEXT,
            font=("Microsoft YaHei UI", 21, "bold"),
        ).grid(row=0, column=0, sticky="w")
        tk.Label(
            header,
            text="夹爪力控、串口遥测、双目深度和端执行器视觉调试",
            bg=BG,
            fg=MUTED,
            font=("Microsoft YaHei UI", 10),
        ).grid(row=1, column=0, sticky="w", pady=(5, 0))

        self.header_badge = tk.Label(
            header,
            text="ONLINE PANEL",
            bg="#0c2439",
            fg=CYAN,
            padx=14,
            pady=7,
            font=("Segoe UI", 9, "bold"),
        )
        self.header_badge.grid(row=0, column=1, rowspan=2, sticky="e")

    def _show_page(self, page: str) -> None:
        self._active_page = page
        if page == "gripper":
            self.gripper_page.tkraise()
        else:
            self.vision_page.tkraise()
        for name, label in self.nav_buttons.items():
            active = name == page
            label.configure(bg="#112b46" if active else SIDEBAR, fg=CYAN if active else MUTED)

    def _build_gripper_page(self, parent: tk.Frame) -> None:
        parent.columnconfigure(0, weight=1)
        parent.columnconfigure(1, weight=1)
        parent.rowconfigure(1, weight=1)

        conn = RoundedPanel(parent, title="连接参数", height=180)
        conn.grid(row=0, column=0, sticky="nsew", padx=(0, 8), pady=(0, 14))
        conn.body.columnconfigure(1, weight=1)
        conn.body.columnconfigure(3, weight=1)
        self._field(conn.body, 0, 0, "串口", self.port_var)
        self._field(conn.body, 0, 2, "波特率", self.baud_var)
        self._button_row(
            conn.body,
            1,
            [
                ("连接", self.connect, BLUE),
                ("断开", self.disconnect, "#3a5570"),
            ],
        )
        tk.Label(conn.body, textvariable=self.status_var, bg=PANEL, fg=CYAN, font=("Microsoft YaHei UI", 10, "bold")).grid(
            row=2, column=0, columnspan=4, sticky="w", pady=(12, 0)
        )

        telemetry = RoundedPanel(parent, title="实时遥测", height=180)
        telemetry.grid(row=0, column=1, sticky="nsew", padx=(8, 0), pady=(0, 14))
        telemetry.body.columnconfigure((0, 1, 2), weight=1)
        self._metric_card(telemetry.body, 0, "温度", self.temperature_var, "℃")
        self._metric_card(telemetry.body, 1, "电压", self.voltage_var, "V")
        self._metric_card(telemetry.body, 2, "电流", self.current_a_var, "A")

        control = RoundedPanel(parent, title="夹爪力控", height=310)
        control.grid(row=1, column=0, columnspan=2, sticky="nsew")
        control.body.columnconfigure(1, weight=1)
        tk.Label(control.body, text="力度电流", bg=PANEL, fg=MUTED, font=("Microsoft YaHei UI", 10)).grid(row=0, column=0, sticky="w")
        self.current_label = tk.Label(control.body, text=f"{DEFAULT_CURRENT_MA} mA", bg=PANEL, fg=CYAN, font=("Segoe UI", 20, "bold"))
        self.current_label.grid(row=0, column=2, sticky="e")
        self.current_scale = ttk.Scale(
            control.body,
            from_=0,
            to=MAX_SAFE_CURRENT_MA,
            orient=tk.HORIZONTAL,
            command=self._on_current_slide,
            style="Tech.Horizontal.TScale",
        )
        self.current_scale.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(12, 20))
        self.current_scale.set(DEFAULT_CURRENT_MA)

        tk.Label(control.body, text="精确输入 (mA)", bg=PANEL, fg=MUTED).grid(row=2, column=0, sticky="w")
        entry = self._entry(control.body, self.current_input_var, width=14)
        entry.grid(row=2, column=1, sticky="w", padx=(12, 0))
        entry.bind("<Return>", self._on_current_enter)
        GlowButton(control.body, "应用电流", self.apply_current_input, accent=CYAN, width=132, bg=PANEL).grid(row=2, column=2, sticky="e")

        actions = tk.Frame(control.body, bg=PANEL)
        actions.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(28, 0))
        actions.columnconfigure(0, weight=1)
        actions.columnconfigure(1, weight=1)
        GlowButton(actions, "立即闭合", self.manual_clamp, accent=GREEN, width=260, height=48, bg=PANEL).grid(row=0, column=0, sticky="ew", padx=(0, 8))
        GlowButton(actions, "立即张开", self.manual_open, accent=ORANGE, width=260, height=48, bg=PANEL).grid(row=0, column=1, sticky="ew", padx=(8, 0))

    def _build_vision_page(self, parent: tk.Frame) -> None:
        parent.columnconfigure(0, weight=1)
        parent.rowconfigure(1, weight=1)

        config = RoundedPanel(parent, title="双目相机链路", height=190)
        config.grid(row=0, column=0, sticky="ew", pady=(0, 14))
        for col in range(8):
            config.body.columnconfigure(col, weight=1 if col == 7 else 0)

        self._field(config.body, 0, 0, "设备 ID", self.camera_id_var, width=8)
        self._field(config.body, 0, 2, "宽度", self.camera_width_var, width=8)
        self._field(config.body, 0, 4, "高度", self.camera_height_var, width=8)
        ttk.Checkbutton(config.body, text="计算深度图", variable=self.depth_enabled_var, style="Tech.TCheckbutton").grid(
            row=0, column=6, sticky="w", padx=(14, 0)
        )
        buttons = tk.Frame(config.body, bg=PANEL)
        buttons.grid(row=0, column=7, sticky="e")
        GlowButton(buttons, "扫描", self.scan_cameras, accent="#6aa8ff", width=82, bg=PANEL).pack(side=tk.LEFT, padx=(0, 8))
        GlowButton(buttons, "启动", self.start_camera, accent=CYAN, width=82, bg=PANEL).pack(side=tk.LEFT, padx=(0, 8))
        GlowButton(buttons, "停止", self.stop_camera, accent="#60758c", width=82, bg=PANEL).pack(side=tk.LEFT)

        tk.Label(config.body, text="标定文件", bg=PANEL, fg=MUTED).grid(row=1, column=0, sticky="w", pady=(16, 0))
        calib_entry = self._entry(config.body, self.calibration_path_var)
        calib_entry.grid(row=1, column=1, columnspan=7, sticky="ew", pady=(16, 0), padx=(12, 0))
        tk.Label(config.body, textvariable=self.camera_info_var, bg=PANEL, fg=MUTED, anchor="w").grid(
            row=2, column=0, columnspan=6, sticky="ew", pady=(14, 0)
        )
        tk.Label(config.body, textvariable=self.vision_status_var, bg=PANEL, fg=CYAN, anchor="e", font=("Microsoft YaHei UI", 10, "bold")).grid(
            row=2, column=6, columnspan=2, sticky="e", pady=(14, 0)
        )

        preview = tk.Frame(parent, bg=BG)
        preview.grid(row=1, column=0, sticky="nsew")
        preview.columnconfigure(0, weight=1)
        preview.columnconfigure(1, weight=1)
        preview.columnconfigure(2, weight=1)
        preview.rowconfigure(0, weight=1)
        self.left_image_label = self._preview_panel(preview, "左目预览\n等待相机启动")
        self.right_image_label = self._preview_panel(preview, "右目预览\n等待相机启动")
        self.depth_image_label = self._preview_panel(preview, "深度图预览\n等待深度计算")
        self.left_image_label.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.right_image_label.grid(row=0, column=1, sticky="nsew", padx=8)
        self.depth_image_label.grid(row=0, column=2, sticky="nsew", padx=(8, 0))
        self.left_image_label.bind("<Button-1>", self._on_left_image_click)

        measure = RoundedPanel(parent, title="深度测量", height=106)
        measure.grid(row=2, column=0, sticky="ew", pady=(14, 0))
        measure.body.columnconfigure(0, weight=1)
        tk.Label(measure.body, textvariable=self.depth_point_var, bg=PANEL, fg=TEXT, font=("Microsoft YaHei UI", 11, "bold")).grid(
            row=0, column=0, sticky="w"
        )
        GlowButton(measure.body, "单次深度刷新", self.refresh_depth_once, accent=CYAN, width=150, bg=PANEL).grid(row=0, column=1, sticky="e")

    def _field(self, parent: tk.Frame, row: int, col: int, label: str, variable: tk.StringVar, width: int = 14) -> None:
        tk.Label(parent, text=label, bg=PANEL, fg=MUTED).grid(row=row, column=col, sticky="w", padx=(0, 8), pady=6)
        self._entry(parent, variable, width=width).grid(row=row, column=col + 1, sticky="ew", padx=(0, 14), pady=6)

    def _entry(self, parent: tk.Frame, variable: tk.StringVar, width: int = 20) -> tk.Entry:
        return tk.Entry(
            parent,
            textvariable=variable,
            width=width,
            bg=INPUT,
            fg=TEXT,
            insertbackground=CYAN,
            relief="flat",
            highlightthickness=1,
            highlightbackground="#17334f",
            highlightcolor=CYAN,
            font=("Microsoft YaHei UI", 10),
        )

    def _button_row(self, parent: tk.Frame, row: int, buttons: list[tuple[str, object, str]]) -> None:
        wrap = tk.Frame(parent, bg=PANEL)
        wrap.grid(row=row, column=0, columnspan=4, sticky="ew", pady=(14, 0))
        for idx, (text, command, accent) in enumerate(buttons):
            wrap.columnconfigure(idx, weight=1)
            GlowButton(wrap, text, command, accent=accent, width=160, bg=PANEL).grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else 8, 0))

    def _metric_card(self, parent: tk.Frame, col: int, label: str, variable: tk.StringVar, unit: str) -> None:
        card = tk.Frame(parent, bg=PANEL_2, highlightthickness=1, highlightbackground="#17334f")
        card.grid(row=0, column=col, sticky="nsew", padx=(0 if col == 0 else 8, 0))
        tk.Label(card, text=label, bg=PANEL_2, fg=MUTED, font=("Microsoft YaHei UI", 9)).pack(anchor="w", padx=14, pady=(12, 2))
        tk.Label(card, textvariable=variable, bg=PANEL_2, fg=CYAN, font=("Segoe UI", 15, "bold")).pack(anchor="w", padx=14)
        tk.Label(card, text=unit, bg=PANEL_2, fg="#4e6d88", font=("Segoe UI", 8, "bold")).pack(anchor="e", padx=14, pady=(0, 10))

    def _preview_panel(self, parent: tk.Frame, text: str) -> tk.Label:
        return tk.Label(
            parent,
            text=text,
            bg="#050b14",
            fg="#9fb7cc",
            activebackground="#050b14",
            activeforeground=TEXT,
            relief="flat",
            bd=0,
            highlightthickness=1,
            highlightbackground="#1c3d5d",
            font=("Microsoft YaHei UI", 12, "bold"),
            justify=tk.CENTER,
        )

    def _on_current_slide(self, value: str) -> None:
        current = int(float(value))
        self.current_var.set(current)
        self.current_input_var.set(str(current))
        self.current_label.configure(text=f"{current} mA")
        if self.sdk is not None:
            self.sdk.set_force_current(current)

    def _on_current_enter(self, _event) -> None:
        self.apply_current_input()

    def apply_current_input(self) -> None:
        try:
            current = int(self.current_input_var.get().strip())
        except Exception:
            messagebox.showwarning("输入无效", f"请输入 0~{MAX_SAFE_CURRENT_MA} 的整数电流值。")
            self.current_input_var.set(str(self.current_var.get()))
            return

        current = max(0, min(MAX_SAFE_CURRENT_MA, current))
        self.current_var.set(current)
        self.current_input_var.set(str(current))
        self.current_label.configure(text=f"{current} mA")
        self.current_scale.set(current)
        if self.sdk is not None:
            self.sdk.set_force_current(current)

    def connect(self) -> None:
        if self.sdk is not None and self.sdk.is_connected():
            self.status_var.set("已连接")
            return

        try:
            baudrate = int(self.baud_var.get())
            self.sdk = GripperSDK(port=self.port_var.get().strip(), baudrate=baudrate)
            self.sdk.connect()
            self.sdk.set_force_current(self.current_var.get())
            self.status_var.set("连接成功")
        except Exception as exc:
            self.sdk = None
            messagebox.showerror("连接失败", str(exc))
            self.status_var.set("连接失败")

    def disconnect(self) -> None:
        if self.sdk is None:
            self.status_var.set("未连接")
            return
        try:
            self.sdk.disconnect()
            self.status_var.set("已断开")
        except Exception as exc:
            messagebox.showerror("断开失败", str(exc))
            self.status_var.set("断开失败")
        finally:
            self.sdk = None

    def _run_worker(self, action, done_msg: str) -> None:
        if self.sdk is None:
            messagebox.showwarning("提示", "请先连接夹爪。")
            return
        if self._busy:
            return

        def worker() -> None:
            self._busy = True
            try:
                action()
                self.root.after(0, lambda: self.status_var.set(done_msg))
            except Exception as exc:
                self.root.after(0, lambda: messagebox.showerror("控制失败", str(exc)))
                self.root.after(0, lambda: self.status_var.set("控制失败"))
            finally:
                self._busy = False

        threading.Thread(target=worker, daemon=True).start()

    def manual_clamp(self) -> None:
        def action() -> None:
            if self.sdk is not None:
                self.sdk.clamp(self.current_var.get())

        self._run_worker(action, "已闭合夹持")

    def manual_open(self) -> None:
        def action() -> None:
            if self.sdk is not None:
                self.sdk.open(self.current_var.get())

        self._run_worker(action, "已张开")

    def scan_cameras(self) -> None:
        try:
            devices = list_camera_devices(8)
            opened = [d for d in devices if d.opened]
            if not opened:
                self.camera_info_var.set("相机信息：未发现可打开的相机")
                return
            text = "；".join(f"ID {d.device_id}: {d.width}x{d.height} {d.fps:.1f}fps" for d in opened)
            self.camera_info_var.set(f"相机信息：{text}")
            self.camera_id_var.set(str(opened[0].device_id))
        except Exception as exc:
            messagebox.showerror("扫描相机失败", str(exc))

    def start_camera(self) -> None:
        if self._camera_running:
            return
        try:
            cv2, _ = self._require_cv2_np()
            camera_id = int(self.camera_id_var.get().strip())
            width = int(self.camera_width_var.get().strip())
            height = int(self.camera_height_var.get().strip())
            self._vision = StereoVision(self._resolve_calibration_path())
            self._camera = cv2.VideoCapture(camera_id, cv2.CAP_DSHOW)
            if not self._camera.isOpened():
                self._camera.release()
                self._camera = cv2.VideoCapture(camera_id)
            if not self._camera.isOpened():
                raise RuntimeError(f"无法打开相机 ID {camera_id}")
            self._camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self._camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self._camera_running = True
            self._camera_thread = threading.Thread(target=self._camera_loop, daemon=True)
            self._camera_thread.start()
            self.vision_status_var.set("视觉运行中")
        except Exception as exc:
            self.stop_camera()
            messagebox.showerror("启动视觉失败", str(exc))
            self.vision_status_var.set("视觉启动失败")

    def stop_camera(self) -> None:
        self._camera_running = False
        if self._camera_thread and self._camera_thread.is_alive():
            self._camera_thread.join(timeout=1.0)
        self._camera_thread = None
        if self._camera is not None:
            try:
                self._camera.release()
            except Exception:
                pass
        self._camera = None
        self.vision_status_var.set("视觉已停止")
        self.left_image_label.configure(image="", text="左目预览\n等待相机启动")
        self.right_image_label.configure(image="", text="右目预览\n等待相机启动")
        self.depth_image_label.configure(image="", text="深度图预览\n等待深度计算")

    def _camera_loop(self) -> None:
        while self._camera_running and self._camera is not None:
            ok, frame = self._camera.read()
            if not ok or frame is None:
                self.root.after(0, lambda: self.vision_status_var.set("读取相机帧失败"))
                time.sleep(0.1)
                continue
            try:
                left, right = split_stereo_frame(frame)
                self._latest_left = left
                self._latest_right = right
                depth_vis = None
                if self.depth_enabled_var.get() and self._vision is not None:
                    depth_map, disparity = self._vision.create_depth_map(left, right)
                    self._latest_depth = depth_map
                    self._latest_disparity = disparity
                    depth_vis = self._vision.visualize_depth(depth_map)
                self.root.after(0, self._display_vision_frames, left, right, depth_vis)
            except Exception as exc:
                self.root.after(0, lambda err=str(exc): self.vision_status_var.set(f"视觉处理失败：{err}"))
            time.sleep(0.03)

    def _display_vision_frames(self, left, right, depth_vis) -> None:
        self._set_image(self.left_image_label, "left", left)
        self._set_image(self.right_image_label, "right", right)
        if depth_vis is not None:
            self._set_image(self.depth_image_label, "depth", depth_vis)
        elif not self.depth_enabled_var.get():
            self.depth_image_label.configure(image="", text="深度图未启用")

        try:
            h, w = left.shape[:2]
            self.camera_info_var.set(f"相机信息：左/右单目 {w}x{h}，双目原始约 {w * 2}x{h}")
        except Exception:
            pass

    def _resolve_calibration_path(self) -> Path:
        raw_path = self.calibration_path_var.get().strip()
        if not raw_path or raw_path == DEFAULT_CALIBRATION_LABEL:
            return default_calibration_path()

        path = Path(raw_path)
        if path.is_absolute():
            return path

        cwd_path = Path.cwd() / path
        if cwd_path.exists():
            return cwd_path

        package_path = default_calibration_path().parent / path
        if package_path.exists():
            return package_path

        return cwd_path

    def _set_image(self, label: tk.Label, key: str, image) -> None:
        cv2, _ = self._require_cv2_np()
        h, w = image.shape[:2]
        target_w = max(240, label.winfo_width() or 300)
        target_h = max(180, label.winfo_height() or 220)
        scale = min(target_w / w, target_h / h)
        resized = cv2.resize(image, (max(1, int(w * scale)), max(1, int(h * scale))))
        ok, encoded = cv2.imencode(".png", resized)
        if not ok:
            return
        data = base64.b64encode(encoded.tobytes())
        photo = tk.PhotoImage(data=data)
        self._photo_refs[key] = photo
        label.configure(image=photo, text="")

    def refresh_depth_once(self) -> None:
        if self._vision is None or self._latest_left is None or self._latest_right is None:
            messagebox.showwarning("提示", "请先启动双目视觉。")
            return
        try:
            depth_map, disparity = self._vision.create_depth_map(self._latest_left, self._latest_right)
            self._latest_depth = depth_map
            self._latest_disparity = disparity
            self._set_image(self.depth_image_label, "depth", self._vision.visualize_depth(depth_map))
            self.depth_point_var.set("深度图已刷新，点击左图测距")
        except Exception as exc:
            messagebox.showerror("深度刷新失败", str(exc))

    def _on_left_image_click(self, event) -> None:
        if self._vision is None or self._latest_left is None:
            return
        if self._latest_disparity is None and self._latest_right is not None:
            try:
                self._latest_disparity = self._vision.compute_disparity(self._latest_left, self._latest_right)
            except Exception as exc:
                self.depth_point_var.set(f"深度计算失败：{exc}")
                return

        h, w = self._latest_left.shape[:2]
        label_w = max(1, self.left_image_label.winfo_width())
        label_h = max(1, self.left_image_label.winfo_height())
        scale = min(label_w / w, label_h / h)
        displayed_w = w * scale
        displayed_h = h * scale
        offset_x = (label_w - displayed_w) / 2
        offset_y = (label_h - displayed_h) / 2
        u = int((event.x - offset_x) / scale)
        v = int((event.y - offset_y) / scale)
        depth = self._vision.estimate_depth_region(u, v, self._latest_disparity)
        if depth is None:
            self.depth_point_var.set(f"像素 ({u}, {v}) 深度无效")
            return
        self.depth_point_var.set(f"像素 ({u}, {v}) 深度：{depth * 1000.0:.1f} mm")

    def _update_telemetry_loop(self) -> None:
        if self.sdk is not None and self.sdk.is_connected() and not self._busy:
            try:
                telemetry = self.sdk.read_telemetry()
                self.temperature_var.set(self._format_metric(telemetry.get("temperature_c"), "C"))
                self.voltage_var.set(self._format_metric(telemetry.get("voltage_v"), "V"))
                self.current_a_var.set(self._format_metric(telemetry.get("current_a"), "A"))
            except Exception:
                self.temperature_var.set("-- C")
                self.voltage_var.set("-- V")
                self.current_a_var.set("-- A")
        else:
            self.temperature_var.set("-- C")
            self.voltage_var.set("-- V")
            self.current_a_var.set("-- A")

        self.root.after(500, self._update_telemetry_loop)

    @staticmethod
    def _format_metric(value: object, unit: str) -> str:
        try:
            value_f = float(value)
            if math.isnan(value_f):
                return f"-- {unit}"
            return f"{value_f:.3f} {unit}"
        except Exception:
            return f"-- {unit}"

    @staticmethod
    def _require_cv2_np():
        try:
            import cv2  # type: ignore
            import numpy as np  # type: ignore
        except Exception as exc:
            raise RuntimeError(
                "视觉功能需要安装 opencv-python 和 numpy：python -m pip install -e ."
            ) from exc
        return cv2, np

    def _on_close(self) -> None:
        self.stop_camera()
        try:
            if self.sdk is not None:
                self.sdk.disconnect()
        except Exception:
            pass
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    GripperControlUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
