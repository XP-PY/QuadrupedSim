"""Draw the three-column Nova 5 workspace using the Grasp Editor palette."""

from functools import lru_cache
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .mapping import CLEAR, ENABLE, HOLDS, REQUEST, SPEED_LEVELS

INK = "#192a43"
TEXT = "#50637e"
MUTED = "#697b93"
BLUE = "#2063eb"
TINT = "#eef5ff"
LINE = "#e1e7ef"
GREEN = "#098764"
AMBER = "#ad5908"
RED = "#bd322c"
PALE = "#f7f9fc"
WHITE = "#ffffff"
AXES = ("#e55355", "#08996e", "#2876eb")
# Highlight remaining travel without changing the controller's position bounds.
DISPLAY_WARNING_RAD = 0.1
MODES = {
    "live": ("实机控制", RED), "preview": ("实机预检 · 无输出", BLUE),
    "feedback": ("实机反馈 · 只读", TEXT), "sim": ("纯仿真", BLUE),
}
CONTROLLER = {
    "Disabled": "未使能", "Enabled / idle": "已使能 · 静止", "Running": "运动中",
    "Initializing": "初始化", "Power off": "未上电", "Backdrive": "拖动模式",
    "Paused": "已暂停", "Collision": "碰撞", "Error": "报警", "Jogging": "点动",
}
STATES = {
    "RECORDING": "录制中", "RESTORE GRIP": "恢复夹爪开度", "RETURN START": "返回起点",
    "REPLAY": "回放中", "REPLAY COMPLETE": "回放完成", "REPLAY CANCELLED": "回放已中止",
    "REPLAY GRIP": "回放夹爪异常",
    "NO GAMEPAD": "请唤醒手柄", "READY": "已就绪", "ENABLED": "手柄控制中",
    "RELEASE LB": "松开按键和扳机",
    "MENU+A TO ARM": "等待使能", "HOLD MENU+A": "确认使能中", "HOLD MENU+X": "请求控制中",
    "HOLD MENU+B": "长按退出",
    "TCP REQUEST": "请求控制权", "TCP ACCEPTED": "已获取控制权", "ENABLING": "正在使能",
    "DISABLE REQUEST": "请求下使能", "FOCUS WINDOW": "请单击窗口",
    "STOPPING": "等待停止确认", "STOP TIMEOUT": "停止应答超时", "STOP REPLY": "停止应答异常",
    "HOLD POSE": "保持目标 · 可直接换向", "HOLD PREVIEW": "保持目标 · 预检",
    "STOP MOTION": "未确认停稳", "STOP NOT IDLE": "控制柜未回到空闲",
    "DISABLE REPLY": "请现场核实下使能",
    "ALARM DETAILS": "报警详情待确认", "ALARM ONSITE": "请现场处理报警",
    "CHECK SAFETY": "急停或防护停止未确认解除",
    "ALARM WAIT": "等待停稳与队列空闲", "ALARM RELEASE": "松开按键和扳机",
    "ALARM READY": "可手动清错", "HOLD MENU+L3": "长按确认清错",
    "ALARM STABILIZING": "保持按键 · 等待队列空闲",
    "ALARM CHECK": "保持按键 · 复核报警", "CLEARING": "核对清错结果",
    "CLEAR FAILED": "清错未获确认", "CHECK ALARM": "上次清错未获确认",
    "COMMAND LOST": "命令连接失效", "VERIFY DISABLE": "需现场确认下使能",
    "FEEDBACK GAP": "反馈曾中断",
    "TEACH GRIP": "拖动示教 · 夹爪联动", "TEACH RECORDING": "拖动示教 · 录制中",
    "BACKDRIVE": "拖动示教中 · 机械臂遥控暂停", "WAIT STILL": "等待关节停稳",
    "B TO DISABLE": "示教结束 · 单按 B 下使能",
    "CHECKING": "预检中", "TARGET CHECKED": "单点预检通过",
    "HOLD TO RESET": "长按复位", "RESETTING": "仿真复位中", "READ ONLY": "反馈正常",
    "STARTING": "启动中", "STARTING SERVO": "启动伺服", "WAIT SERVO": "等待伺服",
    "WAIT CONTROL": "等待控制节点", "WAIT FEEDBACK": "等待反馈", "SLOW": "限速中",
    "JOINT LIMIT": "关节限位", "COLLISION": "碰撞保护", "SINGULARITY": "奇异位形",
    "ADJUST POSE": "起步受限 · 请调整姿态",
    **{f"J{i} STEP": f"J{i} 目标单步超限" for i in range(1, 7)},
    **{f"J{i} LIMIT": f"J{i} 到达关节限位" for i in range(1, 7)},
    "NO JOINT ESTIMATE": "关节估算数值异常", "TCP STEP": "法兰单步超限",
    "CHECK ROBOT": "现场检查机械臂", "CHECK MODE": "检查控制模式",
    "SERVO TIMEOUT": "目标更新超时", "FK MISMATCH": "实测与模型位姿偏差过大",
    "MODEL CONTACT": "机械臂模型自碰撞", "TIMING FAULT": "控制周期异常",
    "QUEUE PAUSED": "指令队列暂停", "ROBOT ALARM": "控制柜报警",
    "ROBOT COLLISION": "控制柜碰撞报警", "CHECK FRAME": "检查法兰反馈",
    "NO FEEDBACK": "反馈中断", "STALE / FROZEN": "画面已冻结", "CHECK PAYLOAD": "核对负载",
}


@lru_cache(maxsize=24)
def font(size, bold=False):
    """Load the Simplified Chinese face of the Noto CJK collection."""
    name = "Bold" if bold else "Regular"
    try:
        return ImageFont.truetype(f"NotoSansCJK-{name}.ttc", size, index=2)
    except OSError as error:
        raise RuntimeError("Install fonts-noto-cjk to display the teleoperation window.") from error


@lru_cache(maxsize=800)
def glyphs(text, size, bold):
    """Cache rasterized labels so telemetry does not delay the window heartbeat."""
    face = font(size, bold)
    x, y, right, bottom = face.getbbox(text)
    image = Image.new("L", (right-x, bottom-y))
    ImageDraw.Draw(image).text((-x, -y), text, 255, face)
    return image


def label(image, x, y, text, color=INK, size=13, bold=False, align="left"):
    """Place text by the middle of its ink bounds, including mixed Chinese and Latin."""
    mask = glyphs(text, size, bold)
    offset = {"left": 0, "center": mask.width/2, "right": mask.width}[align]
    image.paste(color, (round(x-offset), round(y-mask.height/2)), mask)


def box(image, xy, fill=WHITE, outline=None, radius=7):
    """Draw a rounded control or value field."""
    ImageDraw.Draw(image).rounded_rectangle(xy, radius=radius, fill=fill, outline=outline)


def line(image, xy, color=LINE, width=1):
    """Draw a divider or a short tick."""
    ImageDraw.Draw(image).line(xy, fill=color, width=width)


def dot(image, x, y, color, r=4):
    """Draw a circular status indicator."""
    ImageDraw.Draw(image).ellipse((x-r, y-r, x+r, y+r), fill=color)


@lru_cache(maxsize=1)
def brand():
    """Render the shared cube mark from the Grasp Editor header."""
    image = Image.new("RGB", (144, 144), WHITE)
    box(image, (0, 0, 143, 143), "#2164ee", radius=36)
    draw = ImageDraw.Draw(image)
    for face in ([(18, 7), (26, 11.5), (18, 16.1), (10, 11.5)],
                 [(9, 14), (16.8, 18.4), (16.8, 27.4), (9, 23)],
                 [(27, 14), (19.2, 18.4), (19.2, 27.4), (27, 23)]):
        draw.polygon([(4*x, 4*y) for x, y in face], fill=WHITE)
    for path in ([(5, 15), (5, 8), (11, 5)], [(31, 15), (31, 8), (25, 5)],
                 [(12, 28), (18, 31), (24, 28)]):
        line(image, [(4*x, 4*y) for x, y in path], "#adceff", 6)
    return image.resize((34, 34), Image.Resampling.LANCZOS)


@lru_cache(maxsize=48)
def icon(name, color=TEXT, size=18):
    """Render small vector symbols at high resolution for crisp diagonal strokes."""
    image = Image.new("RGBA", (96, 96))
    draw = ImageDraw.Draw(image)
    paths = {
        "axes": ((4, 3, 4, 20, 21, 20), (4, 20, 15, 9), (1, 6, 4, 3, 7, 6),
                 (18, 17, 21, 20, 18, 23)),
        "keys": ((4, 9, 20, 9), (4, 13, 20, 13), (9, 17, 15, 17)),
        "camera": ((15, 10, 22, 6, 22, 18, 15, 14),),
        "speed": ((12, 15, 17, 9), (4, 17, 20, 17)),
        "gamepad": ((5, 11, 11, 11), (8, 8, 8, 14)),
        "grid": ((9, 3, 9, 21), (15, 3, 15, 21), (3, 9, 21, 9), (3, 15, 21, 15)),
        "trail": ((5, 18, 13, 18, 16, 15, 13, 12, 10, 12, 7, 9, 10, 6, 19, 6),),
        "home": ((3, 11, 12, 3, 21, 11), (5, 9, 5, 20, 19, 20, 19, 9)),
        "plus": ((5, 12, 19, 12), (12, 5, 12, 19)),
        "minus": ((5, 12, 19, 12),),
        "warning": ((12, 3, 22, 20, 2, 20, 12, 3), (12, 9, 12, 14), (12, 16, 12, 18)),
        "signal": ((4, 15, 4, 20), (9, 11, 9, 20), (14, 7, 14, 20), (19, 3, 19, 20)),
    }
    for path in paths[name]:
        line(image, [4*p for p in path], color, 7)
    if name == "gamepad":
        draw.rounded_rectangle((6, 22, 90, 73), 22, outline=color, width=7)
        for x, y in ((60, 50), (73, 39)):
            dot(image, x, y, color, 5)
    if name in ("camera", "grid", "keys"):
        rect = {"camera": (6, 23, 60, 73), "grid": (10, 10, 86, 86), "keys": (5, 18, 91, 82)}
        draw.rounded_rectangle(rect[name], 10, outline=color, width=7)
    if name == "speed":
        draw.arc((6, 13, 90, 92), 152, 388, fill=color, width=7)
        dot(image, 48, 60, color, 6)
    if name == "trail":
        for x, y in ((17, 72), (79, 24)):
            dot(image, x, y, color, 10)
    return image.resize((size, size), Image.Resampling.LANCZOS)


def symbol(image, x, y, name, color=TEXT, size=18):
    """Place a centered icon on the current surface."""
    item = icon(name, color, size)
    image.paste(item, (x-size//2, y-size//2), item)


def heading(image, x, y, name, text):
    """Render a section title aligned with its icon."""
    symbol(image, x+9, y, name)
    label(image, x+26, y, text, INK, 14, True)


def speed_track(width):
    """Return the horizontal endpoints of the speed selector within its panel."""
    return 164, width-214


class Layout:
    """Share viewport and button geometry between rendering and mouse picking."""

    def __init__(self, width, height, adjustable=True):
        """Compute a compact layout at the supported minimum window size."""
        self.width, self.height = width, height
        self.header, self.title, self.footer = (54, 47, 38) if height <= 780 else (66, 56, 48)
        self.left = 209 if width <= 1120 else min(290, max(235, round(width*.19)))
        self.right = 278 if width <= 1120 else min(350, max(292, round(width*.23)))
        self.center = width-self.left-self.right
        self.body = height-self.header-self.footer
        self.speed_height = (56 if height <= 780 else 62) if adjustable else 0
        self.speed_top = height-self.footer-self.speed_height
        self.scene = self.body-self.title-self.speed_height
        self.buttons = {
            "camera": (16, 16, ("自由", "正视", "侧视", "顶视"), 48, 30),
            "layers": (self.center-132, 16, ("grid", "trail", "home"), 36, 30),
            "zoom": (self.center-56, self.scene-117, ("plus", "minus"), 32, 31),
        }

    def speed_percent(self, x):
        """Snap a framebuffer x coordinate to a displayed speed level."""
        left, right = speed_track(self.center)
        ratio = min(1., max(0., (x-self.left-left)/(right-left)))
        return SPEED_LEVELS[round(ratio*(len(SPEED_LEVELS)-1))]

    def pick(self, x, y):
        """Return a button name, the canvas or None for top-left framebuffer pixels."""
        if self.speed_height and abs(y-self.speed_top-self.speed_height/2) <= 17:
            left, right = speed_track(self.center)
            px = x-self.left
            if left-64 <= px <= left-14:
                return "slower"
            if right+14 <= px <= right+64:
                return "faster"
            if left-9 <= px <= right+9:
                return "speed_track"
        x, y = x-self.left, y-self.header-self.title
        if not (0 <= x < self.center and 0 <= y < self.scene):
            return None
        for group, (left, top, items, w, h) in self.buttons.items():
            col, row = int((x-left-4)//w), int((y-top-4)//h)
            if group == "zoom":
                col, row = row, col
            if row == 0 and 0 <= col < len(items):
                return items[col]
        return "canvas"


@lru_cache(maxsize=100)
def speed_bar(width, height, percent, linear, angular, adjustable, hover):
    """Draw only controller-confirmed speed levels and the scaled tool limits."""
    image = Image.new("RGB", (width, height), WHITE)
    line(image, (0, 0, width, 0))
    mid = height//2
    left, right = speed_track(width)
    color = BLUE if adjustable else MUTED
    label(image, 18, mid-10, "速度倍率", TEXT, 12)
    label(image, 18, mid+10, "—" if percent is None else f"{percent}%", BLUE, 17, True)
    for name, x, text in (("slower", left-64, "LT  −"), ("faster", right+14, "+  RT")):
        active = adjustable and hover == name
        box(image, (x, mid-17, x+50, mid+17), BLUE if active else TINT if adjustable else PALE,
            None if adjustable else LINE, 7)
        label(image, x+25, mid, text, WHITE if active else color, 13, True, "center")
    box(image, (left, mid-3, right, mid+3), LINE, radius=3)
    if percent in SPEED_LEVELS:
        index = SPEED_LEVELS.index(percent)
        knob = round(left+(right-left)*index/(len(SPEED_LEVELS)-1))
        if index:
            box(image, (left, mid-3, knob, mid+3), color, radius=3)
        for i in range(len(SPEED_LEVELS)):
            x = round(left+(right-left)*i/(len(SPEED_LEVELS)-1))
            dot(image, x, mid, "#b7c9e6" if i > index else WHITE, 1)
        dot(image, knob, mid, color, 8 if adjustable and hover == "speed_track" else 7)
        dot(image, knob, mid, WHITE, 3)
    label(image, width-16, mid-10, "目标速度上限", MUTED, 12, align="right")
    limits = "—" if percent is None else f"{linear:.3g} mm/s  ·  {angular:.3g}°/s"
    label(image, width-16, mid+10, limits, INK, 13, True, "right")
    return image


@lru_cache(maxsize=12)
def header(width, height, mode, controller, backend=None, reference=None):
    """Keep the physical control mode and the measured controller state separate."""
    image = Image.new("RGB", (width, height), WHITE)
    y = height//2
    image.paste(brand(), (23, y-17))
    label(image, 69, y, "Nova Teleop", INK, 20, True)
    line(image, (212, y-11, 212, y+11))
    label(image, 230, y, "机械臂遥操作", TEXT, 14)
    if backend:
        label(image, 345, y, backend, AMBER if backend.endswith("ServoP") else BLUE, 15, True)
    if reference:
        x = 476 if backend else 345
        box(image, (x, y-15, x+128, y+15), TINT, radius=7)
        caption = "BASE · 基坐标系" if reference == "BASE" else "TOOL · 末端系"
        label(image, x+64, y, caption, BLUE, 14, True, "center")
    title, color = MODES[mode]
    x = width - (174 if mode in ("preview", "feedback") else 146)
    box(image, (x, y-18, width-24, y+18), color)
    if mode == "live":
        symbol(image, x+24, y, "warning", WHITE, 19)
    label(image, (x+width-24)//2 + (11 if mode == "live" else 0), y, title, WHITE, 14, True, "center")
    if mode != "sim":
        desc = "控制柜  " + CONTROLLER.get(controller, controller)
        status = GREEN if controller == "Disabled" else RED if controller != "未知" else MUTED
        label(image, x-20, y, desc, TEXT, 14, True, "right")
        dot(image, x-31-glyphs(desc, 14, True).width, y, status)
    line(image, (0, height-1, width, height-1))
    return image


def pose_readout(condition, thresholds, angles, distance):
    """Format a live pose estimate separately from the controller's latched faults.

    Args:
        condition: Link6 condition number, possibly infinite at singularity.
        thresholds: MoveIt slowdown and stop values, or None for direct ServoP.
        angles: Measured joint angles in radians, J1 through J6.
        distance: Wrist centre distance from the shoulder plane in millimetres.
    """
    # Truncate so that an approaching value never rounds up to a stop threshold.
    value = "≥10000" if condition >= 10000 else (
        str(int(condition)) if condition >= 100 else f"{math.floor(condition * 10) / 10:.1f}")
    metrics = (f"腕部 J5 {math.degrees(angles[4]):.1f}°    腕心距肩平面 {distance:.0f} mm"
               f"    肘部 J3 {math.degrees(angles[2]):.1f}°")
    if thresholds is None:
        return 0, f"六轴跟随    条件数 {value}（参考）", metrics
    level = sum(condition >= limit for limit in thresholds)
    summary = ("低于预警值", "接近奇异 · 可能限速", "奇异风险 · 方向受限", "奇异位形 · 起步受限")[level]
    return level, f"{summary}    条件数 {value}    建议 < {thresholds[0]:g}", metrics


@lru_cache(maxsize=12)
def alarm_title(width, height, message, state, enabled):
    """Show the current alarm and the exact scope of a deliberate recovery hold."""
    image = Image.new("RGB", (width, height), "#fff1ef")
    mid = height//2
    symbol(image, 24, mid, "warning", RED, 21)
    text = "控制柜报警 · " + (message or "详情暂不可用，请核对控制柜")
    confirmed_button = (message == "急停按钮被拍下" and not enabled and state in (
        "ALARM RELEASE", "ALARM READY", "HOLD MENU+L3", "ALARM CHECK", "ALARM STABILIZING", "CHECK ALARM"))
    if confirmed_button:
        text = "1537 · 急停信号已解除，报警待清除"
    while len(text) > 1 and glyphs(text, 14, True).width > width-56:
        text = text[:-2] + "…"
    label(image, 45, mid-10, text, RED, 14, True)
    hint = "请在现场排除原因并核对使能状态"
    if state == "CHECK SAFETY":
        hint = "请现场检查急停与防护停止信号，手柄清错不可用"
    elif state == "ALARM RELEASE":
        hint = "请松开全部按键和扳机后再操作"
    elif state in ("ALARM READY", "HOLD MENU+L3", "ALARM CHECK", "CHECK ALARM"):
        action = "清错并下使能" if enabled else "清除报警"
        hint = f"Menu + L3（按下左摇杆）保持 {HOLDS[CLEAR]} 秒 · {action}"
        if message and message.startswith("共 "):
            hint = f"核对全部报警后，长按 Menu + L3 {HOLDS[CLEAR]} 秒 · 一次请求清除全部"
        if confirmed_button:
            hint = f"确认现场安全后，长按 Menu + L3 {HOLDS[CLEAR]} 秒 · 仅清错，不使能"
    elif state == "ALARM STABILIZING":
        hint = "继续按住 Menu + L3，等待队列连续空闲 0.3 秒，松开取消"
    elif state == "ALARM WAIT":
        hint = "保持静止，检查队列、负载及示教状态"
    elif state == "CLEARING":
        hint = "请松开手柄，等待控制柜确认"
    label(image, 45, mid+10, hint, TEXT, 12)
    return image


@lru_cache(maxsize=12)
def scene_title(width, height, mode, assessment=None):
    """Show the condition number even during backdrive and omit stale estimates."""
    image = Image.new("RGB", (width, height), WHITE)
    mid = height//2
    if assessment:
        level, summary, metrics = assessment
        color = (GREEN, AMBER, RED, RED)[level]
        fill = ("#eaf8f3", "#fff6e6", "#fff1ef", "#fff1ef")[level]
        label(image, 16, mid-9, "Dobot Nova 5", INK, 14, True)
        label(image, 16, mid+10, "旋转中心 · TCP", MUTED, 11)
        x = 137
        w = max(glyphs(summary, 12, True).width, glyphs(metrics, 11, False).width) + 26
        box(image, (x, mid-20, x+w, mid+20), fill, radius=6)
        label(image, x+13, mid-9, summary, color, 12, True)
        label(image, x+13, mid+9, metrics, TEXT, 11)
    else:
        label(image, 20, mid, "Dobot Nova 5", INK, 15, True)
        label(image, 136, height//2, "Link6 · 法兰坐标系" if mode == "feedback" else "旋转中心 · TCP", MUTED, 12)
    source = {"sim": "MuJoCo 仿真", "preview": "仅检查目标点", "live": "实测姿态",
              "feedback": "实测姿态"}[mode]
    if not assessment or width >= 580:
        label(image, width-20, mid, source, MUTED, 12, align="right")
    line(image, (0, height-1, width, height-1))
    return image


@lru_cache(maxsize=16)
def controls(width, height, mode, pad, lb, rb, gripper="idle", device=None, reference="BASE"):
    """List only mode-appropriate inputs, with live LB and RB indicators."""
    image = Image.new("RGB", (width, height), WHITE)
    p = 20 if width >= 246 else 14
    edge = width-p
    monitor = mode == "feedback"
    heading(image, p, 27, "signal" if monitor else "gamepad", "反馈来源" if monitor else "输入设备")
    box(image, (p-3, 52, edge+3, 110), TINT, "#c6daff", 9)
    symbol(image, p+21, 81, "signal" if monitor else "gamepad", BLUE, 29)
    label(image, p+46, 71, "Nova 5" if monitor else "Xbox 无线手柄", BLUE, 13, True)
    desc = "TCP 30004" if monitor else ("蓝牙 · 正在接收" if pad else "等待手柄输入")
    label(image, p+46, 92, desc, TEXT, 12)
    if not monitor:
        dot(image, edge-12, 81, GREEN if pad else "#a8b5c8")
    line(image, (0, 130, width, 130))
    heading(image, p, 155, "axes", "视角操作" if monitor else "末端控制")
    if monitor:
        mapping = (("左键拖动", "旋转视角"), ("滚轮", "缩放"), ("按下右摇杆", "恢复视角"),
                   ("Y", "切换轨迹"), ("Menu + B", "长按退出"))
    else:
        base = reference == "BASE"
        vertical, horizontal = ("Y", "X") if base else ("X", "Y")
        colors = (1, 0, 2, 2, 1, 0) if base else (0, 1, 2, 2, 0, 1)
        horizontal_keys = "→ ←" if base else "← →"
        mapping = (("左摇杆 ↑ ↓", f"沿 {vertical} 平移"), (f"左摇杆 {horizontal_keys}", f"沿 {horizontal} 平移"),
                   ("右摇杆 ↑ ↓", "沿 Z 平移"), ("右摇杆 ← →", "绕 Z 旋转"),
                   ("方向键 ↑ ↓", f"绕 {vertical} 旋转"), (f"方向键 {horizontal_keys}", f"绕 {horizontal} 旋转"))
        label(image, edge, 155, "正 / 负", MUTED, 11, align="right")
    dy = max(22, min(34, (height-(300 if device else 250))//15))
    y = 155
    for i, (control, action) in enumerate(mapping):
        y += dy
        label(image, p, y, control, TEXT)
        known = monitor or reference is not None
        label(image, edge, y, action if known else "—", INK, 13, align="right")
        if not monitor and known:
            dot(image, edge-67, y, AXES[colors[i]], 3)
    line(image, (0, y+dy//2+5, width, y+dy//2+5))
    y += dy//2+31
    heading(image, p, y, "keys", "状态说明" if monitor else "操作按键")
    keys = [("LB", "按住允许运动")]
    grip_label = {"idle": "夹爪开 / 合 · 预留", "open": "开夹爪 · 预留", "close": "合夹爪 · 预留"}
    if device:
        grip_label = {"idle": "张开 / 闭合", "open": "请求张开", "close": "请求闭合"}
        if device[0] == "等待联动":
            grip_label = dict.fromkeys(grip_label, "等待联动")
        if mode == "preview" or device[0] == "只读预检":
            grip_label = {"idle": "开 / 合 · 只读", "open": "预览张开", "close": "预览闭合"}
    keys.extend((("LB+LT/RT", grip_label[gripper]), ("Menu + Y", "切换坐标系")))
    if mode == "live":
        if device:
            keys.extend((("Menu+View", "录制 · View 保存"), ("RB+View", "回放 · 松 RB 停")))
        keys.extend((("Menu + X", f"控制权 · {HOLDS[REQUEST]} 秒"),
                     ("Menu + A", f"使能 · {HOLDS[ENABLE]} 秒"), ("B", "下使能")))
    elif mode == "sim":
        keys.append(("Menu", "长按复位仿真"))
    elif mode == "preview":
        keys[0] = ("LB", "按住检查目标")
    else:
        keys = [("只读", "仅显示实测姿态"), ("冻结", "反馈已过期")]
    key_width = 46 if monitor else 69
    for key, meaning in keys:
        y += dy
        active = (key == "LB" and lb) or (key == "RB+View" and rb) or (key == "LB+LT/RT" and gripper != "idle")
        box(image, (p, y-10, p+key_width, y+10), BLUE if active else PALE, BLUE if active else LINE, 5)
        label(image, p+key_width//2, y, key, WHITE if active else TEXT, 11, True, "center")
        label(image, p+key_width+9, y, meaning, INK, 12 if width < 235 else 13)
    top = y+dy//2+6
    line(image, (0, top, width, top))
    if device:
        draw_gripper(image, p, top, edge, device)
        return image
    heading(image, p, top+25, "camera", "腕部相机")
    if height-top >= 90:
        box(image, (p, top+46, edge, height-14), PALE, LINE)
        mid = (top+height+32)//2
        symbol(image, width//2-32, mid, "camera", "#91a3be", 20)
        label(image, width//2+13, mid, "未接入", MUTED, 12, align="center")
    else:
        label(image, edge, top+25, "未接入", MUTED, 12, align="right")
    line(image, (width-1, 0, width-1, height))
    return image


def gripper_readout(report):
    """Convert a serial snapshot to immutable values suitable for the panel cache."""
    f = report.get("feedback")
    if not f:
        return ("未连接" if report.get("state") == "port" else "通信中断", None, None, None, False)
    low, high = report.get("limits") or (None, None)
    state = report["state"]
    labels = {"torque_stop": "力矩到达",
              "observe": "只读预检", "locked": "等待联动", "reached": "已到位", "release": "松开 LB",
              "disabled": "未使能", "homing": "回零中", "range": "故障 · 越界",
              "profile": "故障 · 配置", "confirm": "确认中"}
    if state == "alarm":
        text = f"报警 {f['alarm_a']:04X}/{f['alarm_b']:04X}"
    elif state == "moving":
        text = "张开中" if (report["target"] == low) == (report["direction"] == "min") else "闭合中"
    elif report.get("fault") not in (None, "", "pad_gap", "feedback_gap"):
        text = "故障 · 请检查"
    else:
        text = labels.get(state, "就绪" if report.get("control") else "未授权")
    return text, int(f["position"]), low, high, bool(report.get("drop_warning"))


def draw_gripper(image, p, top, edge, device):
    """Display measured position and write permission independently of Xbox intent."""
    state, position, minimum, maximum, warning = device
    height = image.height - top
    color = RED if state.startswith(("报警", "未连接", "通信", "故障")) else (
        AMBER if warning else GREEN if state in ("就绪", "张开中", "闭合中") else TEXT)
    label(image, p, top+16, "夹爪 · RS-485", INK, 12, True)
    label(image, edge, top+16, state, color, 12, True, "right")
    value = "—" if position is None else str(position)
    label(image, p, top+37, "位置 " + value, TEXT, 12)
    if warning:
        label(image, edge, top+37, "掉落警告", AMBER, 12, align="right")
    elif maximum is not None:
        label(image, edge, top+37, f"{minimum} – {maximum}", MUTED, 11, align="right")
    if height >= 58 and position is not None and maximum is not None and maximum > minimum:
        ratio = max(0., min(1., (position-minimum)/(maximum-minimum)))
        line(image, (p, top+52, edge, top+52), LINE, 4)
        if ratio:
            line(image, (p, top+52, p+round((edge-p)*ratio), top+52), BLUE, 4)
    if height >= 84:
        label(image, p, top+72, "腕部相机", MUTED, 11)
        label(image, edge, top+72, "未接入", MUTED, 11, align="right")
    line(image, (image.width-1, 0, image.width-1, image.height))


def number(value):
    """Format a telemetry value without signed zero or fictional measurements."""
    if value is None:
        return "—"
    return f"{value:.1f}" if abs(value) >= 0.05 else "0.0"


def fields(image, y, height, name, unit, values, rotation=False):
    """Lay out three read-only numeric fields like the editor pose inspector."""
    width = image.width
    p = 15 if width < 300 else 20
    label(image, p, y, name, TEXT, 12)
    label(image, width-p, y, unit, MUTED, 12, align="right")
    w = (width-2*p-12)/3
    for i in range(3):
        x = round(p+i*(w+6))
        key = ("R"+"xyz"[i]) if rotation else "XYZ"[i]
        box(image, (x, y+12, round(x+w), y+12+height), "#fafbfd", "#d9e2ee", 6)
        label(image, x+7, y+12+height//2, key, MUTED, 11)
        label(image, round(x+w)-7, y+12+height//2, number(None if values is None else values[i]),
              INK, 12, align="right")


def readings(width, height, title, pose, angles, limits, twist, feedback=False, reference=None):
    """Show unwrapped joint positions, nearest margin, flange pose and sent velocity."""
    image = Image.new("RGB", (width, height), WHITE)
    p = 15 if width < 300 else 20
    edge = width-p
    label(image, p, title//2, "关节反馈", BLUE, 14, True)
    box(image, (p+66, title//2-10, p+89, title//2+10), TINT, radius=6)
    label(image, p+77, title//2, "6", BLUE, 11, True, "center")
    label(image, edge, title//2, "角度 / °", MUTED, 12, align="right")
    box(image, (0, title, width, title+30), PALE, radius=0)
    for x, text, side in ((p, "关节", "left"), (p+50, "行程", "left"),
                          (edge-66, "角度", "right"), (edge, "余量", "right")):
        label(image, x, title+15, text, MUTED, 11, align=side)
    line(image, (0, title-1, width, title-1))
    line(image, (p, title-2, p+89, title-2), BLUE, 2)
    dy = min(49, max(30, (height-title-280)//9))
    y = title+30
    for i, (low, high) in enumerate(limits):
        angle = None if angles is None else angles[i]
        margin = min(angle-low, high-angle) if angle is not None else None
        near = margin is not None and margin < DISPLAY_WARNING_RAD
        if near:
            box(image, (1, y, width, y+dy), "#fff8ec", radius=0)
            line(image, (2, y, 2, y+dy), "#eb9a28", 3)
        mid = y+dy//2
        label(image, p, mid, f"J{i+1}", AMBER if near else INK, 13, True)
        x0, x1 = p+44, edge-126
        box(image, (x0, mid-2, x1, mid+3), "#e5ecf6", radius=3)
        if angle is not None:
            x = round(x0+(x1-x0)*max(0., min(1., (angle-low)/(high-low))))
            color = "#e89a27" if near else "#6294f5"
            box(image, (x0, mid-2, x, mid+3), color, radius=3)
            dot(image, x, mid, AMBER if near else BLUE, 3)
        for right, value in ((edge-66, angle), (edge, margin)):
            label(image, right, mid, number(None if value is None else math.degrees(value)),
                  AMBER if near else TEXT, 13, near, "right")
        y += dy
        line(image, (0, y, width, y), "#ecf0f6")
    if angles is not None:
        margins = np.minimum(angles-limits[:, 0], limits[:, 1]-angles)
        joint = margins.argmin()
        caution = margins[joint] < DISPLAY_WARNING_RAD
        side = "上" if angles[joint] > np.mean(limits[joint]) else "下"
        summary = f"J{joint+1} 距模型{side}限 {math.degrees(margins[joint]):.1f}°"
        if caution:
            symbol(image, p+8, y+18, "warning", AMBER, 16)
        label(image, p+23 if caution else p, y+18, summary, AMBER if caution else MUTED, 12, caution)
    y += 36
    space = (height-y)//2
    for i, (icon_name, text, values) in enumerate((
            ("axes", "末端位姿", pose), ("speed", "速度指令", twist))):
        if i and feedback:
            break
        start = y+i*space
        line(image, (0, start, width, start))
        heading(image, p, start+round(space*.145), icon_name, text)
        axes = {"BASE": "基座系", "TOOL": "末端系", None: "—"}
        label(image, edge, start+round(space*.145), axes[reference] if i else "基座系", MUTED, 12, align="right")
        h = min(36, round(space*.17))
        fields(image, start+round(space*.33), h, "线速度" if i else "位置",
               "mm/s" if i else "mm", None if values is None else values[:3])
        fields(image, start+round(space*.665), h, "角速度" if i else "旋转 · XYZ",
               "°/s" if i else "°", None if values is None else values[3:], True)
    line(image, (0, 0, 0, height))
    return image


@lru_cache(maxsize=64)
def toolbar(group, items, w, h, active, hover):
    """Build a segmented view picker or a compact viewport toolbar."""
    vertical = group == "zoom"
    width, height = (w, h*len(items)) if vertical else (w*len(items), h)
    image = Image.new("RGBA", (width+8, height+8))
    box(image, (0, 0, width+7, height+7), WHITE, "#d8e1ee", 9)
    for i, name in enumerate(items):
        x, y = (4, 4+h*i) if vertical else (4+w*i, 4)
        chosen = name in active
        if chosen or hover == name:
            box(image, (x, y, x+w-1, y+h-1), "#e7f0ff" if chosen else TINT, radius=6)
        color = BLUE if chosen or hover == name else TEXT
        if group == "camera":
            label(image, x+w//2, y+h//2, name, color, 12, chosen, "center")
        else:
            symbol(image, x+w//2, y+h//2, name, color, 17)
    return image


def tcp_axes(offsets):
    """Draw projected positive TCP axes with bounded lengths and a white outline."""
    image = Image.new("RGBA", (336, 336))
    origin = np.array([168., 168.])
    for i in np.argsort(np.linalg.norm(offsets, axis=1))[::-1]:
        length = np.linalg.norm(offsets[i])
        if length < 5:
            continue
        axis = offsets[i] / length
        tip = origin + axis * min(146., 2 * length)
        side = np.array([-axis[1], axis[0]])
        head = min(22., length)
        for color, width, extra in ((WHITE, 10, 3), (AXES[i], 6, 0)):
            base = tip - axis * (head + extra)
            edge = side * (head * .45 + extra)
            line(image, (*origin, *(tip - axis * head * .6)), color, width)
            ImageDraw.Draw(image).polygon([tuple(tip + axis * extra * 2), tuple(base+edge), tuple(base-edge)], color)
    dot(image, 168, 168, WHITE, 8)
    dot(image, 168, 168, INK, 5)
    return image.resize((168, 168), Image.Resampling.LANCZOS)


def compass(azimuth, elevation):
    """Project base axes onto the image plane using MuJoCo camera angles."""
    a, e = math.radians(azimuth), math.radians(elevation)
    xs = (math.sin(a), -math.cos(a), 0)
    ys = (math.cos(a)*math.sin(e), math.sin(a)*math.sin(e), -math.cos(e))
    image = Image.new("RGBA", (76, 76))
    for i, color in enumerate(AXES):
        x, y = round(38+26*xs[i]), round(38+26*ys[i])
        line(image, (38, 38, x, y), color, 2)
        dot(image, x, y, color, 7)
        label(image, x, y, "XYZ"[i], WHITE, 9, True, "center")
    return image


@lru_cache(maxsize=24)
def status(state):
    """Show an operator-facing translation alongside the exact control-node status."""
    normal = state in ("READY", "READ ONLY", "TARGET CHECKED", "ENABLED")
    error = state not in STATES or state.endswith(" STEP") or state in (
        "REPLAY GRIP", "STALE / FROZEN", "NO FEEDBACK", "COLLISION", "SINGULARITY",
        "CHECK ROBOT", "CHECK MODE", "CHECK PAYLOAD",
        "STOP TIMEOUT", "STOP MOTION", "STOP REPLY", "STOP NOT IDLE", "DISABLE REPLY",
        "COMMAND LOST", "VERIFY DISABLE", "FEEDBACK GAP",
        "QUEUE PAUSED", "ROBOT ALARM", "ROBOT COLLISION", "CHECK FRAME",
        "ALARM DETAILS", "ALARM ONSITE", "CHECK SAFETY", "CLEAR FAILED", "CHECK ALARM",
        "SERVO TIMEOUT", "FK MISMATCH", "MODEL CONTACT", "TIMING FAULT",
    )
    warning = state.endswith(" LIMIT") or state in (
        "NO GAMEPAD", "FOCUS WINDOW", "ADJUST POSE", "BACKDRIVE", "WAIT STILL", "NO JOINT ESTIMATE")
    color = GREEN if normal else RED if error else AMBER if warning else BLUE
    desc = STATES.get(state, "控制受限")
    w = 64 + glyphs(desc, 14, True).width + glyphs(state, 12, False).width
    image = Image.new("RGBA", (w, 42))
    box(image, (0, 0, w-1, 41), WHITE, "#d6dfeb", 10)
    dot(image, 20, 21, color)
    label(image, 34, 21, desc, color, 14, True)
    label(image, w-16, 21, state, MUTED, 12, align="right")
    return image


def footer(layout, mode, state, details, age):
    """Keep connection health, relevant shortcuts and exit guidance visible."""
    image = Image.new("RGB", (layout.width, layout.footer), WHITE)
    mid = image.height//2
    line(image, (0, 0, layout.width, 0))
    ok = state not in ("STALE / FROZEN", "NO FEEDBACK", "WAIT FEEDBACK") and age < 0.25
    dot(image, 24, mid, "#e5f9f4" if ok else "#fce7e5", 8)
    dot(image, 24, mid, GREEN if ok else RED, 3)
    text = "MuJoCo 仿真" if mode == "sim" else "实机反馈"
    if ok and details:
        text += "   " + details.get("rate_hz", "—") + " Hz"
    elif not ok:
        text += " · 等待数据"
    label(image, 41, mid, text, TEXT, 12)
    if mode != "sim" and ok:
        label(image, 205, mid, f"距接收 {age*1000:.0f} ms", MUTED, 12)
        label(image, 332, mid, "User / Tool   " + details.get("user", "—") +
              " / " + details.get("tool", "—"), MUTED, 12)
    if ok and details.get("expected_payload") and layout.width >= 1200:
        label(image, 462, mid-8, "配置 kg/mm  " + details["expected_payload"], TEXT, 11)
        label(image, 462, mid+8, "回读 kg/mm  " + details.get("payload", "—"), BLUE, 11)
    msg = {"sim": "仿真操作不会驱动实机", "preview": "仅预检，不发送实机指令",
           "feedback": "只读模式，手柄仅控制视图", "live": "松开 LB 停止发送运动点  ·  B 下使能"}[mode]
    if mode == "live" and state == "MENU+A TO ARM":
        msg = "使能前请核实工作区、限位余量与急停"
        if details.get("last_fault"):
            reason = STATES.get(details["last_fault"], details["last_fault"])
            msg = f"上次停止 · {reason}    请核实后再使能"
    if mode == "live" and state == "ADJUST POSE":
        msg = "仍处于使能状态  ·  松开 LB，确认停稳后单按 B 下使能"
    if mode == "live" and (state.endswith(" LIMIT") or state == "NO JOINT ESTIMATE"):
        msg = "松开 LB  ·  核实停稳后换方向"
    if mode == "live" and state == "NO GAMEPAD":
        msg = "核实使能状态  ·  输入恢复后松开 LB"
    if mode == "live" and state == "HOLD POSE":
        msg = "持续发送固定目标  ·  松开 LB 请求停止"
    if mode == "live" and state in ("TEACH GRIP", "TEACH RECORDING"):
        msg = "LB + LT 张开  ·  LB + RT 闭合  ·  " + ("View 保存" if state == "TEACH RECORDING" else "Menu + View 录制")
    if mode == "live" and state == "BACKDRIVE":
        msg = "现场退出示教后等待停稳"
    if mode == "live" and state == "WAIT STILL":
        msg = "松开按键和扳机  ·  等待连续静止反馈"
    if mode == "live" and state == "B TO DISABLE":
        msg = "确认停稳且无外力  ·  松开全部按键后单按 B"
    if mode == "live" and state in ("NO FEEDBACK", "STALE / FROZEN", "WAIT FEEDBACK"):
        msg = "等待实测反馈  ·  请在现场核实机械臂状态"
    if mode == "live" and state in ("COMMAND LOST", "VERIFY DISABLE"):
        msg = "手柄无法下使能  ·  请现场处理并核实控制柜状态"
    if mode == "live" and state == "DISABLE REPLY":
        msg = "下使能未获确认  ·  请检查现场控制柜"
    if mode == "live" and state in ("ALARM DETAILS", "ALARM ONSITE", "CHECK SAFETY", "CLEAR FAILED", "CHECK ALARM"):
        msg = "请核对控制柜，排除报警原因后再操作"
    if mode == "live" and state in ("ALARM READY", "ALARM RELEASE", "HOLD MENU+L3", "ALARM CHECK", "ALARM STABILIZING"):
        msg = "确认停稳、无人、无外力、无其他控制端"
    if mode == "live" and state in ("ALARM WAIT", "CLEARING"):
        msg = "请勿操作，等待反馈确认"
    label(image, layout.width-196, mid, msg, RED if mode == "live" else TEXT, 12, align="right")
    line(image, (layout.width-178, mid-9, layout.width-178, mid+9))
    label(image, layout.width-21, mid, "Menu + B   长按 2 秒退出", TEXT, 12, align="right")
    return image
