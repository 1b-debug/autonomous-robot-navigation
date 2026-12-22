"""从公开的三组仿真记录生成 45 秒中文回放。"""
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
DATA = json.loads((HERE / "replay.json").read_bytes())
RUNS = DATA["runs"]
START, GOAL = DATA["route"]
WIDTH, HEIGHT, FPS = 1280, 720, 12
NAMES = ["NavFn + MPPI", "RRT* + MPPI", "NavFn + DWB"]
BG, PANEL, GRID = "#091b27", "#102936", "#203e4e"
TEXT, MUTE, TEAL, GOLD, BLUE = "#f2f8fc", "#b3cad6", "#5af0c4", "#ffc070", "#88c7ff"
SCALE = 78


@lru_cache(None)
def font(size):
    return ImageFont.truetype(os.environ.get("CJK_FONT", "msyh.ttc"), size)


def text(draw, x, y, value, size=22, color=TEXT, align="lm"):
    bounds = draw.textbbox((x, y), value, font=font(size), anchor=align)
    if bounds[0] < 0 or bounds[2] >= WIDTH:
        raise ValueError(value)
    draw.text((x, y), value, font=font(size), fill=color, anchor=align)


def xy(x, y):
    return round(387 + SCALE * x), round(359 - SCALE * y)


def backdrop():
    im = Image.new("RGB", (WIDTH, HEIGHT), BG)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((36, 94, 738, 626), 18, PANEL)
    for i in range(-7, 8):
        d.line([xy(i/2, -3), xy(i/2, 3)], GRID)
    for i in range(-5, 6):
        d.line([xy(-4, i/2), xy(4, i/2)], GRID)
    for name, x, y, w, h in DATA["blocks"]:
        furniture = name.startswith(("desk", "seat", "back", "files", "closet"))
        a, b = xy(x - w/2, y + h/2)
        c, e = xy(x + w/2, y - h/2)
        if furniture:
            d.rounded_rectangle((a, b, c, e), 4, "#345262", "#668394")
        else:
            d.rectangle((a, b, c, e), "#839fad")
    d.line([xy(-3.62, -2.5), xy(-2.62, -2.5)], MUTE, 3)
    for x in (-3.62, -2.62):
        d.line([xy(x, -2.43), xy(x, -2.57)], MUTE, 2)
    text(d, 144, 527, "1 米", 18, MUTE, "mm")
    text(d, 50, 47, "室内差速导航", 35)
    text(d, 295, 49, "M01   /   办公室仿真", 24, TEAL)
    text(d, 1233, 49, "开发集    ·    种子 101    ·    无注入故障    ·    固定策略", 21, MUTE, "rm")
    d.line([(39, 645), (1241, 645)], GRID, 2)
    return im


BASE = backdrop()


def distance(pose):
    return math.hypot(pose[2] - GOAL[0], pose[3] - GOAL[1])


def render(index):
    seconds = index / FPS
    intro, outro = seconds < 3, seconds >= 40.5
    i = 0 if seconds < 17 else 1 if seconds < 29 else 2
    run = RUNS[i]
    speed = (1, 1, 5)[i]
    t = min(run["duration"], max(0, (seconds - (3, 17, 29)[i]) * speed))
    poses = [p for p in run["poses"] if p[0] <= t]
    plans = [p for p in run["plans"] if p[0] <= t]
    pose = poses[-1]
    im = BASE.copy()
    d = ImageDraw.Draw(im)
    sx, sy = xy(*START[:2])
    gx, gy = xy(*GOAL[:2])
    d.ellipse((sx-7, sy-7, sx+7, sy+7), outline=TEAL, width=3)
    d.ellipse((gx-22, gy-22, gx+22, gy+22), outline=GOLD, width=3)
    d.line((gx-9, gy, gx+9, gy), GOLD, 2)
    d.line((gx, gy-9, gx, gy+9), GOLD, 2)
    text(d, sx, sy+48, "起点", 19, MUTE, "mm")
    text(d, gx, gy+48, "目标", 19, GOLD, "mm")
    if plans and len(plans[-1][1]) > 1:
        d.line([xy(*point) for point in plans[-1][1]], BLUE, 4)
    if len(poses) > 1:
        d.line([xy(p[2], p[3]) for p in poses], TEAL, 5)
    x, y = xy(pose[2], pose[3])
    yaw = pose[4]
    d.ellipse((x-17, y-17, x+17, y+17), BG, TEAL, 3)
    d.polygon([(x+r*math.cos(yaw+a), y-r*math.sin(yaw+a))
               for a, r in ((0, 24), (2.4, 12), (math.pi, 4), (-2.4, 12))], TEAL)
    text(d, 778, 121, "任务设置" if intro else "单次运行记录" if outro else
         f"0{i+1}   /   03      ·      仿真时间 {speed} 倍速", 22, TEAL)
    text(d, 778, 178, "同一目标，三组配置" if intro else "两次到达，一次未达" if outro else NAMES[i], 37)
    if intro:
        text(d, 778, 252, "起点   (−2.5, 0)      目标   (2.4, 0) 米", 23)
        text(d, 778, 310, "全局规划器  +  局部控制器", 22, MUTE)
    elif outro:
        text(d, 778, 250, "从目标计时起点至返回的仿真时间", 22, MUTE)
        text(d, 778, 308, "配置", 21, MUTE)
        text(d, 1227, 308, "耗时  /  结果", 21, MUTE, "rm")
    if intro or outro:
        for k, r in enumerate(RUNS):
            line = 371 + k * 69
            d.line((778, line-32, 1227, line-32), GRID, 2)
            text(d, 778, line, NAMES[k], 24)
            if outro:
                status = "到达" if r["reached"] else "未达"
                text(d, 1227, line, f"{r['duration']:.3f} 秒   {status}", 22, TEAL if r["reached"] else GOLD, "rm")
            else:
                text(d, 1227, line, f"0{k+1}", 23, BLUE, "rm")
        text(d, 778, 589, "运行版本   b10bee0     /     1b-debug", 19, MUTE)
        caption = ("固定限速 0.44 米/秒，观察全局路径与实际运动的差别。" if intro else
                   "每组仅一次运行。结果仅描述这个场景，不能据此判定哪组配置普遍更好。")
    else:
        text(d, 778, 246, "仿真计时", 21, MUTE)
        text(d, 1022, 246, "距目标", 21, MUTE)
        text(d, 778, 294, f"{t:.2f} 秒", 34)
        text(d, 1022, 294, f"{distance(pose):.2f} 米", 34)
        text(d, 778, 366, "直线距离随时间变化", 21, MUTE)
        for h in (0, 2.5, 5):
            yy = 522 - h * 25
            d.line((812, yy, 1223, yy), GRID, 2)
            if h != 2.5:
                text(d, 799, yy, str(h), 17, MUTE, "rm")
        graph = [(812 + p[0]/run["duration"]*411, 522 - distance(p)*25) for p in poses]
        if len(graph) > 1:
            d.line(graph, TEAL, 4)
        px, py = graph[-1]
        d.ellipse((px-5, py-5, px+5, py+5), TEAL)
        text(d, 812, 546, "0", 17, MUTE)
        text(d, 1223, 546, f"{run['duration']:.3f} 秒", 17, MUTE, "rm")
        text(d, 778, 594, "━ 仿真真值", 20, TEAL)
        text(d, 953, 594, "━ 最新全局计划" if plans else "等待计划", 20, BLUE)
        text(d, 1230, 594, f"{len(plans)} 次", 19, BLUE, "rm")
        if i == 0:
            caption = "箭头表示机器人朝向，蓝线在收到全局计划后显示。" if t < 6 else "沿办公室中间通道行驶。距离按机器人中心至目标点计算。"
        elif i == 1:
            caption = "保留 MPPI 控制器，将全局规划器切换为 RRT*。" if t < 6 else "三组使用相同的起点与目标。横轴按每次运行的时长绘制。"
        else:
            caption = ("恢复 NavFn，改用 DWB 控制器。注意时间轴已切换到五倍速。" if t < 19 else
                       "机器人已靠近目标。任务返回状态未知，按评估协议记为未达。")
    text(d, 639, 679, caption, 24, TEXT, "mm")
    d.rectangle((0, 715, round(WIDTH * (index + 1)/(45 * FPS)), 719), TEAL)
    return im


def main():
    flags = 0
    if os.name == "nt":
        import ctypes
        flags = subprocess.IDLE_PRIORITY_CLASS
        if not ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1), flags):
            raise OSError("未能设置低优先级")
    else:
        os.nice(15)
    if len(sys.argv) > 1:
        dest = Path(sys.argv[1])
        dest.mkdir(parents=True, exist_ok=True)
        for i in (0, 94, 265, 423, 539):
            render(i).resize((896, 504)).save(dest / f"{i}.png")
        return
    target = HERE / "demo.mp4"
    command = [os.getenv("FFMPEG", "ffmpeg"), "-hide_banner", "-loglevel", "error", "-n",
               "-filter_threads", "1", "-threads", "1", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "pipe:0",
               "-an", "-c:v", "libx264", "-preset", "veryfast", "-threads", "1", "-crf", "17",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(target)]
    with subprocess.Popen(command, stdin=subprocess.PIPE, creationflags=flags) as enc:
        for index in range(FPS * 45):
            enc.stdin.write(render(index).tobytes())
        enc.stdin.close()
        if enc.wait():
            raise RuntimeError("编码失败")


if __name__ == "__main__":
    main()
