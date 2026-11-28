# -*- coding: utf-8 -*-
"""全中文界面的四足蜘蛛仿真窗口

和 sim.py 用同一套步态控制, 只是把 3D 画面用 MuJoCo 离屏渲染出来,
再用 OpenCV 窗口显示, 所以界面上的文字全部是中文。

操作:
  空格  暂停 / 继续        R  重新开始
  A / D 左右转视角         W / S 抬高/压低视角
  + / - 拉近 / 拉远         Q  退出
"""
import argparse
import json
import math
import os
import time

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "spider.xml")

LEGS = ["fl", "fr", "rl", "rr"]
PHASE = {"fl": 0.0, "rr": 0.0, "fr": math.pi, "rl": math.pi}
DEFAULT = {"step": 18.0, "lift": 25.0, "freq": 1.4, "knee": 15.0}

W, H = 480, 360          # 渲染分辨率(显示时放大 2 倍)
SCALE = 2
FONT_PATHS = [r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\simhei.ttf",
              "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"]

_fonts = {}


def font(size):
    if size not in _fonts:
        f = None
        for p in FONT_PATHS:
            if os.path.exists(p):
                f = ImageFont.truetype(p, size)
                break
        _fonts[size] = f or ImageFont.load_default()
    return _fonts[size]


def draw_hud(img, lines, x, y, pad=12, line_h=26, size=17):
    """在 BGR 图上画半透明黑底 + 中文文字"""
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil, "RGBA")
    f = font(size)
    w = 0
    for text, _ in lines:
        box = d.textbbox((0, 0), text, font=f)
        w = max(w, box[2] - box[0])
    h = line_h * len(lines) + pad * 2
    d.rounded_rectangle([x, y, x + w + pad * 2, y + h], radius=8,
                        fill=(10, 12, 16, 175))
    for i, (text, color) in enumerate(lines):
        d.text((x + pad, y + pad + i * line_h), text, font=f, fill=color)
    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


def ids(m):
    hip, knee, hip_q, knee_q = [], [], [], []
    for leg in LEGS:
        hip.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_hip_m"))
        knee.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_knee_m"))
        jh = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_hip_j")
        jk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_knee_j")
        hip_q.append(m.jnt_qposadr[jh])
        knee_q.append(m.jnt_qposadr[jk])
    return hip, knee, hip_q, knee_q


def main():
    ap = argparse.ArgumentParser(description="四足蜘蛛仿真(中文界面)")
    ap.add_argument("--params", help="参数 JSON(optimize.py 生成)")
    ap.add_argument("--step", type=float, default=DEFAULT["step"])
    ap.add_argument("--lift", type=float, default=DEFAULT["lift"])
    ap.add_argument("--freq", type=float, default=DEFAULT["freq"])
    ap.add_argument("--knee", type=float, default=DEFAULT["knee"])
    args = ap.parse_args()

    p = dict(step=args.step, lift=args.lift, freq=args.freq, knee=args.knee)
    if args.params:
        with open(args.params, "r", encoding="utf-8") as f:
            d = json.load(f)
        p.update(d.get("params", d))

    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)
    hip_id, knee_id, hip_q, knee_q = ids(model)
    dt = model.opt.timestep

    try:
        renderer = mujoco.Renderer(model, H, W)
    except Exception as e:  # noqa: BLE001
        print("无法创建 3D 渲染器:", e)
        print("改用无窗口版本: python sim.py --no-view")
        return

    cam = mujoco.MjvCamera()
    cam.distance = 0.36
    cam.elevation = -22
    cam.azimuth = 120

    def reset():
        d = mujoco.MjData(model)
        for i in range(4):
            d.qpos[hip_q[i]] = 0.0
            d.qpos[knee_q[i]] = math.radians(p["knee"])
            d.ctrl[hip_id[i]] = 0.0
            d.ctrl[knee_id[i]] = math.radians(p["knee"])
        mujoco.mj_forward(model, d)
        return d

    data = reset()
    t = 0.0
    paused = False
    fell = False
    x0 = float(data.qpos[0])
    steps_per_frame = 8                    # 16 ms 仿真/帧
    cv2.namedWindow("四足蜘蛛仿真", cv2.WINDOW_AUTOSIZE)

    while True:
        # ---- 键盘 ----
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord(" "):
            paused = not paused
        elif key in (ord("r"), ord("R")):
            data = reset()
            t, fell, x0 = 0.0, False, float(data.qpos[0])
        elif key in (ord("a"), ord("A")):
            cam.azimuth -= 8
        elif key in (ord("d"), ord("D")):
            cam.azimuth += 8
        elif key in (ord("w"), ord("W")):
            cam.elevation = min(-5, cam.elevation + 5)
        elif key in (ord("s"), ord("S")):
            cam.elevation = max(-80, cam.elevation - 5)
        elif key in (ord("+"), ord("=")):
            cam.distance = max(0.15, cam.distance - 0.03)
        elif key in (ord("-"), ord("_")):
            cam.distance = min(1.5, cam.distance + 0.03)

        # ---- 物理 ----
        if not paused and not fell:
            for _ in range(steps_per_frame):
                w = 2.0 * math.pi * p["freq"]
                ramp = min(1.0, t / 0.3)
                for k, leg in enumerate(LEGS):
                    ph = PHASE[leg]
                    data.ctrl[hip_id[k]] = math.radians(
                        p["step"] * ramp * math.sin(w * t + ph))
                    data.ctrl[knee_id[k]] = math.radians(
                        p["knee"] + p["lift"] * ramp * max(0.0, math.cos(w * t + ph)))
                mujoco.mj_step(model, data)
                t += dt
                if data.qpos[2] < 0.032:
                    fell = True
                    break

        # ---- 指标 ----
        x, y, z = float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, data.qpos[3:7].copy())
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[8])))))
        speed = (x - x0) / t * 100.0 if t > 0.2 else 0.0

        # ---- 渲染 ----
        cam.lookat[:] = [x, y, 0.055]
        renderer.update_scene(data, camera=cam)
        frame = renderer.render()
        frame = cv2.resize(frame, (W * SCALE, H * SCALE), interpolation=cv2.INTER_LINEAR)
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        state = "已摔倒" if fell else ("暂停" if paused else "行走中")
        color = (120, 120, 255) if fell else ((200, 200, 120) if paused else (120, 255, 160))
        lines = [
            ("四足蜘蛛仿真 · 对角小跑", (255, 255, 255)),
            ("步幅 %.0f°    抬腿 %.0f°    步频 %.2f Hz" %
             (p["step"], p["lift"], p["freq"]), (200, 205, 215)),
            ("前进 %.2f m    速度 %.1f cm/s" % (x, speed), (200, 205, 215)),
            ("机身高度 %.0f mm   倾角 %.1f°" % (z * 1000, tilt), (200, 205, 215)),
            ("状态: " + state, color),
        ]
        frame = draw_hud(frame, lines, 14, 14)
        hint = "空格 暂停 | R 重新开始 | A/D 转视角 | W/S 俯仰 | +/- 缩放 | Q 退出"
        frame = draw_hud(frame, [(hint, (190, 195, 205))], 14, H * SCALE - 44,
                         size=13, line_h=16, pad=8)
        cv2.imshow("四足蜘蛛仿真", frame)

    renderer.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
