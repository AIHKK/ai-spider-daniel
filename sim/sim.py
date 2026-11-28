# -*- coding: utf-8 -*-
"""MuJoCo 四足蜘蛛入门仿真: 正弦步态 + 可视化 + 指标

模型尺寸按 3MF 打印件实测: 机身 75x66x10, 髋到膝 39mm, 膝到脚 58mm, 约 0.34 kg

用法:
  python sim.py                          # 默认参数, 开窗口看它走
  python sim.py --params best_params.json # 载入 CMA-ES 优化出来的参数
  python sim.py --no-view --seconds 8     # 无窗口, 只打印走了多远
  python sim.py --step 20 --lift 32 --freq 1.6 --knee 15

参数含义(和真机固件里的 p step/lift/period 一一对应):
  step  髋关节前后摆幅(度)      -> 步幅
  lift  摆动腿抬起角度(度)      -> 抬腿高度
  freq  步频(Hz)                -> 周期 = 1/freq
  knee  站立时膝盖基础角(度)
"""
import argparse
import json
import math
import os
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "spider.xml")

LEGS = ["fl", "fr", "rl", "rr"]
# 对角小跑: 左前+右后 同相, 右前+左后 反相
PHASE = {"fl": 0.0, "rr": 0.0, "fr": math.pi, "rl": math.pi}

DEFAULT = {"step": 18.0, "lift": 25.0, "freq": 1.4, "knee": 15.0}

_model = None


def get_model():
    global _model
    if _model is None:
        _model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    return _model


def _ids():
    m = get_model()
    hip, knee, hip_q, knee_q = [], [], [], []
    for leg in LEGS:
        hip.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_hip_m"))
        knee.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_knee_m"))
        jh = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_hip_j")
        jk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_knee_j")
        hip_q.append(m.jnt_qposadr[jh])
        knee_q.append(m.jnt_qposadr[jk])
    return hip, knee, hip_q, knee_q


def simulate(step=16.0, lift=28.0, freq=1.4, knee=12.0,
             seconds=6.0, view=False):
    """跑一次仿真, 返回 {score, x, y, z, tilt, fell, t}"""
    model = get_model()
    data = mujoco.MjData(model)
    hip_id, knee_id, hip_q, knee_q = _ids()

    # 初始站姿: 膝盖给一个基础弯曲
    for i in range(4):
        data.qpos[hip_q[i]] = 0.0
        data.qpos[knee_q[i]] = math.radians(knee)
        data.ctrl[hip_id[i]] = 0.0
        data.ctrl[knee_id[i]] = math.radians(knee)
    mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    n = int(seconds / dt)

    viewer = None
    if view:
        import mujoco.viewer as mjv
        viewer = mjv.launch_passive(model, data)
        viewer.cam.distance = 0.5
        viewer.cam.elevation = -25
        viewer.cam.azimuth = 120
        viewer.cam.lookat[:] = [0, 0, 0.05]

    t0 = time.perf_counter()
    fell = False
    i = 0
    while i < n:
        t = i * dt
        w = 2.0 * math.pi * freq
        # 起步 0.3 秒渐入, 避免瞬间抖动
        ramp = min(1.0, t / 0.3)
        for k, leg in enumerate(LEGS):
            ph = PHASE[leg]
            swing = math.sin(w * t + ph)          # 髋部前后摆动
            rising = math.cos(w * t + ph)         # >0 时该腿向前摆 -> 抬腿
            data.ctrl[hip_id[k]] = math.radians(step * ramp * swing)
            data.ctrl[knee_id[k]] = math.radians(knee + lift * ramp * max(0.0, rising))
        mujoco.mj_step(model, data)
        i += 1

        if data.qpos[2] < 0.032:                  # 身体塌了(正常站立约 0.072 m)
            fell = True
            break

        if viewer is not None:
            if not viewer.is_running():
                break
            if i % 2 == 0:
                viewer.sync()
            lag = t0 + i * dt - time.perf_counter()
            if lag > 0:
                time.sleep(lag)

    x, y, z = float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, data.qpos[3:7].copy())
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[8])))))

    # 奖励: 往前走 - 少横漂 - 身体别歪
    score = x - 2.0 * abs(y) - 0.02 * tilt
    if fell:
        score -= 1.0

    if viewer is not None:
        # 跑完先别关窗口, 方便观察
        print("仿真结束, 关闭 3D 窗口即可退出")
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.02)
        viewer.close()

    return {"score": score, "x": x, "y": y, "z": z, "tilt": tilt,
            "fell": fell, "t": i * dt}


def main():
    ap = argparse.ArgumentParser(description="MuJoCo 四足蜘蛛步态仿真")
    ap.add_argument("--params", help="参数 JSON(optimize.py 生成)")
    ap.add_argument("--step", type=float, default=DEFAULT["step"])
    ap.add_argument("--lift", type=float, default=DEFAULT["lift"])
    ap.add_argument("--freq", type=float, default=DEFAULT["freq"])
    ap.add_argument("--knee", type=float, default=DEFAULT["knee"])
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--no-view", action="store_true", help="不开窗口")
    args = ap.parse_args()

    p = dict(step=args.step, lift=args.lift, freq=args.freq, knee=args.knee)
    if args.params:
        with open(args.params, "r", encoding="utf-8") as f:
            d = json.load(f)
        p.update(d.get("params", d))
        print("已载入参数:", p)

    r = simulate(view=not args.no_view, seconds=args.seconds, **p)
    print("-" * 46)
    print("参数      step=%.1f  lift=%.1f  freq=%.2f  knee=%.1f" %
          (p["step"], p["lift"], p["freq"], p["knee"]))
    print("前进距离  x=%.3f m   y=%.3f m   用时 %.1f s" % (r["x"], r["y"], r["t"]))
    print("身体高度  z=%.3f m    倾角 %.1f°   摔倒=%s" %
          (r["z"], r["tilt"], "是" if r["fell"] else "否"))
    print("评分      %.3f" % r["score"])


if __name__ == "__main__":
    main()
