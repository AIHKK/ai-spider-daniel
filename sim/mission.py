# -*- coding: utf-8 -*-
"""障碍赛道任务: 三级台阶坡(6°/9°/12°) -> 下坡回地面 -> 直角左转 -> 掉头 -> 小跳

赛道在 spider.xml 的基础上运行时插入, 机器人按"位置 + 朝向闭环"依次完成:

  1 走到坡道起点 -> 2 爬上 6° 小坡 -> 3 爬上 9° 中坡 -> 4 爬上 12° 大坡
  5 下坡回到地面 -> 6 走到平地 -> 7 直角左转 90° -> 8 直行一段
  9 掉头 180° -> 10 小跳 (转弯/掉头/起跳都在平地上)

用法:
  python mission.py                 # 开中文窗口看完整任务
  python mission.py --no-view       # 只跑数值, 打印每一段结果(快)
  python mission.py --step 22 --freq 1.8

注意: 转向靠"左右腿步幅差"实现, 用的是仿真里的真实朝向做闭环,
      真机上要加 IMU(或视觉)才能照搬。
"""
import argparse
import json
import math
import os
import time

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "spider.xml")

LEGS = ["fl", "fr", "rl", "rr"]
LEFT = {"fl", "rl"}
PHASE = {"fl": 0.0, "rr": 0.0, "fr": math.pi, "rl": math.pi}

# 赛道: 连续爬升的三级台阶坡(只上不下), 每个坡顶是平台, 下一坡从平台起步
# (angle°, 坡面长, 坡顶平台长)
RAMP_SPEC = [(6.0, 0.34, 0.15),    # 小坡
             (9.0, 0.34, 0.15),    # 中坡
             (12.0, 0.36, 0.15)]   # 大坡
FIRST_RAMP_X = 0.55
DN_ANGLE = 10.0          # 下坡角度(比上坡缓, 开环步态下坡容易冲)


def layout():
    """算出每个坡的起点/高度/终点, 保证坡与平台严丝合缝"""
    ramps = []
    x, z = FIRST_RAMP_X, 0.0
    for up_a, up_l, top_l in RAMP_SPEC:
        ua = math.radians(up_a)
        h = up_l * math.sin(ua)
        up_lc = up_l * math.cos(ua)
        ramps.append({"x0": x, "z0": z, "up_a": up_a, "up_l": up_l,
                      "top_l": top_l, "h": h, "up_lc": up_lc,
                      "z1": z + h, "end": x + up_lc + top_l})
        x, z = ramps[-1]["end"], z + h
    # 最后从最高平台一路下坡回地面
    da = math.radians(DN_ANGLE)
    dn_len = z / math.sin(da)
    dn_lc = dn_len * math.cos(da)
    ramps.append({"x0": x, "z0": z, "down": True, "dn_a": DN_ANGLE,
                  "dn_len": dn_len, "dn_lc": dn_lc, "end": x + dn_lc})
    return ramps


RAMPS = layout()


def mission_steps():
    names = ["小坡", "中坡", "大坡"]
    steps = [("走到坡道起点", "go_x", RAMPS[0]["x0"])]
    for i, r in enumerate(RAMPS[:3]):
        # 按绝对 x 判断, 保证一定爬完坡、站上平台, 而不是在坡面上转弯
        steps.append(("爬上 %g° %s" % (r["up_a"], names[i]), "go_x", r["end"]))
    steps += [
        ("走下坡回地面", "go_x", RAMPS[3]["end"]),
        ("走到平地", "go_x", RAMPS[3]["end"] + 0.35),
        ("直角左转 90°", "turn", 90.0),
        ("直行一段", "walk", 0.30),
        ("掉头 180°", "turn", 180.0),
        ("最后一段", "walk", 0.25),
        ("原地小跳", "jump", 0.0),
    ]
    return steps


MISSION = mission_steps()

# 小跳关键帧: (持续秒, 膝盖角°, 髋角°)
JUMP_KEYS = [(0.32, 62.0, 0.0), (0.20, 2.0, 0.0),
             (0.16, 40.0, 0.0), (0.30, 15.0, 0.0)]


def ramp_xml():
    """生成三级台阶坡(实心厚块, 薄板会被腿穿透), 插入 spider.xml 的 worldbody"""
    out = ['    <!-- ===== 赛道: 三级台阶坡 ===== -->']
    TR = 0.05                      # 坡体半厚(实心, 防穿透)
    for i, r in enumerate(RAMPS, 1):
        x0, z0, z1 = r["x0"], r["z0"], r.get("z1", 0.0)
        if r.get("down"):                   # 下坡: 从平台高度斜着落到地面
            a = math.radians(r["dn_a"])
            out.append('    <geom name="r_dn" type="box" size="%.4f 0.30 %.3f" '
                       'pos="%.4f 0 %.4f" euler="0 %.1f 0" friction="1.8 0.02 0.002" '
                       'rgba="0.30 0.62 0.45 1"/>'
                       % (r["dn_len"] / 2, TR, x0 + r["dn_lc"] / 2 - TR * math.sin(a),
                          z0 / 2 - TR * math.cos(a), r["dn_a"]))
            continue
        if "up_a" in r:                     # 上坡
            ua, h = r["up_a"], r["h"]
            out.append('    <geom name="r%d_up" type="box" size="%.4f 0.30 %.3f" '
                       'pos="%.4f 0 %.4f" euler="0 %.1f 0" friction="1.8 0.02 0.002" '
                       'rgba="0.30 0.62 0.45 1"/>'
                       % (i, r["up_l"] / 2, TR, x0 + r["up_lc"] / 2,
                          z0 + h / 2 - TR * math.cos(math.radians(ua)), -ua))
            px = x0 + r["up_lc"]
        else:
            px = x0
        # 平台: 往下做厚, 一直落到地面以下, 避免悬空和穿透
        yw = 0.30
        tp = max(0.03, (z1 + 0.02) / 2)
        out.append('    <geom name="r%d_top" type="box" size="%.4f %.2f %.3f" '
                   'pos="%.4f 0 %.4f" friction="1.8 0.02 0.002" '
                   'rgba="0.32 0.55 0.42 1"/>'
                   % (i, r["top_l"] / 2, yw, tp, px + r["top_l"] / 2, z1 - tp))
    return "\n".join(out) + "\n"


def build_model():
    xml = open(MODEL_PATH, "r", encoding="utf-8").read()
    xml = xml.replace("<worldbody>", "<worldbody>\n" + ramp_xml(), 1)
    return mujoco.MjModel.from_xml_string(xml)


def ids(m):
    hip, knee, hip_q, knee_q = [], [], [], []
    for leg in LEGS:
        hip.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_hip_m"))
        knee.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, leg + "_knee_m"))
        hip_q.append(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_hip_j")])
        knee_q.append(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, leg + "_knee_j")])
    return hip, knee, hip_q, knee_q


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(data):
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, data.qpos[3:7].copy())
    return math.atan2(rot[3], rot[0])


def main():
    ap = argparse.ArgumentParser(description="障碍赛道任务")
    ap.add_argument("--step", type=float, default=20.0)
    ap.add_argument("--lift", type=float, default=26.0)
    ap.add_argument("--freq", type=float, default=1.8)
    ap.add_argument("--knee", type=float, default=15.0)
    ap.add_argument("--no-view", action="store_true")
    ap.add_argument("--chunk", type=int, default=0, help="每帧物理步数(默认看窗口 5, 纯数值 20)")
    ap.add_argument("--phase-timeout", type=float, default=30.0)
    args = ap.parse_args()

    p = dict(step=args.step, lift=args.lift, freq=args.freq, knee=args.knee)

    model = build_model()
    data = mujoco.MjData(model)
    hip_id, knee_id, hip_q, knee_q = ids(model)
    for i in range(4):
        data.qpos[knee_q[i]] = math.radians(p["knee"])
        data.ctrl[knee_id[i]] = math.radians(p["knee"])
    mujoco.mj_forward(model, data)

    renderer = cam = None
    if not args.no_view:
        renderer = mujoco.Renderer(model, 360, 480)
        cam = mujoco.MjvCamera()
        cam.distance, cam.elevation, cam.azimuth = 0.42, -24, 130
        cv2.namedWindow("障碍赛道 · 四足蜘蛛", cv2.WINDOW_AUTOSIZE)

    dt = model.opt.timestep
    t = 0.0
    phase_i = 0
    phase_t0 = 0.0
    phase_x0 = float(data.qpos[0])
    path = 0.0              # 水平走过的路程(掉头后 x 会变小, 所以按路程算)
    phase_path0 = 0.0
    base_yaw = yaw_of(data)
    target_yaw = base_yaw
    jump_t = -1.0
    jump_base = p["knee"]
    jump_z0 = 0.0
    jump_zmax = 0.0
    # 姿态保护/恢复
    recover = ""            # "" 正常 | "settle" 先停稳 | "align" 原地对正
    recover_t0 = 0.0
    gait_t = 0.0            # 步态相位时间(暂停时冻结, 恢复后接着走)
    prog_t = 0.0
    prog_v = 0.0
    soft_step = 1.0
    stopped = False

    def knee_at(kk):
        acc = 0.0
        for dur, kdeg, hdeg in JUMP_KEYS:
            if kk <= acc + dur:
                return kdeg, hdeg
            acc += dur
        return p["knee"], 0.0

    while phase_i < len(MISSION):
        name, kind, target = MISSION[phase_i]
        x, y, z = float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])
        yaw = yaw_of(data)
        elapsed = t - phase_t0

        # ---- 判断本段是否完成 ----
        done = False
        if kind == "walk":
            done = (path - phase_path0) >= target
        elif kind == "go_x":
            done = x >= target
        elif kind == "turn":
            done = abs(wrap(target_yaw - yaw)) < math.radians(6.0)
        elif kind == "jump":
            done = jump_t >= sum(k[0] for k in JUMP_KEYS)
        if elapsed > args.phase_timeout:
            print("[超时] 第%d段《%s》卡住了: x=%.2f z=%.3f 倾角未知, 任务中止"
                  % (phase_i + 1, name, x, z))
            stopped = True
            break

        if done:
            print("[完成] %-14s x=%.2f y=%.2f z=%.3f 用时 %.1fs"
                  % (name, x, y, z, elapsed))
            if kind == "jump":
                print("       起跳高度 +%.1f mm" % ((jump_zmax - jump_z0) * 1000.0))
            phase_i += 1
            phase_t0 = t
            phase_x0 = x
            phase_path0 = path
            base_yaw = yaw
            target_yaw = yaw
            jump_t = -1.0
            if phase_i < len(MISSION):
                nk = MISSION[phase_i]
                print("   -> 下一段: %s" % nk[0])
                if nk[1] == "turn":
                    target_yaw = yaw + math.radians(nk[2])
            continue

        # ---- 姿态安全: 快翻了就停下, 重新对正再走 ----
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, data.qpos[3:7].copy())
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[8])))))

        if kind in ("walk", "go_x"):
            stall = (t - prog_t > 2.0 and path - prog_v < 0.02)
            if stall:
                prog_t, prog_v = t, path
            if recover == "" and (tilt > 28.0 or stall):
                recover, recover_t0 = "settle", t
                print("   [保护] %s 倾角 %.0f°, 停下重新对正" % (name, tilt))
            elif recover == "settle" and t - recover_t0 > 0.5:
                recover, recover_t0 = "align", t
            elif recover == "align":
                if abs(wrap(target_yaw - yaw)) < math.radians(8.0) or t - recover_t0 > 5.0:
                    recover, recover_t0 = "", t
                    soft_step = 0.7

        # ---- 计算本帧关节目标 ----
        fwd = 1.0
        turn = 0.0
        if recover == "settle":
            fwd = 0.0                       # 四腿踩住不动
        elif recover == "align":
            fwd = 0.0
            err = wrap(target_yaw - yaw)
            turn = max(-1.0, min(1.0, 2.5 * err))
        elif kind == "turn":
            fwd = 0.0
            err = wrap(target_yaw - yaw)
            turn = max(-1.0, min(1.0, 2.0 * err))
        elif kind == "walk":
            err = wrap(target_yaw - yaw)
            if abs(err) > math.radians(2.0):
                turn = max(-1.0, min(1.0, 1.5 * err))

        # 倾角越大步幅越小(主动降速, 防止冲坡/侧翻); 恢复后先小步
        step_now = p["step"] * soft_step
        if tilt > 14.0:
            step_now *= max(0.5, 1.0 - (tilt - 14.0) / 30.0)
        if soft_step < 1.0:
            soft_step = min(1.0, soft_step + 0.01)

        w = 2.0 * math.pi * p["freq"]
        for k, leg in enumerate(LEGS):
            s = math.sin(w * gait_t + PHASE[leg])
            c = math.cos(w * gait_t + PHASE[leg])
            if kind == "jump":
                if jump_t < 0:
                    jump_t = 0.0
                    jump_z0 = z
                    jump_zmax = z
                kdeg, hdeg = knee_at(jump_t)
                data.ctrl[hip_id[k]] = math.radians(hdeg)
                data.ctrl[knee_id[k]] = math.radians(kdeg)
                continue
            if fwd == 0.0 and turn == 0.0:          # 停稳: 保持站立姿态
                data.ctrl[hip_id[k]] = 0.0
                data.ctrl[knee_id[k]] = math.radians(p["knee"])
                continue
            amp = step_now * (fwd - 0.8 * turn) if leg in LEFT else \
                  step_now * (fwd + 0.8 * turn)
            data.ctrl[hip_id[k]] = math.radians(amp * s)
            # 抬腿始终按对角相位(小跑): 转弯时支撑腿才是一对对角腿, 不会翻
            data.ctrl[knee_id[k]] = math.radians(p["knee"] + p["lift"] * max(0.0, c))

        # ---- 推进物理 ----
        steps = args.chunk or (5 if not args.no_view else 20)
        for _ in range(steps):
            ox, oy = float(data.qpos[0]), float(data.qpos[1])
            mujoco.mj_step(model, data)
            t += dt
            if recover != "settle":      # 停稳时冻结相位, 对正时需要迈步
                gait_t += dt
            path += math.hypot(float(data.qpos[0]) - ox, float(data.qpos[1]) - oy)
            if kind == "jump" and jump_t >= 0:
                jump_t += dt
                if float(data.qpos[2]) > jump_zmax:
                    jump_zmax = float(data.qpos[2])
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, data.qpos[3:7].copy())
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[8])))))
            if data.qpos[2] < 0.028 or tilt > 60.0:
                print("[摔倒] 第%d段《%s》在 x=%.2f y=%.2f 处翻了 (倾角 %.0f°)"
                      % (phase_i + 1, name, float(data.qpos[0]),
                         float(data.qpos[1]), tilt))
                stopped = True
                break
        if stopped:
            break

        # ---- 画面 ----
        if renderer is not None:
            cam.lookat[:] = [float(data.qpos[0]), float(data.qpos[1]),
                             max(0.04, float(data.qpos[2]))]
            renderer.update_scene(data, camera=cam)
            img = renderer.render()
            img = cv2.resize(img, (960, 720))
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            import view_cn
            img = view_cn.draw_hud(img, [
                ("障碍赛道 · 四足蜘蛛", (255, 255, 255)),
                ("第 %d/%d 段: %s" % (phase_i + 1, len(MISSION), name), (150, 230, 255)),
                ("高度 %.0f mm    速度参数 %.0f° / %.1f Hz" % (z * 1000, p["step"], p["freq"]),
                 (200, 205, 215)),
            ], 14, 14)
            cv2.imshow("障碍赛道 · 四足蜘蛛", img)
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                stopped = True
                break

    # ---- 结果 ----
    print("-" * 52)
    if not stopped and phase_i >= len(MISSION):
        print("全部任务完成! 最终位置 x=%.2f y=%.2f" %
              (float(data.qpos[0]), float(data.qpos[1])))
    else:
        print("任务中止于第 %d 段" % (phase_i + 1))

    if renderer is not None:
        renderer.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
