# -*- coding: utf-8 -*-
"""用 CMA-ES 自动优化步态参数(step/lift/freq/knee)

  python optimize.py                 # 默认 300 次评估, 约 1 分钟
  python optimize.py --evals 600     # 多跑一会儿, 结果更好

结果保存到 best_params.json, 然后:
  python sim.py --params best_params.json
"""
import argparse
import json
import math
import os

import cma
import numpy as np

from sim import simulate

HERE = os.path.dirname(os.path.abspath(__file__))

# 参数范围: [step, lift, freq, knee]
# 上限按真机能力收紧: MG90 约 150°/s, 周期 0.5s 以上, 否则仿真出来的步态搬不回去
LOW = [5.0, 10.0, 0.5, 5.0]
HIGH = [30.0, 40.0, 2.2, 25.0]
START = [16.0, 28.0, 1.4, 12.0]
NAMES = ["step", "lift", "freq", "knee"]


def evaluate(x, seconds):
    r = simulate(step=x[0], lift=x[1], freq=x[2], knee=x[3],
                 seconds=seconds, view=False)
    # 髋关节峰值角速度 = 2*pi*f*step, 超过真机 150°/s 就扣分,
    # 这样优化出来的步态才搬得回舵机上
    hip_speed = 2.0 * math.pi * x[2] * x[0]
    over = max(0.0, hip_speed - 150.0) / 150.0
    return -(r["score"] - 0.5 * over)   # CMA-ES 求最小, 所以取负


def main():
    ap = argparse.ArgumentParser(description="CMA-ES 优化步态参数")
    ap.add_argument("--evals", type=int, default=300, help="总评估次数")
    ap.add_argument("--seconds", type=float, default=5.0, help="每次仿真时长")
    ap.add_argument("--sigma", type=float, default=4.0, help="初始探索步长")
    args = ap.parse_args()

    es = cma.CMAEvolutionStrategy(
        START, args.sigma,
        {"bounds": [LOW, HIGH], "maxfevals": args.evals, "verbose": -9})

    best_f, best_x, gen = float("inf"), START, 0
    while not es.stop():
        X = es.ask()
        F = [evaluate(x, args.seconds) for x in X]
        es.tell(X, F)
        gen += 1
        i = int(np.argmin(F))
        if F[i] < best_f:
            best_f, best_x = F[i], list(map(float, X[i]))
            print("[第%2d代] 最优评分 %.3f  " % (gen, -best_f) +
                  "  ".join("%s=%.1f" % (n, v) for n, v in zip(NAMES, best_x)))
        elif gen % 10 == 0:
            print("  第%2d代 当前最优 %.3f" % (gen, -best_f))

    params = dict(zip(NAMES, [round(v, 2) for v in best_x]))
    out = os.path.join(HERE, "best_params.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"score": round(-best_f, 3), "params": params}, f,
                  ensure_ascii=False, indent=2)

    print("-" * 46)
    print("最优评分 %.3f  参数: %s" % (-best_f, params))
    print("已保存:", out)
    print("看效果: python sim.py --params best_params.json")


if __name__ == "__main__":
    main()
