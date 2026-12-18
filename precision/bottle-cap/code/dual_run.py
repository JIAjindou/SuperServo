"""Dual-arm XYZ/yaw ROUTE. Each arm runs its own synchronized timeline."""

import numpy as np

from cap_route import DT, Robot, parse
from dual_plant import DualPlant


class Dual:
    def __init__(self):
        self.plant = DualPlant()
        self.jaws = np.full(2, 255.0)
        self.arms = [
            Robot(self.plant.encoders(i), np.array([0.0, y, 0.0]))
            for i, y in enumerate((-0.32, 0.32))
        ]

    def compile(self, text):
        inputs = [[], []]
        for line in text.splitlines():
            if not line.strip():
                continue
            side, _, row = line.strip().partition(" ")
            if side not in ("L", "R"):
                raise ValueError("Start each line with L or R")
            inputs["LR".index(side)].append(row)
        if not any(inputs):
            raise ValueError("Empty route")
        plans = []
        for i, robot in enumerate(self.arms):
            rows = parse("\n".join(inputs[i])) if inputs[i] else []
            q = self.plant.encoders(i)[0]
            try:
                if rows:
                    plans.append(robot.compile(rows, q))
                else:
                    zero = np.zeros(3)
                    ref = (0, robot.start[:3], zero, zero, robot.start[3], 0, 0, robot.opening)
                    plans.append([(ref, q[:7], np.zeros(7), np.zeros(7))])
            except ValueError as exc:
                raise ValueError("LR"[i] + ": " + str(exc)) from exc
        a, b = plans
        return [(a[min(k, len(a) - 1)], b[min(k, len(b) - 1)]) for k in range(max(len(a), len(b)))]

    def step(self, samples):
        commands = [
            robot.command(self.plant.encoders(i), samples[i]) for i, robot in enumerate(self.arms)
        ]
        # Slew the jaw targets over 0.35 s to reduce impact during closure.
        for i, (tau, target) in enumerate(commands):
            self.jaws[i] += np.clip(target - self.jaws[i], -255 * DT / 0.35, 255 * DT / 0.35)
            commands[i] = (tau, self.jaws[i])
        self.plant.step(commands)
        for i, robot in enumerate(self.arms):
            robot.observe(self.plant.encoders(i))
