<div align="center">

<img src="docs/mark.svg" width="84" alt="SuperServo">

# SuperServo: How Can Precise System 0 Empower System 2 for Robotics?

*Can a robot do more with the same foundation model when it follows the plan more precisely?*

[![arXiv](https://img.shields.io/badge/arXiv-2612.28275-b31b1b)](https://arxiv.org/abs/2612.28275)
[![PDF](https://img.shields.io/badge/Paper-PDF-454e59)](https://arxiv.org/pdf/2612.28275)
[![Project](https://img.shields.io/badge/Project-Website-1455ce)](https://jiajindou.com/precise-control/)
[![Video](https://img.shields.io/badge/Robot-Demos-008887)](https://jiajindou.com/precise-control/#home)
[![License](https://img.shields.io/badge/License-Apache_2.0-6240ad)](LICENSE)

Jindou Jia<sup>∗†</sup> · Tuo An<sup>∗</sup> · Kuangji Zuo<sup>∗</sup> · Zhuoyuan Yu<sup>∗</sup>  
Jingliang Li · Bofan Lyu · Jiaqi Bai · Jiahua Dong · Jianfei Yang<sup>†</sup>

<sup>∗</sup> Equal contribution &nbsp; · &nbsp; <sup>†</sup> Corresponding authors

</div>

SuperServo combines smooth trajectory planning with precise motion control. A visual agent proposes a sequence of 3D waypoints. A polynomial planner turns them into timed position, velocity and acceleration references. A computed-torque controller with a disturbance observer tracks the motion at 500 Hz. The agent can revise the remaining waypoints while the arm moves. The nonlinear disturbance observer (NDO) uses the joint torque command after saturation. See the [controller inputs and validation results](docs/reproduction.md#controller-inputs-and-validation).

**Experimental branch · [R1 Lite dual-arm cube](precision/r1-cube/README.md)** · [Watch the full trial](https://jiajindou.com/precise-control/#r1-cube). This simulation is separate from the 12 benchmark tasks below.

![Twelve simulation tasks. Panda performs transport, payload handling, precision placement and moving gate traversal. Precision tasks include conveyor picking, octagonal pin insertion, dual dowels and dual-arm bottle opening. X5 packs eggs, inserts tubes, builds a stacked bridge and fills a narrow pen holder.](docs/tasks.webp)

**12 tasks across three suites.** The images show [Panda](panda/README.md) and [precision](precision/README.md) replays and [scripted X5 simulations](x5/runtime/studio/test_full_route.py). See the results below for trial outcomes.

![SuperServo vs. JOG + PD across tracking, task score and GUI submissions](docs/overview.svg)

**Compared with JOG + PD**, SuperServo reduced tracking RMSE under a 10 N load by **97.4%**. In the earlier [640a74 batch](x5/Full_640a74/trials.csv) across four dual-arm tasks, it scored **89.5 points higher** on average while requiring **91.1% fewer GUI submissions**.

The figure summarizes archived desktop trials. The [Panda JOG](panda/experiments/jog-pd/2026-12-16-four-repeat/paired.csv) and [waypoint](panda/experiments/payload-route/2026-12-16-end-to-end-3x/formal.csv) runs used different plans and interfaces. X5 measures interaction by [GUI submissions](x5/Full_640a74/trials.csv). A single submission can contain multiple waypoints.

**Dynamic timing.** We expect faster inference in future models. To explore shorter response delays with Skydive 17×, we ran the gate at 0.08× real time and the conveyor at 0.25×. Videos replay at 1× simulation speed. [Timing details](docs/reproduction.md#dynamic-task-timing)

**Start here.** All three suites live on `main`. Run the data checks with standard Python before installing the separate environment for each suite.

```bash
git clone https://github.com/JIAjindou/SuperServo.git
cd SuperServo
python verify.py
```

The command verifies file hashes, recomputes Carry and X5 tracking metrics, and checks coverage of the archived comparison tables. Expect `All archive checks passed.` No GPU, API key or model download is needed. Live Skydive inference requires a separate agent. The released plans let you test execution independently.

## 01 · [Panda manipulation](panda/README.md)

Use Python 3.11. On Windows, activate with `.venv-panda\Scripts\Activate.ps1`. The current planner uses calibrated RGB-D. The controller tracks arm and gripper commands at 500 Hz with joint encoders and a nominal robot model.

```bash
python -m venv .venv-panda
source .venv-panda/bin/activate
python -m pip install -r panda/requirements.txt
python panda/sensors/run.py carry
```

**First run · Transport (Carry).** The recorded ROUTE plan should finish in 2.750 s of simulation time with about 1.47 mm of placement error. To run all four plans or open a fresh interactive trial, choose one of the following commands in the same environment.

```bash
python panda/sensors/run.py             # all recorded plans
python panda/sensors/run.py carry --ui  # new ROUTE trial with Tk and a display
```

The interactive console starts in ROUTE mode with SuperServo and 10× command speed. The table reports recorded simulation times and placement errors. The gate miss is the expected outcome for that plan.

[Recorded plans](panda/sensors/plans) · [Results](panda/sensors/summary.csv) · [Prompts](panda/sensors/prompts)

| Task | Execution | Placement error | Outcome |
|---|---:|---:|---|
| Carry | 2.75 s | 1.47 mm | Placed |
| Payload | 1.81 s | 0.83 mm | Placed |
| Precision | 1.60 s | 0.73 mm | Placed |
| Moving gate | 1.50 s | 83.85 mm | Missed target |

## 02 · [Conveyor picking, precision insertion and bottle opening](precision/README.md)

Run `deactivate` if the Panda environment is active. Replay the same visual plan on four controllers. Use a separate Python 3.11 environment for MuJoCo 4.1.0. The three comparison tasks and the SuperServo bottle replay run independently.

```bash
python3.11 -m venv .venv-precision
source .venv-precision/bin/activate
python -m pip install -r precision/pin-insertion/code/requirements.txt
python precision/replay.py pin
python precision/replay.py double
python precision/replay.py belt
python precision/replay.py cap
deactivate
```

On Windows, use `py -3.11` or your Python 3.11 executable in the first line. The conveyor and insertion comparisons use 64 physics substeps per control tick. Allow several minutes per case on CPU.

| Recorded shared plan | PD | PD + FF | CTC | SuperServo |
|---|---:|---:|---:|---:|
| [Conveyor, objects in bin](precision/conveyor-bin/reference/metrics.csv) | 2 | 2 | 2 | 2 |
| [Octagonal pin, 0.1 mm clearance, layout 5](precision/pin-insertion/reference/metrics.csv) | Miss | Miss | Miss | Seated |
| [Two dowels, 0.1 mm clearance](precision/double-dowel/reference/metrics.csv) | Miss | Miss | Miss | Seated |

Layout matters. The other two octagonal poses gave different outcomes. See [all layouts and scoring rules](precision/README.md). The replays hold the commands fixed. The live desktop comparisons also change how the agent interacts with the robot.

**[Dual-arm bottle opening](precision/bottle-cap/README.md).** One Panda lifts a free bottle while the other unscrews the cap in a single turn. The recorded Sky plan runs in 10.6 s of simulation time with SuperServo. Use `python precision/bottle-cap/code/run.py --ui` for a fresh trial with RGB-D measurements and queued ROUTE commands.

## 03 · [Dual-arm X5 evaluation](x5/README.md)

The [55-trial index](x5/trial_index.csv) covers egg packing, tube insertion, bridge building and pen placement, including harder bridge and pen layouts. `python verify.py` recomputes mean, peak and RMS tracking error for both arms from 110 recorded error traces. [Protocol changes](x5/REVISION_HISTORY.md) explain the reviewed scores and early JOG issue.

For the scripted SuperServo tube check, see [controller validation](docs/reproduction.md#controller-inputs-and-validation). For new trials, follow the [Mac setup](x5/runtime/README.md) and the [final 20-trial checklist](x5/final_20.csv).

---

### Reproducibility and attribution

[Source revisions and checks](docs/reproduction.md) · [Project website](https://jiajindou.com/precise-control/) · [Citation](SuperServo.bib)

Project code is released under [Apache-2.0](LICENSE). The Franka Panda model comes from [Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/franka_emika_panda) with its [original license](panda/models/franka_emika_panda/LICENSE). See [NOTICE](NOTICE) for credits.

<details>
<summary>Copy BibTeX</summary>

```bibtex
@misc{jia2026superservo,
  title = {{SuperServo}: How Can Precise System 0 Empower System 2 for Robotics?},
  author = {Jia, Jindou and An, Tuo and Zuo, Kuangji and Yu, Zhuoyuan and Li, Jingliang and Lyu, Bofan and Bai, Jiaqi and Dong, Jiahua and Yang, Jianfei},
  year = {2026},
  eprint = {2612.28275},
  archivePrefix = {arXiv},
  primaryClass = {cs.RO},
  url = {https://arxiv.org/abs/2612.28275}
}
```

</details>
