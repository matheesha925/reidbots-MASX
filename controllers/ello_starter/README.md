# REIDBOTS 2026: Mission K-391 (Round 01 — Virtual Expedition)
## Autonomous eLLo Navigation Controller Submission

### 1. Overview & Entry Point
- **Competition:** REIDBOTS 2026 — Preliminary Round (Mission K-391)
- **Organized by:** UCSC Robotics & Automation Society (University of Colombo School of Computing)
- **Controller Entry Point:** `controllers/ello_starter/ello_starter.py`
- **Environment:** Webots R2025a
- **Programming Language:** Python 3.10+ (tested and verified on Python 3.13)
- **Dependencies:** Standard library only (`math`, `sys`, `collections`), Webots Python controller API. No external pip dependencies or internet access required.

---

### 2. Architecture & File Structure

```
REIDBOTS_PRELIMINARY_ROUND/
├── controllers/
│   └── ello_starter/
│       ├── ello_starter.py      # Main autonomous mission executive & state machine
│       ├── config.py            # Calibrated physical parameters, thresholds, and PID gains
│       ├── sensors.py           # IR array line centroid, camera color classifier, obstacle detection
│       ├── graph.py             # Topological maze mapping, Trémaux/DFS router, Dijkstra pathfinder
│       └── README.md            # This documentation
├── worlds/
│   └── mission_k391_round01.wbt # Authoritative Webots world and eLLo model
└── docs/                        # Official competition rules and specifications
```

---

### 3. Technical Implementation Details

#### A. Line Tracking & Steering Control
- **Sensor Array:** 7 downward-facing infrared distance sensors (`ir_line_0` to `ir_line_6`) spaced $0.025\text{ m}$ apart ($y \in [+0.075, -0.075]\text{ m}$).
- **Signal Processing:** Each sensor reading is converted into a darkness metric:
  $$d_i = \max(0.0, 180.0 - \text{val}_i)$$
  On the black line ($\sim 100$), $d_i \approx 80$; on brown terrain ($\sim 200$), $d_i = 0$.
- **Centroid Error:**
  $$\text{error} = \frac{\sum w_i \cdot d_i}{\sum d_i}$$
  where $w_i$ are the physical lateral offsets of each sensor.
- **Steering Control:** A tuned Proportional-Derivative (PD) controller ($K_p = 40.0, K_d = 10.0$) dynamically adjusts differential wheel velocities:
  $$v_{\text{left}} = v_{\text{cruise}} - \text{steer}, \quad v_{\text{right}} = v_{\text{cruise}} + \text{steer}$$
  yielding smooth tracking at cruise speeds up to $3.8\text{ rad/s}$ ($0.38\text{ m/s}$).

#### B. Junction Centering & Alignment
- **Detection:** When outer IR sensors detect transverse branches (`ir_0`/`ir_1` or `ir_5`/`ir_6` $< 150$), a junction approach is triggered.
- **Axle Centering:** Because the IR array is located $0.13\text{ m}$ ahead of the wheel axis, the robot moves forward by exactly $0.135\text{ m}$ using wheel encoders before executing turns. This places the robot's pivot axis directly over the intersection center.
- **Hysteresis:** A $0.25\text{ m}$ distance threshold prevents re-triggering the same junction immediately upon exiting a turn.

#### C. Obstacle (Rock) Avoidance & Recovery
- **Front Distance Sensor:** Distance sensor mounted at $x = +0.19\text{ m}$ with range up to $0.5\text{ m}$.
- **Clearance Safety:** Triggers when sensor reading exceeds $160.0$, guaranteeing an immediate stop at $>0.35\text{ m}$ clearance before any physical contact.
- **Backtracking:** Upon detection, the traversed edge is marked as `BLOCKED` in the topological graph. The robot pivots $180^\circ$ in place and follows the line back to the previous junction to take an alternative branch.

#### D. Checkpoint Recognition & LED Protocol
- **Dual RGB Cameras:** Sample 32×32 pixel regions on the left and right sides of the guide line ($y = \pm 0.12\text{ m}$).
- **Color Classification:**
  - **GREEN Checkpoint:** $G > 100, G > R + 25, G > B + 25, R > 45$ (the $R > 45$ constraint reliably filters out the dark green START launch box where $R \approx 30$).
  - **RED Checkpoint:** $R > 130, R > G + 40, R > B + 40$.
  - **BLUE Checkpoint:** $B > 120, B > R + 30, B > G + 20$.
  - **YELLOW Checkpoint:** $R > 120, G > 100, B < 70$.
  - **GROUND:** Nominal Martian terrain $(75, 37, 30)$.
- **Sequence & Debounce:** Checkpoints must be confirmed in order: **GREEN $\to$ RED $\to$ BLUE $\to$ YELLOW**.
  - Encountered checkpoints out of order are logged to the topological map for future shortcutting without advancing mission stage.
  - The RGB LED (`rgb_status_led`) dynamically illuminates the color of the current active target.
  - Rule 04 compliance: Crossing black lines inside checkpoint squares are traversed straight through without premature turning.

#### E. Autonomous Graph Exploration (Trémaux / DFS & Dijkstra)
- **Generalization:** No preloaded maps or cheat coordinates are used. The controller builds the topological line-junction graph at runtime.
- **Zero-Drift Cardinal Snapping:** At each in-place turn, heading is snapped to the cardinal axis ($0^\circ, 90^\circ, 180^\circ, 270^\circ$) once the line is re-acquired, completely eliminating accumulated angular drift.
- **Opportunistic Routing:** If an upcoming target checkpoint was already observed during earlier exploration, Dijkstra's algorithm immediately routes the robot along the shortest path directly to that node.

#### F. Final Parking at YELLOW
- Upon confirming the YELLOW checkpoint, the controller drives forward $0.28\text{ m}$, bringing the entire $0.35\text{ m} \times 0.26\text{ m}$ robot ground footprint safely inside the $0.72\text{ m} \times 0.72\text{ m}$ square, locks both wheel velocities to $0.0\text{ rad/s}$, and logs `MISSION COMPLETE`.

---

### 4. How to Run in Webots R2025a

1. Open Webots R2025a.
2. Load the world file: `worlds/mission_k391_round01.wbt`.
3. The robot `eLLo` is preconfigured with controller `"ello_starter"`.
4. Press the **Play** (Real-Time or Fast) button in the Webots toolbar.
5. The robot will autonomously navigate the maze, confirm all 4 checkpoints in sequence, avoid all obstacles, and park inside YELLOW.
