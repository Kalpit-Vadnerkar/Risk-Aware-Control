"""Advisor meeting 2026-12-11: the story, from motivation through detection and explanation to the
live results.

Template: presentation/template.pptx (the Clemson layout of the 2026-12-04 deck, title slide kept,
sidebar = the working paper title). Figures come from experiments/scripts/figures.py (slide mode) and
are linked, so after `figures.py make ... --mode slide` run `deck.py refresh` instead of rebuilding.
Videos: experiments/scripts/live_videos.py -> presentation/media/*.mp4 (embedded).
Speaker notes live here (a rebuild overwrites notes edited in PowerPoint: export them first).
Alarm-threshold numbers are read from experiments/configs/framework_eval_floors_conformal.json.

  python3 presentation/_build_2026-12-11/build.py
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import deckkit as K  # noqa: E402
from deckkit import (BLUE, BLUE_T, GREEN, GREEN_T, GREY_T, INK, LINE, MUTED, ORANGE, ORANGE_T,  # noqa: E402
                     PURPLE, RED, RED_T, TINT, WHITE, eq)
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR  # noqa: E402
from pptx.util import Inches  # noqa: E402

FIG = 'experiments/analysis/figures/slide/'
MEDIA = os.path.join(K.REPO, 'presentation', 'media')
OUT = os.path.join(K.REPO, 'presentation', '2026-12-11_advisor_meeting.pptx')
CONF = json.load(open(os.path.join(K.REPO, 'experiments', 'configs', 'framework_eval_floors_conformal.json')))
N_CAL, N_CAL_TR = CONF['n_cal_blocks'], CONF['n_cal_trials']
HOURS = N_CAL / 3600
HO = CONF['heldout']
Q = (CONF['R1_deg'], CONF['K1_deg'], CONF['L1_m'])
P_FA = 3 / (N_CAL + 1)                       # union bound per fault-free second
PER_H = P_FA * 3600
CENTER = PP_ALIGN.CENTER
MID = MSO_ANCHOR.MIDDLE

LIDAR_NAMES = """LiDAR fault names. The car has three LiDARs on one sensor kit: a top one and two side ones. "yaw" = the mount is rotated about the vertical axis (yaw 5 deg, yaw 2 deg); "shift" (dy) = the mount is moved sideways (1 m). "all" = the error is on the whole kit, all three sensors, as if the kit's calibration were wrong; "top" = only the top LiDAR is wrong and the two side ones stay correct. "range 8 m" = every LiDAR sees only 8 m, like dense fog."""

SIDE_TITLE = 'Detect, Explain, Correct: Consequence-Aware Response to Sensor Faults in Autonomous Vehicles'
d = K.Deck(os.path.join(K.REPO, 'presentation', 'template.pptx'), keep=[0])

# ── 1 title ───────────────────────────────────────────────────────────────────────────────────
title = d.slides[0]
for sh in title.shapes:
    if sh.has_text_frame:
        for p in sh.text_frame.paragraphs:
            for r in p.runs:
                if 'December 2026' in r.text:
                    r.text = 'Advisor meeting · 11 December 2026'
for sh in title.shapes:   # main title: the old proposal title -> the working paper title (runs merged, first run's style kept)
    if sh.has_text_frame and 'Probabilistic Framework' in sh.text_frame.text:
        paras = sh.text_frame.paragraphs
        runs = [r for p in paras for r in p.runs]
        runs[0].text = SIDE_TITLE
        for r in runs[1:]:
            r.text = ''
title.notes_slide.notes_text_frame.text = (
    "Today: the story of the paper from the motivation, through why we correct first, the architecture, how we "
    "detect and explain a fault, to the live results. What I want from you is whether the story holds together "
    "and where it is weak. Working paper title on the side bar: Detect, Explain, Correct: Consequence-Aware "
    "Response to Sensor Faults in Autonomous Vehicles.")

# ── 2 motivation ──────────────────────────────────────────────────────────────────────────────
s = d.slide('Detecting a fault is not enough', notes="""
Most fault-detection work, including our own earlier work, stops at a flag: a fault exists. A flag does not drive the car. Once something is wrong the vehicle has to do something.

Look at what an AV stack can do today, with Autoware, the open-source stack we run, as the example. Its diagnostics are self-checks: each module watches its own health. NDT checks its matching score, the EKF its covariance, everything checks for timeouts. And the response is a switch: carry on, or trigger the minimal-risk manoeuvre, which is a stop.

That leaves two failure modes. A sensor that is wrong but self-consistent passes its own check. A LiDAR mounting error makes NDT match the map perfectly, just in the wrong place; a gyro with a scale error is integrated happily by the EKF. So the stack carries on, steering on a faulty belief. And when a check does trip, a stop is the only answer it has, even for a harmless fault; at speed a stop can also come too late.

(If asked: in our experiments Autoware runs with its localization diagnostics relaxed so that we can watch the fault play out. In the strict configuration some of these faults trigger the stop, which is the middle column. That is a design property of the stack, not something we need to measure.)

What we want is the third column: correct the fault and keep driving, and stop only when stopping is the only safe alternative.
""")
K.box(s, 0.55, 1.05, 8.1, 0.45, GREY_T)
K.text(s, 0.55, 1.05, 8.1, 0.45, [[('What an AV stack can do today (e.g. Autoware): self-checks, then carry on or stop',
                                    {'italic': True, 'color': MUTED})]], size=14, align=CENTER, anchor=MID)
cols = [('Carry on', 'the check passes', ORANGE_T, ORANGE,
         ['Each module checks its own health (NDT score, EKF covariance, timeouts).',
          'A sensor that is wrong but self-consistent passes: the car keeps steering on the faulty belief.']),
        ('Stop', 'the check trips', RED_T, RED,
         ['The only other response is the emergency stop (MRM).',
          'A harmless fault stops the car mid-road; in traffic a stop is a hazard too; at speed it can come too late.']),
        ('Correct and drive on', 'our target', GREEN_T, GREEN,
         ['Remove the fault’s effect and keep the car functional.', 'Stop only when correcting is not predicted safe.'])]
for i, (h, sub, fill, col, body) in enumerate(cols):
    x = 0.55 + i * 4.15
    K.box(s, x, 1.65, 3.9, 3.7, fill, col if i == 2 else None, lw=2.5)
    K.text(s, x + 0.2, 1.75, 3.5, 0.5, [[(h, {'bold': True, 'size': 20, 'color': col, 'font': 'Play'})]])
    K.text(s, x + 0.2, 2.25, 3.5, 0.4, [[(sub, {'italic': True, 'size': 14, 'color': MUTED})]])
    K.text(s, x + 0.2, 2.75, 3.5, 2.5, body, size=15, bullet=True, space=10)
K.box(s, 0.55, 5.6, 12.2, 1.1, TINT)
K.text(s, 0.8, 5.65, 11.7, 1.0, [[('Goal: ', {'bold': True, 'color': PURPLE}),
                                  ('the gentlest action that keeps the car safe. Functional by default; the conservative '
                                   'decision (stop) only when it is the only safe alternative.', {})]], size=20, anchor=MID)

# ── 3 problem statement ──────────────────────────────────────────────────────────────────────
s = d.slide('Problem statement', notes="""
Formally. A vehicle runs an AV stack. Its sensors observe the same motion in different ways. At an unknown time one sensor becomes faulty, with a shape we do not know in advance.

We need four things: detect it before the consequence and without false alarms; isolate which sensor without assuming the fault type; correct it so the car keeps driving; and decide whether correcting is enough.

The decision rule, read left to right: we correct, unless there is some explanation m in the plausible set for which the twin, run with that fault size and with the correction applied, leaves the road. Then we stop. m is a fault explanation: which sensor and its error model. Theta-hat-m is the size of the error fitted for that explanation. The plausible set is every explanation the data cannot rule out, so uncertainty is carried, not averaged away. The twin is a model of the stack's own loop and the car. Stays on the road means in its lane and inside the road edge for the next 60 seconds.

(On the 60 s: the decision today is taken once, when the explanation settles, so the one prediction has to cover the whole fault; 60 s is also the window in which we score harm. A rolling shorter horizon, re-predicted while correcting, is an option we are looking at.)

The constraint that makes it practical: no retraining and no changes inside the stack. Relays on its inputs and a stop request through its own gate.
""")
K.text(s, 0.55, 1.0, 12.2, 1.0, [[('Given ', {'bold': True, 'color': PURPLE}),
                                  ('a vehicle running an AV stack, whose sensors observe its motion in different ways '
                                   '(LiDAR + map, gyro, steering + wheel speed). ', {}),
                                  ('At an unknown time one sensor becomes faulty, with a shape not known in advance.', {'bold': True})]],
       size=17)
steps = [('1  Detect', 'before the consequence; no alarms in fault-free driving'),
         ('2  Isolate', 'which sensor, without assuming the fault type'),
         ('3  Correct', 'remove the fault’s effect so the car keeps driving'),
         ('4  Decide', 'stop only if correcting is not safe')]
for i, (h, b) in enumerate(steps):
    K.card(s, 0.55 + i * 3.08, 2.05, 2.9, 1.45, h, b, size=14, head_size=19, fill=TINT if i < 3 else GREEN_T,
           col=PURPLE if i < 3 else GREEN)
K.box(s, 0.55, 3.7, 6.4, 2.25, GREY_T)
K.text(s, 0.75, 3.8, 6.0, 0.4, [[('Decision rule', {'bold': True, 'color': PURPLE})]], size=15)
K.text(s, 0.75, 4.3, 6.1, 1.6, [
    eq('a* = **correct**   if  for every m ∈ 𝒫 :', size=17),
    eq('                    twin(θ̂_{m}, correct) stays on the road', size=17),
    eq('a* = **stop**        otherwise', size=17)], space=6)
defs = [('m', 'a fault explanation: which sensor and its error model (e.g. gyro scale, NDT heading offset)'),
        ('θ̂_{m}', 'the error size fitted for m from the residuals'),
        ('𝒫', 'the plausible set: every m the data cannot rule out'),
        ('twin(θ̂, a)', 'model of the stack’s loop and the car, run with that error under action a'),
        ('stays on the road', 'in its lane (< 1.5 m off its path) and inside the road edge, next 60 s')]
for i, (sym, txt) in enumerate(defs):
    y = 3.72 + i * 0.45
    K.text(s, 7.15, y, 1.85, 0.45, [eq(sym, size=15)], anchor=MID)
    K.text(s, 9.0, y, 3.8, 0.45, [txt], size=12, color=MUTED, anchor=MID)
K.text(s, 0.55, 6.15, 12.2, 0.7, [[('Constraint: ', {'bold': True, 'color': PURPLE}),
                                   ('no retraining, no changes inside the stack: relays on its sensor inputs and a stop '
                                    'request through its own control gate.', {})]], size=16)

# ── 4 fault impact ────────────────────────────────────────────────────────────────────────────
s = d.slide('Faults cause harm; the AV stack alone lets it happen', notes=f"""
First, the problem is real. These are the control trials: the same faults, injected the same way, with the AV stack alone, no supervisor. Each line is one trial, the car's offset from its planned path after the fault starts.

A red cross is harm: the car leaves its lane, more than 1.5 metres off its path, or crosses the road edge, whichever comes first. The offset alone does not tell you which: under the LiDAR faults the car is on the road edge at less than a metre, because the lane is next to the edge. So harm is about where the car is, not how far it moved.

The black squares show what came next. 17 of the 30 harmful trials ended stuck: the car stopped off its path and never reached its goal. That is every harmful gyro trial and three LiDAR ones. The other 13 drove on with the car 35 to 75 centimetres over the road edge, onto the curb, and still counted as "goal reached". So goal reached hides harm.

The last panel is the contrast: a 2-degree LiDAR yaw error. Our detector fires on it just as it does on the 5-degree one, and it is harmless. So an alarm alone does not say act.

{LIDAR_NAMES}

Gyro faults: bias = the gyro adds a constant 0.08 rad/s (4.6 deg/s); scale = it reads 1.8 times the true turn rate; stuck (frozen) = it keeps repeating its last reading.
""")
K.figure(s, FIG + 'fault_impact.png', 0.45, 1.0, w=8.9)
K.stat(s, 9.55, 1.0, 3.3, 1.6, '30 / 48', 'fault trials harmful within 60 s of onset', fill=RED_T, col=RED)
K.stat(s, 9.55, 2.75, 3.3, 1.75, '17 / 30', 'harmful trials ended stuck: stopped off the path, goal never reached',
       fill=GREY_T, col=INK)
K.text(s, 9.55, 4.65, 3.3, 2.2, [
    'The other 13 drove 0.35–0.75 m over the road edge (curb) and still “reached the goal”.',
    'LiDAR yaw 2°: detected the same way, harmless.'], size=13, bullet=True, space=6)
K.text(s, 0.55, 6.75, 8.8, 0.35, [[('AV stack in all experiments: Autoware (open source) in the AWSIM simulator.',
                                    {'size': 11, 'color': MUTED, 'italic': True})]])

# ── 5 timing ──────────────────────────────────────────────────────────────────────────────────
s = d.slide('Same consequence, different paths, different clocks', notes="""
Each row is a fault type; each mark is one control trial, at the time it was harmed. Filled circles are route A, open triangles route B.

Different faults reach the same consequence in different ways. A LiDAR mounting error corrupts NDT itself, the EKF follows it, and the car is at the road edge in two to four seconds. A gyro scale or stuck fault does nothing on a straight road; it bends the belief only when the car turns.

And the same fault has different clocks. Gyro stuck: about 6 seconds on route A, about 26 seconds on route B. Scale: 9 seconds or 29. When harm comes is set by the road ahead, not by the fault.

So waiting for a prediction before acting is a bet you lose on the fast faults: to predict the consequence you first have to size the fault, and the LiDAR faults are at the road edge in two seconds. That is why the design corrects as soon as we know which sensor is wrong, and uses the prediction afterwards, to decide whether correcting is enough.

(If asked "what if stopping right away was the right call?": the stack's own emergency functions, emergency braking and the obstacle stop, stay on; we never override them. Our supervisor handles the case they do not: a faulty belief that drives the car off the road with nothing in the way. See backup.)

Because the deadline depends on the road, and later on what else is around the car, the prediction needs two models: one of the vehicle and one of the scene around it.
""")
K.figure(s, FIG + 'time_to_harm.png', 0.45, 1.0, w=8.3)
K.card(s, 9.0, 1.0, 3.85, 1.7, 'Different paths',
       'LiDAR errors corrupt NDT: road edge in 2–4 s. Gyro errors bend the belief only in turns.', size=14, fill=GREY_T, col=INK)
K.card(s, 9.0, 2.85, 3.85, 1.7, 'Different clocks',
       'Same fault, other route: stuck 6 s or 26 s; scale 9 s or 29 s. The road ahead sets the deadline.',
       size=14, fill=GREY_T, col=INK)
K.card(s, 9.0, 4.7, 3.85, 2.1, 'So: correct first, predict after',
       ['Predicting needs the fault sized; the fastest faults do not wait.',
        'Correct once the sensor is known; the prediction decides if a stop is needed.'], size=14, fill=GREEN_T, col=GREEN)

# ── 6 two twins ───────────────────────────────────────────────────────────────────────────────
s = d.slide('One learned twin → a vehicle twin + a scene predictor', notes="""
In the T-ITS paper and the proposal, the digital twin was one learned model, the ST-GAT, trained on nominal driving. It predicts the ego vehicle and the scene together, and a fault shows as a residual between its forecast and what happens.

That had three limits for this problem. The residual lags: the fault has to move the vehicle away from a forecast before it shows. It cannot say which sensor is wrong. And it cannot tell us what a correction would do, because it has no notion of the stack's loop.

So we split it. The vehicle twin is physics, built from Autoware's own source: localization, the controller, the car. We use it to isolate, to correct and to predict the consequence of each action. That is this paper. The scene predictor is where the ST-GAT goes: other road users' futures under each ego action, which answers whether a stop or a correction is safe for the cars around us. That is part two.

(Naming question for you: is "world model" an acceptable name for the scene predictor, or does it promise too much?)
""")
K.box(s, 0.55, 1.2, 4.3, 4.9, GREY_T, LINE)
K.text(s, 0.75, 1.3, 3.9, 0.5, [[('Before: one learned twin', {'bold': True, 'size': 19, 'color': INK, 'font': 'Play'})]])
K.text(s, 0.75, 1.85, 3.9, 0.9, ['ST-GAT trained on nominal driving predicts ego + scene; residual = forecast − observation.'], size=15)
K.text(s, 0.75, 2.95, 3.9, 3.0, [
    [('Lag: ', {'bold': True}), ('the fault must move the car off a forecast before it shows.', {})],
    [('No isolation: ', {'bold': True}), ('says something is wrong, not which sensor.', {})],
    [('No what-if: ', {'bold': True}), ('cannot predict what a correction or a stop would do.', {})]],
    size=15, bullet=True, space=10)
K.arrow(s, 5.0, 3.65, 6.0, 3.65, PURPLE, 3)
K.box(s, 6.15, 1.2, 6.6, 2.6, BLUE_T, BLUE, lw=2)
K.text(s, 6.35, 1.3, 6.2, 0.5, [[('Vehicle twin', {'bold': True, 'size': 20, 'color': BLUE, 'font': 'Play'}),
                                 ('   physics, from the stack’s source', {'size': 14, 'color': MUTED})]])
K.text(s, 6.35, 1.85, 6.2, 0.5, [[('sensors → NDT, EKF (belief) → MPC steering → car', {'bold': True})]], size=15)
K.text(s, 6.35, 2.4, 6.2, 1.3, [[('Isolate', {'bold': True}), (' the faulty sensor, ', {}), ('correct', {'bold': True}),
                                 (' it, ', {}), ('predict', {'bold': True}), (' the consequence of each action.', {})],
                                [('This paper.', {'bold': True, 'color': BLUE})]], size=15)
K.box(s, 6.15, 4.05, 6.6, 2.05, WHITE, LINE, dash=True)
K.text(s, 6.35, 4.15, 6.2, 0.5, [[('Scene predictor', {'bold': True, 'size': 20, 'color': MUTED, 'font': 'Play'}),
                                 ('   ST-GAT, learned', {'size': 14, 'color': MUTED})]])
K.text(s, 6.35, 4.7, 6.2, 1.3, ['Other road users’ futures under each ego action: is a stop or a correction safe for the scene?',
                                [('Part 2.', {'bold': True, 'color': MUTED})]], size=15)
K.text(s, 0.55, 6.3, 12.2, 0.6, [[('The ST-GAT is not dropped: it moves to where a learned model is the right tool, the behaviour of others.',
                                   {'italic': True, 'color': MUTED})]], size=15)

# ── 7 architecture ────────────────────────────────────────────────────────────────────────────
s = d.slide('Architecture', notes="""
Top: the AV stack, unchanged. Sensors feed localization: NDT matches the LiDAR point cloud to the map and gives a pose; the EKF fuses that with the gyro rate and wheel speed into the belief. The planner plans on the belief, the MPC steers to follow the plan, the control gate passes the commands to the car, and the car's true motion is what the sensors see next. The only things we add to the stack are relays on the sensor inputs, and we use the gate's existing external stop.

Bottom: the supervisor. It taps the gyro rate, the steering angle and speed, and the NDT pose. Analytical redundancy turns them into three residuals, C, K and Y. Detection compares their one-second changes with a band learned from fault-free driving and raises an alarm. The explanation fits each sensor's error models, names the sensor and keeps the plausible set with the fitted sizes.

That fitted error is used twice. Correct: it goes up to the relays and is undone on the faulty input: for the gyro, the EKF gets the car model's yaw rate instead; for the LiDAR, every point is rotated and shifted back. The command goes out at the step the sensor is named; we budget 0.3 s for it to take effect. Predict: the vehicle twin, a model of this same loop, runs each action under each plausible explanation. Respond keeps the correction, or sends a stop request to the gate if correcting is not safe. In part two the scene predictor adds the other road users to the prediction.

Symbols on the diagram:
- q: the LiDAR point cloud (the points of one scan).
- omega_g: the yaw rate measured by the IMU gyro (rad/s).
- delta: the steering tire angle reported by the car; v: the wheel speed (m/s).
- x-hat: the belief, the EKF's estimate of the car's pose (x, y, heading psi) and velocity.
- path: the trajectory the planner computed on the belief.
- delta_cmd, a_cmd: the steering-angle and acceleration commands from the MPC; cmd: the same commands after the gate.
- NDT pose x, y, psi: position and heading from matching the scan to the map; psi_NDT is that heading.
- G: the integrated gyro heading; W_k: the heading from integrating the car model's yaw rate (steering and speed).
- C = psi_NDT minus G; K = W_k minus G; Y = NDT's sideways motion (next slide).
- C1, K1, Y1: the change of C, K, Y over the last second; these are what the alarm watches.
- P (script P): the plausible set of fault explanations; theta-hat: the fitted error size; theta-hat-m: the size for explanation m.
- e-hat-psi, e-hat-l: the estimated heading error and lateral offset of the LiDAR mount; R(minus e-hat-psi) q minus e-hat-l: rotate every point back by the heading error and shift it back by the offset.
- Car-model yaw rate: v tan(delta) / (L (1 + A + B v squared)), the bicycle model of the next slide.
""")
K.box(s, 0.3, 0.98, 12.75, 2.0, ORANGE_T)
K.text(s, 6.4, 2.62, 4.0, 0.32, [[('AV stack (Autoware), unchanged', {'bold': True, 'color': ORANGE, 'size': 12})]])
yb, hb = 1.5, 1.05
av = [('Sensors', 'LiDAR · IMU gyro\nsteering · wheels', 0.45, 1.35, GREY_T, LINE),
      ('Relays', 'ours, on inputs', 2.4, 1.05, TINT, PURPLE),
      ('Localization', 'NDT: LiDAR ↔ map\nEKF: fuses gyro, wheels', 4.1, 1.8, WHITE, LINE),
      ('Planner', 'path on the belief', 6.6, 1.2, WHITE, LINE),
      ('MPC', 'steering, speed', 8.5, 1.15, WHITE, LINE),
      ('Gate', 'external stop', 10.35, 1.05, WHITE, LINE),
      ('Vehicle', 'AWSIM', 12.0, 0.95, GREY_T, LINE)]
for h, b, x, w, fill, ln in av:
    K.box(s, x, yb, w, hb, fill, ln)
    K.text(s, x, yb + 0.05, w, 0.35, [[(h, {'bold': True, 'size': 13, 'color': PURPLE if fill == TINT else INK})]], align=CENTER)
    K.text(s, x, yb + 0.42, w, 0.6, [b], size=10, color=MUTED, align=CENTER, space=0)
ya = yb + 0.55
for (x1, x2, lab) in [(1.8, 2.4, 'q, ω_{g}\nδ, v'), (3.45, 4.1, 'inputs'), (5.9, 6.6, 'belief\nx̂'), (7.8, 8.5, 'path'),
                      (9.65, 10.35, 'δ_{cmd}\na_{cmd}'), (11.4, 12.0, 'cmd')]:
    K.arrow(s, x1, ya, x2, ya, INK, 1.75)
    lines = lab.split('\n')
    K.text(s, x1 - 0.15, ya - 0.08 - 0.27 * len(lines), x2 - x1 + 0.3, 0.27 * len(lines),
           [eq(ln, size=10, color=INK, font='Arial') for ln in lines], align=CENTER, space=0)
K.path(s, [(12.47, yb), (12.47, 1.18), (1.12, 1.18), (1.12, yb)], LINE, 1.5)
K.label(s, 6.8, 1.18, 'true motion of the car', size=10, w=2.0, fill=ORANGE_T)
K.box(s, 0.3, 3.08, 12.75, 3.85, TINT)
K.text(s, 0.4, 6.55, 4.0, 0.32, [[('Supervisor (this paper)', {'bold': True, 'color': PURPLE, 'size': 12})]])
ys, hs = 4.35, 1.4
sup = [('1  Analytical\n    redundancy', 'C = ψ_{NDT} − G\nK = W_{k} − G\nY = NDT sideways', 0.45, 2.2),
       ('2  Detect', 'band from\nfault-free driving', 3.25, 1.65),
       ('3  Explain', 'sensor error models\n𝒫, θ̂', 5.5, 1.85)]
for h, b, x, w in sup:
    K.box(s, x, ys, w, hs, WHITE, PURPLE, lw=1.5)
    K.text(s, x + 0.08, ys + 0.04, w - 0.1, 0.6, [[(h, {'bold': True, 'size': 13, 'color': PURPLE})]], space=0)
    K.text(s, x + 0.08, ys + 0.62, w - 0.1, 0.8, [eq(ln, size=11, color=INK, font='Arial') for ln in b.split('\n')], space=0)
K.box(s, 8.05, 3.75, 1.65, 1.05, GREEN_T, GREEN, lw=1.5)
K.text(s, 8.1, 3.78, 1.55, 1.0, [[('4a  Correct', {'bold': True, 'size': 13, 'color': GREEN})],
                                 [('undo θ̂ on the\nfaulty input', {'size': 10})]], space=0)
K.box(s, 8.05, 5.2, 1.65, 1.15, BLUE_T, BLUE, lw=1.5)
K.text(s, 8.1, 5.23, 1.55, 1.1, [[('4b  Predict', {'bold': True, 'size': 13, 'color': BLUE})],
                                 [('vehicle twin:\neach action × 𝒫', {'size': 10})]], space=0)
K.box(s, 10.3, ys, 1.6, hs, GREEN_T, GREEN, lw=2)
K.text(s, 10.35, ys + 0.04, 1.5, 1.35, [[('5  Respond', {'bold': True, 'size': 13, 'color': GREEN})],
                                       [('keep correcting;\nstop only if\ncorrecting is\nnot safe', {'size': 10})]], space=0)
K.box(s, 5.5, 6.05, 1.85, 0.62, WHITE, LINE, dash=True)
K.text(s, 5.5, 6.05, 1.85, 0.62, [[('Scene predictor (part 2)', {'size': 10, 'bold': True, 'color': MUTED})],
                                  [('others’ futures', {'size': 9, 'color': MUTED})]], align=CENTER, anchor=MID, space=0)
K.arrow(s, 7.35, 6.3, 8.05, 6.1, LINE, 1.5)
K.arrow(s, 2.65, 5.05, 3.25, 5.05, PURPLE, 2)
K.label(s, 2.95, 4.8, 'C₁ K₁ Y₁', size=10, w=0.75, color=INK)
K.arrow(s, 4.9, 5.05, 5.5, 5.05, PURPLE, 2)
K.label(s, 5.2, 4.8, 'alarm', size=10, w=0.6, color=INK)
K.arrow(s, 7.35, 4.7, 8.05, 4.35, GREEN, 2)
K.label(s, 7.6, 4.3, 'sensor, θ̂', size=10, w=0.9, color=INK)
K.arrow(s, 7.35, 5.45, 8.05, 5.75, BLUE, 2)
K.label(s, 7.62, 5.85, '𝒫, θ̂_{m}', size=10, w=0.6, color=INK)
K.arrow(s, 9.7, 4.3, 10.3, 4.75, GREEN, 2)
K.arrow(s, 9.7, 5.75, 10.3, 5.35, BLUE, 2)
K.label(s, 10.0, 6.0, 'rollouts', size=10, w=0.8, color=INK)
K.arrow(s, 1.12, yb + hb, 1.12, ys, INK, 1.5)
K.label(s, 1.12, 3.75, 'ω_{g}, δ, v', size=10, w=0.95, color=INK, fill=TINT)
K.path(s, [(4.6, yb + hb), (4.6, 3.95), (2.3, 3.95), (2.3, ys)], INK, 1.5)
K.label(s, 3.45, 3.95, 'NDT pose x, y, ψ', size=10, w=1.55, color=INK, fill=TINT)
K.path(s, [(8.87, 3.75), (8.87, 3.3), (2.92, 3.3), (2.92, yb + hb)], GREEN, 2)
K.label(s, 6.4, 3.3, 'gyro: ω_{g} ← car-model yaw rate  ·  LiDAR: q ← R(−ê_{ψ}) q − ê_{ℓ}', size=10, w=4.7, color=GREEN, fill=TINT)
K.arrow(s, 10.87, ys, 10.87, yb + hb, RED, 2)
K.label(s, 11.55, 3.75, 'stop\nrequest', size=10, w=0.8, color=RED, fill=TINT)
K.text(s, 0.4, 5.85, 4.9, 0.6, [[('timing after onset: alarm 0.01 s (LiDAR) to the first turn (gyro scale, frozen); '
                                  'correction sent when the sensor is named, in effect within 0.3 s; prediction 2–5 s',
                                  {'size': 10, 'color': MUTED})]])

# ── 8 analytical redundancy ───────────────────────────────────────────────────────────────────
s = d.slide('Analytical redundancy: three estimates of one motion', notes=f"""
I used to call this module redundant sources, but that undersells it: the car does not carry three copies of a sensor. The sensors measure different things. The LiDAR matched to the map gives a pose. The gyro gives a yaw rate. The steering angle and wheel speed give a curvature and a speed. What makes them redundant is a model of the car. In fault diagnosis this is called analytical redundancy: redundancy from a model instead of duplicate hardware.

The vehicle model, line by line:
- x-dot = v cos psi, y-dot = v sin psi: the car moves along its heading psi at speed v (x, y position in the map frame). No sideways sliding: this is the "kinematic" part.
- psi-dot = omega_k = v tan(delta) / (L (1 + A + B v^2)): the yaw rate implied by the steering. delta is the front tire angle, L = 2.79 m the wheelbase. Without the bracket this is the textbook bicycle model. B v^2 is the understeer term: at speed the car turns less than the geometry says. B = 0.00191 s^2/m^2, which is an understeer gradient K_us = B g L of about 0.052 rad per g (3 degrees per g). A = 0.017 is a small constant steering-gain term of the simulator (AWSIM sets both front wheels to the commanded angle, no Ackermann geometry). At 10 m/s the bracket is 1.21: the car yaws 21 percent less than the plain bicycle model. A and B were identified once from the 6 fault-free drives, tested on 7 others, valid up to 0.9 m/s^2 of lateral acceleration.

The three heading estimates:
- psi_NDT(t): the heading of the NDT pose, the LiDAR scan matched to the map.
- G(t) = integral of omega_g dt: the gyro's yaw rate summed over time, the heading change the gyro says.
- W_k(t) = integral of omega_k dt: the heading change the steering and speed say, through the model above.
- S(t) = integral of |v| dt: distance driven. It is not a residual; it is used by the NDT error models, for errors that grow with distance.

The residuals:
- C = psi_NDT minus G: NDT against the gyro. Both are rebased to zero at the start, so C is the drift between them.
- K = W_k minus G: steering against the gyro.
- Y = sum over NDT steps i of ( minus sin psi-bar_i Delta x_i + cos psi-bar_i Delta y_i ): each NDT step Delta x_i, Delta y_i projected on the sideways direction of NDT's own heading psi-bar_i (the mean heading over the step). A car cannot slide sideways, so a correct NDT keeps Y flat; if NDT's heading is off by an angle e, real forward motion shows up as sideways motion v sin e.
- C1(t) = C(t) minus C(t minus 1 s): the change over the last second, same for K1 and Y1. The alarm watches these.

Fault-free noise of the residuals (3 s windows, moving): C 0.021 deg, K 0.11 deg, Y 0.022 m. K is the noisiest because the steering model is the least exact witness.

The design choice is which quantities to compare. We cannot list every way a sensor fails, but we can list the sensors, so the residuals are chosen so that each sensor leaves its own pattern, the table: gyro moves C and K, NDT moves C and Y, steering only K.
""")
K.box(s, 0.55, 1.05, 6.2, 1.55, GREY_T)
K.text(s, 0.7, 1.08, 6.0, 0.35, [[('Vehicle model: kinematic bicycle, slip-aware', {'bold': True, 'color': PURPLE})]], size=14)
K.text(s, 0.7, 1.45, 6.0, 1.1, [eq('ẋ = v cos ψ ,    ẏ = v sin ψ', size=17),
                                eq('ψ̇ = ω_{k} = v tan δ ⁄ ( L (1 + A + B v^{2}) )', size=17)], space=4)
K.text(s, 0.55, 2.7, 6.2, 0.35, [[('Three estimates of the heading change', {'bold': True, 'color': PURPLE})]], size=14)
rows3 = [('ψ_{NDT}(t)', 'LiDAR scan matched to the map (NDT pose)'),
         ('G(t) = ∫ ω_{g} dt', 'integrated gyro rate'),
         ('W_{k}(t) = ∫ ω_{k} dt', 'steering δ + wheel speed v + car model'),
         ('S(t) = ∫ |v| dt', 'distance driven (used by the NDT error models)')]
for i, (e_, t_) in enumerate(rows3):
    y = 3.1 + i * 0.5
    K.text(s, 0.65, y, 3.0, 0.48, [eq(e_, size=16)], anchor=MID)
    K.text(s, 3.7, y, 3.1, 0.48, [t_], size=12, color=MUTED, anchor=MID)
K.box(s, 7.0, 1.05, 5.8, 2.95, TINT)
K.text(s, 7.15, 1.08, 5.6, 0.35, [[('Residuals', {'bold': True, 'color': PURPLE})]], size=14)
K.text(s, 7.15, 1.45, 5.6, 2.5, [
    eq('**C** = ψ_{NDT} − G', size=17) + [('      NDT vs gyro', {'size': 12, 'color': MUTED})],
    eq('**K** = W_{k} − G', size=17) + [('         steering vs gyro', {'size': 12, 'color': MUTED})],
    eq('**Y** = Σ_{i} ( −sin ψ̄_{i} Δx_{i} + cos ψ̄_{i} Δy_{i} )', size=16),
    [('sideways part of each NDT step: 0 for a car that cannot slide', {'size': 12, 'color': MUTED})],
    eq('alarm statistic:  C_{1}(t) = C(t) − C(t − 1 s);  same for K_{1}, Y_{1}', size=14)], space=5)
K.table(s, 7.0, 4.2, 5.8, [['fault in', 'C', 'K', 'Y'], ['gyro', '✓', '✓', '–'],
                           ['NDT (LiDAR)', '✓', '–', '✓'], ['steering', '–', '✓', '–']],
        [2.8, 1.0, 1.0, 1.0], size=15, rowh=0.38, first_bold=True)
K.box(s, 0.55, 5.95, 12.25, 0.9, TINT)
K.text(s, 0.75, 5.98, 11.9, 0.85, [[('We cannot list every way a sensor fails, but we can list the sensors. ', {'bold': True, 'color': PURPLE}),
                                    ('Residuals are chosen so that each sensor leaves its own pattern.', {})]], size=17, anchor=MID)

# ── 9 no lag ──────────────────────────────────────────────────────────────────────────────────
s = d.slide('No prediction lag: residuals exist when the data arrive', notes="""
This answers one of the main limitations raised at my comprehensive exam: a detector built on a predictive model is late by construction.

With a forecast residual, the fault has to physically move the vehicle away from what the model forecast, and that difference has to exceed the forecast's own error band, which is wide, because forecasting traffic is hard. Detection waits for the consequence to start.

An analytical residual compares two measurements of the same instant. No forecast, no horizon. The noise floor is the sensors' own. A 5-degree LiDAR yaw error appears in C at the next NDT update.

The numbers at the bottom are the live alarms. LiDAR mount faults: median 0.01 to 0.04 s per fault. Gyro bias: 0.11 to 0.21 s. Gyro scale and frozen gyro are different: they are invisible until the car turns. A scale error multiplies the turn rate, and 1.8 times zero is zero. A frozen gyro repeats its last reading; on a straight road that reading is about right, so it is wrong only once the car starts to turn. So the alarm comes at the first turn: median 2.1 s (scale) and 2.9 s (frozen) live, up to 35 to 40 s on a trial where the first turn came that late. That is physics, not lag: no detector can see these faults before the turn, and they cannot cause harm before it either (slide 13).

Comparison with the forecast residual (if asked). We replayed the same 56 recorded fault trials through the ego ST-GAT, alarming on its forecast residuals with a conformal score and CUSUM at 6 nominal alarms per hour, a looser operating point than ours, so it favours the ST-GAT. Medians, analytical vs forecast:
- LiDAR yaw 5 deg: 0.03 s vs 5.6 s.
- Gyro bias 0.08: 0.12 s vs 16 s.
- Gyro frozen: 6.7 s vs 26 s (both wait for the turn; the forecast waits for the turn to show in the motion).
- Gyro bias 0.03: 0.22 s vs about 60 s, and the forecast misses 2 of 6.
- Gyro scale: a tie at about 12 s; both have to wait for a turn, so not evidence either way.
- A sudden 1 m LiDAR shift does show in the forecast residual within half a second: the lag is for drifting faults, which is most of them.
(These are the offline numbers with the earlier thresholds; the current band is never later.)
""")
K.box(s, 0.55, 1.15, 5.9, 3.6, GREY_T)
K.text(s, 0.75, 1.25, 5.5, 0.5, [[('Forecast residual (before)', {'bold': True, 'size': 19, 'font': 'Play'})]])
K.text(s, 0.75, 1.85, 5.5, 0.6, [eq('r(t) = observed(t) − forecast made at t − H', size=16)])
K.text(s, 0.75, 2.55, 5.5, 2.1, ['The fault must first move the car away from the forecast.',
                                 'It must then exceed the forecast’s error band, which is wide.',
                                 'Detection waits for the consequence to begin.'], size=15, bullet=True, space=8)
K.box(s, 6.85, 1.15, 5.9, 3.6, TINT, PURPLE)
K.text(s, 7.05, 1.25, 5.5, 0.5, [[('Analytical residual (now)', {'bold': True, 'size': 19, 'font': 'Play', 'color': PURPLE})]])
K.text(s, 7.05, 1.85, 5.5, 0.6, [eq('r(t) = estimate_{1}(t) − estimate_{2}(t)', size=16)])
K.text(s, 7.05, 2.55, 5.5, 2.1, ['Two measurements of the same instant: no forecast, no horizon.',
                                 'Noise floor = the sensors’ own.',
                                 'A 5° LiDAR error shows at the next NDT update.'], size=15, bullet=True, space=8)
for i, (big, lab) in enumerate([('0.01–0.04 s', 'LiDAR mount faults: alarm after onset (live, median per fault)'),
                                ('0.1–0.2 s', 'gyro bias: alarm after onset (live)'),
                                ('first turn', 'gyro scale / frozen: invisible on a straight road, seen as soon as the car turns')]):
    K.stat(s, 0.55 + i * 4.15, 5.0, 3.9, 1.8, big, lab, fill=TINT, col=PURPLE, big_size=30, size=13)

# ── 10 detect ────────────────────────────────────────────────────────────────────────────────
s = d.slide('Detect: a band learned from fault-free driving', notes=f"""
Detection asks one question: is each residual still behaving the way it does in fault-free driving? The grey band is the answer for each of the three; an alarm is raised the moment any of them leaves its band.

What is plotted: a live fault-free drive from this week that was never used to set the bands. The blue line is the one-second change of each residual. It stays inside, with margin, in all three for the whole drive.

How the band is set (details for the paper, split conformal prediction):
- We take {HOURS:.1f} hours of fault-free driving: all 78 nominal drives on 26 routes, 7 drives with the LiDAR relay in the loop, and the part of every development trial before the fault starts. {N_CAL:,} one-second blocks.
- For each block and residual we record its score: the largest absolute one-second change within that second.
- The band edge for residual r (I call it q_r in the paper) is a rank in that list: the ceil((n+1)(1 − alpha/3))-th smallest score. If fault-free seconds are exchangeable, a new fault-free second exceeds it with probability at most alpha/3 for each residual, so at most alpha for the three together (Bonferroni).
- We use the strictest level these data support, alpha/3 = 1/(n+1), which makes the band edge the largest value seen in calibration: {Q[0]:.3f} deg for C1, {Q[1]:.3f} deg for K1, {Q[2]:.3f} m for Y1.
- Guarantee: at most {P_FA*100:.3f} percent of fault-free seconds raise an alarm, under {PER_H:.1f} false alarms per hour.
- A looser level, 0.1 percent per second, gave a slightly tighter band but alarmed on four real, tiny NDT jumps in fault-free stretches, so we kept the strict one.
- Held-out check: the six live fault-free drives plus the pre-fault part of the held-out trials, {HO['n_blocks']:,} seconds, never used for the band: no second crosses it, in any channel.
- Caveat: consecutive seconds are not independent, so exchangeability is approximate; the held-out check is what we lean on.
- The band replaced the earlier ad-hoc thresholds; detection on all 141 scored fault trials is never later than before, often earlier.

K has the widest band: the steering-based yaw rate is the least accurate witness, mostly from tyre slip in turns. C has the tightest: NDT and the gyro agree to a few hundredths of a degree per second.

This step only detects. It says something is wrong, not which sensor or how much.
""")
K.figure(s, FIG + 'conformal_band.png', 0.55, 0.98, w=12.2)
K.box(s, 0.55, 5.9, 12.25, 0.95, TINT)
K.text(s, 0.75, 5.92, 11.9, 0.9, [
    [('Band = the largest 1 s change in ', {}), (f'{HOURS:.1f} h of fault-free driving ({N_CAL_TR} drives)', {'bold': True}),
     ('. Guarantee: ', {}), (f'≤ {P_FA*100:.3f} % of fault-free seconds alarm (< {PER_H:.1f} per hour)', {'bold': True}),
     (f'. Held out: 0 of {HO["n_blocks"]:,} fault-free seconds cross it.', {})]], size=16, anchor=MID)

# ── 11 / 12 residuals under faults ────────────────────────────────────────────────────────────
s = d.slide('Under a fault: a 5° LiDAR mounting error', notes=f"""
What a mounting error is: the LiDARs sit on a sensor kit on the roof, and the software holds a calibrated transform that says exactly where each sensor sits and which way it points relative to the car (the extrinsic calibration). A mounting error means the sensor really points differently from what that calibration says: a bumped or loose bracket, a kit refitted after a repair, a bad recalibration. Every point of every scan is then placed 5 degrees rotated around the car. NDT still matches the map perfectly, because the whole scan is consistently rotated, so it reports the car 5 degrees rotated: a wrong but self-consistent answer that no self-check flags.

Top: the three heading estimates, rebased to zero 3 s before onset:
- black: psi_NDT, the heading from NDT (LiDAR matched to the map);
- dashed orange: G = integral of omega_g dt, the heading from the gyro;
- dotted aqua: W_k = integral of v tan(delta)/L dt, the heading from steering and speed through the car model (slip-aware: L (1 + A + B v^2) in the denominator).
Before onset they lie on top of each other. At onset NDT jumps by 5 degrees while the gyro and steering keep agreeing.

Below, the residuals' one-second changes with their bands (grey):
- C1, the 1 s change of C = psi_NDT − G, steps by 5 degrees at once: the alarm comes 0.02 seconds after onset.
- K1, the 1 s change of K = W_k − G, stays inside its band: neither of its sensors moved.
- Y1, the 1 s change of NDT's sideways motion, jumps and ramps: the car's real forward motion, seen in a heading rotated by 5 degrees, looks sideways (about v sin 5 deg, 0.9 m/s at 10 m/s).
C and Y with K quiet is NDT's signature, so the sensor is named without knowing the fault type.

The red line is when this car, with the AV stack alone, reached the road edge: 3.4 seconds. The alarm leaves over three seconds.

{LIDAR_NAMES}
""")
K.figure(s, FIG + 'witness_lidar.png', 0.45, 0.95, h=5.95)
K.card(s, 8.75, 1.1, 4.1, 2.25, 'What moves', ['C₁ steps by 5° at once.', 'K₁ stays quiet: gyro and steering agree.',
                                               'Y₁ ramps: forward motion seen in a rotated heading.'], size=14, fill=GREY_T, col=INK)
K.card(s, 8.75, 3.55, 4.1, 1.5, 'Signature: C + Y, not K', '→ NDT (LiDAR) is the faulty sensor.', size=15)
K.stat(s, 8.75, 5.25, 1.95, 1.6, '0.02 s', 'alarm', big_size=26)
K.stat(s, 10.9, 5.25, 1.95, 1.6, '3.4 s', 'harm, AV stack alone', big_size=26, fill=RED_T, col=RED)

s = d.slide('Under a fault: gyro scale ×1.8', notes="""
The gyro is a different picture. The gyro reads 1.8 times the true yaw rate. On a straight road that is 1.8 times zero, so nothing happens. When the car starts turning, about three seconds in, G, the integrated gyro, runs away from NDT and from the steering estimate, which keep agreeing.

Same symbols as before: psi_NDT black, G = integral of the gyro rate dashed orange, W_k = integral of the car-model yaw rate dotted aqua; C1, K1, Y1 the one-second changes of C = psi_NDT − G, K = W_k − G and NDT's sideways motion.

So C1 and K1 leave their bands together, and Y1 stays flat because NDT is fine. C and K with Y quiet is the gyro's signature. The alarm comes 3.7 seconds after onset, but less than a second after the fault first had any effect. The curves stop at 7.5 seconds because the heading error has grown so large that NDT stops matching altogether.

How a scale error happens in practice: a gyro's gain is temperature dependent and set by calibration; a wrong calibration constant or a failing sensor element gives a gain error. 1.8 is deliberately large.

The red line: harm with the AV stack alone, at 9.9 seconds. The fault that takes longer to detect is also the one that takes longer to hurt. That is the next slide.
""")
K.figure(s, FIG + 'witness_gyro.png', 0.45, 0.95, h=5.95)
K.card(s, 8.75, 1.1, 4.1, 2.25, 'What moves', ['Nothing on the straight: 1.8 × 0 = 0.', 'In the turn G runs away;',
                                               'NDT and steering keep agreeing.'], size=14, fill=GREY_T, col=INK)
K.card(s, 8.75, 3.55, 4.1, 1.5, 'Signature: C + K, not Y', '→ the gyro is the faulty sensor.', size=15)
K.stat(s, 8.75, 5.25, 1.95, 1.6, '3.7 s', 'alarm, < 1 s into the turn', big_size=26, size=12)
K.stat(s, 10.9, 5.25, 1.95, 1.6, '9.9 s', 'harm, AV stack alone', big_size=26, fill=RED_T, col=RED, size=12)

# ── 13 time left to act ──────────────────────────────────────────────────────────────────────
s = d.slide('The alarm comes before the harm, with time to act', notes="""
Every harmful control trial, on a log time axis. The blue dot is when our detector alarms on that recording, the red cross when the car, with the AV stack alone, was harmed. The grey bar between them is the time left to act.

The point: in every one of the 30 harmful trials the alarm comes first, at least 1.9 s before the harm, 4.7 s at the median.

Why that is not luck: harm is the car acting on a wrong belief, and the residuals measure exactly that wrong belief, the disagreement between sensors. A fault can only harm the car fast if it corrupts the belief fast, with a large or sudden error, and a large sudden error is what the residuals see first: the LiDAR faults alarm within hundredths of a second and harm in 2 to 7 s. A fault that stays invisible to the residuals is also not corrupting the belief yet: a gyro scale or frozen fault does nothing until the car turns, so it is detected late and it harms late, 4 to 20 s after the alarm.

The detection time and the harm time differ from fault to fault, but the order does not. Detection is never the bottleneck. What is tight is the time left on the fast faults, the LiDAR shift: 1.9 to 2.8 s. That is why the response must not wait for the prediction, which is the next part: what we do with that time.

Honest caveat: on route B the gyro faults leave about 4 s, because the turn that reveals the fault is the same turn that takes the car off the road.
""")
K.figure(s, FIG + 'detect_vs_harm.png', 0.45, 1.0, w=8.6)
K.stat(s, 9.3, 1.05, 3.55, 1.75, '≥ 1.9 s', 'between alarm and harm in every one of the 30 harmful trials (median 4.7 s)',
       fill=GREEN_T, col=GREEN, big_size=30, size=13)
K.card(s, 9.3, 2.95, 3.55, 2.15, 'Why',
       'Harm is the car acting on a wrong belief, and the residuals measure that belief error. Fast harm needs a large, sudden error, '
       'which shows at once.', size=13, fill=GREY_T, col=INK)
K.card(s, 9.3, 5.25, 3.55, 1.6, 'Slow faults, slow harm', 'Gyro scale / frozen: invisible until a turn, harmless until then.',
       size=13, fill=GREY_T, col=INK)

# ── 14 explain: carry the uncertainty ────────────────────────────────────────────────────────
s = d.slide('Explain: which sensor, how much, and how sure', notes="""
Once a residual has left its band we know something is wrong. Now we explain it.

Each sensor has a standard error model from the fault-diagnosis literature (Isermann 2006): the gyro a bias, a drift and a gain error; NDT a heading and a lateral offset, each possibly drifting; the steering an offset and a gain. And if none of these shapes fits, a free curve per sensor, so a fault we never modelled still gets a sensor, just not a name.

We fit every one of them to the three residuals at once and compare how well each explains the data. We do not pick one answer. Every explanation the data cannot rule out stays in the plausible set, with its fitted size. That is how uncertainty is carried: as a set of explanations, not one number.

And the set is used twice. Correct: undo the fitted error on that sensor's input. Predict: run the vehicle twin under each explanation in the set, and stop only if one of them leaves the road even when corrected.
""")
flow = [(0.55, 'Residuals', 'C, K, Y at 10 Hz', GREY_T, INK),
        (2.85, 'Outside the band', 'alarm: something is wrong', TINT, PURPLE),
        (5.15, 'Fit every error model', 'per sensor, to C, K, Y together', TINT, PURPLE),
        (7.45, 'Plausible set 𝒫', 'every explanation not ruled out, with its size θ̂', TINT, PURPLE)]
for x, h, b, fill, col in flow:
    K.box(s, x, 1.25, 2.05, 1.75, fill, None if col == INK else col)
    K.text(s, x + 0.1, 1.32, 1.9, 0.5, [[(h, {'bold': True, 'size': 15, 'color': col})]])
    K.text(s, x + 0.1, 1.9, 1.9, 1.05, [b], size=13)
for x in (2.6, 4.9, 7.2):
    K.arrow(s, x, 2.12, x + 0.25, 2.12, PURPLE, 2.5)
K.box(s, 10.1, 1.0, 2.7, 1.05, GREEN_T, GREEN)
K.text(s, 10.2, 1.03, 2.5, 1.0, [[('Correct: ', {'bold': True, 'color': GREEN}), ('undo θ̂ on the faulty input', {})]], size=14, anchor=MID)
K.box(s, 10.1, 2.25, 2.7, 1.05, BLUE_T, BLUE)
K.text(s, 10.2, 2.28, 2.5, 1.0, [[('Predict: ', {'bold': True, 'color': BLUE}), ('twin under each m ∈ 𝒫', {})]], size=14, anchor=MID)
K.arrow(s, 9.5, 1.9, 10.1, 1.55, GREEN, 2.5)
K.arrow(s, 9.5, 2.35, 10.1, 2.75, BLUE, 2.5)
K.table(s, 0.55, 3.55, 7.4, [['sensor', 'error model (each term optional)'],
                             ['gyro', 'bias + drift · t + gain · ω'],
                             ['NDT heading', 'offset + drift · t'],
                             ['NDT lateral', 'offset + drift · t'],
                             ['steering', 'offset + gain · δ'],
                             ['none of these', 'free curve (1 s knots): sensor named, shape not assumed']],
        [2.1, 5.3], size=14, rowh=0.42, first_bold=True)
K.box(s, 8.25, 3.55, 4.55, 2.6, GREY_T)
K.text(s, 8.4, 3.62, 4.3, 2.5, [[('Uncertainty is carried, not averaged away', {'bold': True, 'color': PURPLE})],
                                'We keep every explanation the data cannot rule out, each with its fitted size.',
                                'The response must be safe under all of them: stop only if one leaves the road even when corrected.'],
       size=14, space=8)
K.text(s, 0.55, 6.35, 12.2, 0.5, [[('Standard error models (Isermann 2006); the free curve covers shapes outside them.',
                                    {'italic': True, 'color': MUTED, 'size': 12})]])

# ── 15 the plausible set over time ───────────────────────────────────────────────────────────
s = d.slide('Every 0.1 s: what each plausible explanation predicts', notes="""
This is the uncertainty, made visible, on one trial: a gyro bias of 0.08 rad/s. Each panel is one re-run of the explanation, every tenth of a second from the alarm (0.1 s after onset), as a new NDT pose arrives. The black line at 0 is the onset; the dashed blue line is "now" for that panel. Black dots are what has been measured so far; the faint grey dots are what will be measured later, which the test has not seen yet.

Each coloured line is one explanation in the plausible set, drawn forward: what C would do if that explanation were true, given the sensor inputs. The thick blue line is the one selected at that step, the best fit.

At 0.1 s, five explanations fit the first few samples equally well, and their predictions disagree wildly: the true heading error could be 20 degrees in 4 seconds, or 40, or curve back. A decision taken here on the single best fit would be a guess. By 0.3 s the extreme ones are ruled out; by 0.9 s the four that are left all predict nearly the same future, and they agree with what later happens (the grey dots).

That is why the decision waits until the answer settles (at most 6 s) and is made safe under every explanation still in the set, not just the best one. The correction does not wait: the gyro is replaced the moment it is named, at the first step.

Selection criterion (small print on the slide): BIC, the Bayesian information criterion, BIC_m = J_m / s^2 + p_m ln N. J is the weighted squared fit error, s^2 the noise scale (the fault-free noise, inflated if even the best model fits worse than that), p the number of parameters, N the number of residual samples. Lower is better: a good fit is rewarded, extra parameters are penalised. An explanation stays plausible while it is within 10 of the best; the sensor is named when every other sensor's best explanation is at least 10 worse. 10 is Kass and Raftery's "very strong evidence", fixed before any trial was scored. Settled: the best explanation's predicted effect changes by less than 10 percent over 0.5 s.
""")
K.figure(s, FIG + 'plausible_fan.png', 0.45, 1.0, w=12.4)
K.text(s, 0.55, 6.6, 12.2, 0.4, [eq('Plausible = within 10 of the best by BIC_{m} = J_{m} ⁄ s^{2} + p_{m} ln N  (fit error + a penalty per parameter; Kass & Raftery 1995).',
                                    size=12, color=MUTED, font='Arial')])

# ── 16 model vs residuals ────────────────────────────────────────────────────────────────────
s = d.slide('Selected model vs measured residuals', notes="""
What the selected model looks like against the data at the decision. Grey dots are the measured residuals, blue the selected model: solid over the window the test used at the decision, dashed beyond it, where it is a prediction.

Left, the LiDAR yaw fault: the selected model is an NDT heading-and-lateral offset, one step. It reproduces the 5-degree step in C, the flat K, and the ramp in Y, and keeps predicting Y correctly seconds after the decision.

Right, the gyro scale fault: the selected model is a gyro gain error. It reproduces C and K growing together through the turn, and the prediction after the decision holds closely. The small Y drift it does not explain, a few centimetres, is the simulated car's rear-axle slip in the turn, not the fault.

This is the model that is then undone on the sensor input, and put into the twin.
""")
K.figure(s, FIG + 'model_fit.png', 0.45, 1.0, w=12.4)

# ── 17 outside the library ───────────────────────────────────────────────────────────────────
s = d.slide('Faults outside the library: the sensor is still found', notes="""
The claim "we list sensors, not faults" has to be tested on faults we did not model. We injected 13 fault shapes that are in none of the error models into 19 recorded fault-free drives, at onsets every 20 seconds: 1274 injections, open loop (the recorded drive is corrupted after the fact; the car does not react).

Of those detected, the right sensor is named 94 percent of the time, 1049 of 1113. The old fixed library of six fault shapes managed 84 percent on the same kind of test. Steering faults, which the old library could not even detect, are now found.

The 13 shapes and how they could happen:
- gyro oscillating error (0.03 rad/s sine, 4 s period): vibration coupling into the sensor, a loose mount.
- gyro intermittent (0.04 rad/s, on 1 s / off 1 s): a bad connector or a sensor resetting.
- gyro drift (bias growing 0.01 rad/s every second): temperature drift of a cheap MEMS gyro.
- gyro bias + scale together (0.02 rad/s and −20 %): a wrong calibration of both constants.
- gyro latency (0.3 s late): a congested bus or a driver buffering samples.
- NDT heading drift (0.3 deg per second): the matching slowly slipping along a featureless stretch.
- NDT oscillating heading (1.5 deg, 3 s period): matching flipping between two similar map features.
- NDT heading + lateral step together (1.5 deg and 0.5 m): a mount error with both rotation and shift.
- NDT lateral drift (0.2 m per second): slow slip in a tunnel or along a uniform wall.
- NDT step along the direction of travel (1.5 m): matching locked one structure ahead (repetitive facades).
- NDT latency (0.3 s late): an overloaded localization computer.
- steering offset (2 deg): a misaligned steering sensor after a repair or alignment.
- steering gain (−30 %): a wrong steering-ratio calibration.

Questions to expect:
- "Why is the along-track step missed half the time?" None of the residuals is sensitive to an error along the direction of travel: C and Y look at heading and sideways motion. It is also the least harmful direction for lane keeping; an along-track residual (NDT distance against wheel odometry, S) is the obvious extension.
- "Latency?" A delay looks like small noise until the car turns sharply; detected 70 percent (gyro) and 70 percent (NDT) of the time, and when detected, named right.
- "What does 'wrong sensor' cost?" In closed loop the wrong correction is applied, and the twin's prediction under that wrong explanation decides whether to stop. The main wrong-sensor cases are the oscillating NDT heading (a gyro bias also fits a slice of a sine) and NDT heading drift.
- "Oscillating faults?" The sensor is right, but the future of a sine cannot be extrapolated from a fit; the prediction band is wide. That is where a stop would be the safe answer.
- "Is open loop fair?" It tests detection and isolation only. A live test of 2 to 3 of these shapes is in the backlog. For how offline transfers to live: offline and live decisions agreed on 54 of 57 live trials.
- "Thresholds?" Scored with the current band; on the 13 drives scored earlier with the old thresholds the number is the same, 94.5 percent.
""")
K.figure(s, FIG + 'out_of_library.png', 0.45, 1.0, w=8.3)
K.stat(s, 9.0, 1.0, 3.85, 1.7, '94 %', 'right sensor, of 1 113 detected unmodelled faults (old library: 84 %)')
K.stat(s, 9.0, 2.85, 3.85, 1.55, '13 shapes', '1 274 open-loop injections into 19 fault-free drives', fill=GREY_T, col=INK, big_size=30)
K.text(s, 9.0, 4.55, 3.85, 2.3, ['Not caught: NDT step along the direction of travel; sensor latency.',
                                 'Offline today; live test of unmodelled faults is in the backlog.'],
       size=13, bullet=True, space=6)

# ── 18 live tests: what we tested ────────────────────────────────────────────────────────────
s = d.slide('Live tests: the supervisor in the loop', notes=f"""
Now the live results. Everything so far was the method; here the supervisor runs live, alongside Autoware in AWSIM, and actually corrects the sensor inputs or stops the car.

Set-up: two routes through the Nishishinjuku map (route A, goal_007; route B, goal_012), three trials per route per fault, so six live trials per fault: 54 fault trials and 6 fault-free drives. For each fault there is a control arm: the same fault on the same routes with the AV stack alone (the harm results earlier).

The faults:
- Gyro: bias 0.03 rad/s (a real fault that does no harm: does the supervisor leave it alone or correct it harmlessly?), bias 0.08 rad/s, scale x1.8, frozen. Each gyro trial has three fault episodes, timed before turns, so the supervisor has to detect, correct, release and re-arm three times per drive: 18 to 21 episodes per fault.
- LiDAR: mount shift 1 m and mount yaw 5 deg on the whole sensor kit, yaw 2 deg on the kit (a harmless control), yaw 5 deg on the top LiDAR only, and the range cut to 8 m (fog-like), which leaves NDT with too little structure to match. One 60 s fault per drive, starting while moving at 6+ m/s, away from turns and traffic lights.
- Fault-free: 6 drives, 6.25 km, to measure what the supervisor costs when nothing is wrong.

{LIDAR_NAMES}
""")
K.table(s, 0.55, 1.1, 12.25, [
    ['sensor', 'fault', 'what it does', 'live trials'],
    ['gyro', 'bias 0.03 rad/s', 'harmless control: real error, no harm without a response', '6 (21 episodes)'],
    ['gyro', 'bias 0.08 rad/s', 'adds 4.6 °/s to the measured turn rate', '6 (21 episodes)'],
    ['gyro', 'scale ×1.8', 'reads 1.8 × the true turn rate: silent on straights', '6 (18 episodes)'],
    ['gyro', 'frozen', 'repeats its last reading', '6 (18 episodes)'],
    ['LiDAR', 'shift 1 m, all', 'whole sensor kit mounted 1 m off sideways', '6'],
    ['LiDAR', 'yaw 2°, all', 'harmless control: kit rotated 2°', '6'],
    ['LiDAR', 'yaw 5°, all', 'kit rotated 5°', '6'],
    ['LiDAR', 'yaw 5°, top only', 'only the top LiDAR rotated; side LiDARs correct', '6'],
    ['LiDAR', 'range 8 m, all', 'sees only 8 m (fog): NDT loses the map', '6'],
    ['none', 'fault-free', 'cost of the supervisor when nothing is wrong', '6 (6.25 km)'],
], [1.3, 2.4, 6.4, 2.15], size=13, rowh=0.42, first_bold=True)
K.text(s, 0.55, 6.25, 12.2, 0.6, [[('2 routes × 3 trials per fault; each fault also run with the AV stack alone (control arm). '
                                    'Gyro faults: 3 episodes per drive, before turns. LiDAR faults: one 60 s fault while moving.',
                                    {'color': MUTED})]], size=13)

# ── 19-21 videos ─────────────────────────────────────────────────────────────────────────────
VIDEOS = [
    ('gyro_frozen', 'Live: gyro frozen', """
Left: the AV stack alone; right: the same fault on the same route with the supervisor live. These are two real recordings from AWSIM, not simulations. The filled car is where the car really is (simulator ground truth); the dashed outline is where the stack believes it is (the EKF). The panel on the right lists the supervisor's events as they happen. The strip at the bottom is each car's offset from its path, with the lane-exit lines.

Gyro frozen at onset. Alone: the belief cannot turn, so when the road turns the stack thinks the car is going straight and steers it out of the lane at 5.9 s, and it ends stuck. With the supervisor: alarm at 1.2 s, the gyro named at the same step and replaced by the car-model yaw rate; the belief keeps following the car. At 3.7 s the fit settles. The fitted model is "gyro scale": a frozen gyro reads zero change while the car turns, which is a scale of zero, so the scale model describes it. The twin then predicts carrying on would leave the lane at 6.6 s and the corrected car stays within 0.18 m: decision correct. The car drives on.
"""),
    ('lidar_yaw5', 'Live: LiDAR mount rotated 5°', """
Same layout. The whole LiDAR kit is rotated 5 degrees. Alone: NDT, and so the belief, is rotated; the controller steers the real car toward the road edge, which it reaches at 3.4 s. With the supervisor: alarm and sensor named at 0.1 s, and the LiDAR clouds are rotated back by the current estimate from that moment, refitted every 0.5 s. At 2.6 s the fit settles on an NDT heading step plus a drift; the twin predicts harm at 5 s for carrying on, and the corrected car stays within 0.27 m: decision correct. The belief (dashed) stays on the real car.
"""),
    ('gyro_scale', 'Live: gyro scale ×1.8', """
The gyro reads 1.8 times the true turn rate. Alone: nothing happens on the straight; in the turn the belief over-rotates and the stack steers the car wide, out of the lane at 9.9 s. With the supervisor: the alarm comes at 2.6 s, as the turn begins; the gyro is replaced at once. The fit settles at 4.5 s on gyro bias plus scale; the twin predicts harm at 6.1 s for carrying on and the corrected car within 0.18 m: correct. It drives through the turn on the car-model yaw rate, and the correction is released when the fault goes away.
"""),
]
TWIN_NOTE = (
    "\n\nVisual markers: F = fault injected, A = alarm (the sensor is named and the correction starts at the same "
    "step), D = fault fitted and the twin's predictions; R = correction released. The banners flash at each event. "
    "From D on, the right map and the strip show the twin's roll-forward for every plausible explanation: orange "
    "dashed = carry on, blue = corrected. These paths were recomputed offline by replaying the recording through "
    "the supervisor up to the decision (the live log keeps only each prediction's summary); the replayed verdicts "
    "match the live ones (gyro frozen 18/18, gyro scale 12/14, LiDAR 8/10; for the LiDAR trial the replay is made to "
    "settle at the live decision's data time, because on its own it settles later).")
for name, ttl, notes in VIDEOS:
    s = d.slide(ttl, notes=notes + TWIN_NOTE)
    mp4, png = os.path.join(MEDIA, name + '.mp4'), os.path.join(MEDIA, name + '.png')
    w = 12.0
    h = w * 7.2 / 12.8
    s.shapes.add_movie(mp4, Inches(0.65), Inches(0.95), Inches(w), Inches(h), poster_frame_image=png, mime_type='video/mp4')

# ── 22 live results ──────────────────────────────────────────────────────────────────────────
s = d.slide('Live results: harm with and without the supervisor', notes="""
The summary of the live tests. For each fault: how many trials were harmed with the AV stack alone (the control arm), how many with the supervisor live, what the supervisor did, how fast it alarmed, and the largest offset from the path, alone versus with the supervisor.

Headline: harm in 30 of 48 control trials, 4 of 54 with the supervisor. Every gyro fault, harmful or not, was detected, attributed to the gyro and corrected, with no harm. The harmless controls (gyro bias 0.03, LiDAR yaw 2 deg) were corrected harmlessly: no stop, offsets smaller than without the supervisor. No false alarm in 6.25 km of fault-free driving.

The four harmful live trials, honestly:
- LiDAR shift 1 m, route B, trial 1: corrected at once, but the car touched the edge 53.5 s later, near the end of the 60 s fault; the residual of the correction drifted. The other five held, with offsets of 0.24 to 0.46 m.
- LiDAR yaw 5 deg on the top LiDAR only, route A, three trials: these trace to a logic bug, not the method: after NDT was lost and came back, the supervisor waited 10 s to re-arm, and the fault took the car in that gap. The re-arm was fixed on 10 December (re-arm 2 s after NDT returns); replaying those recordings through the fixed code gives a correction at 4.2 to 4.8 s. They will be re-run live.

Stops: 5 in total. Two on yaw-top-5 (route A, part of the bug above). Three on the 8 m range cut: there NDT goes silent, there is no reference left to check a correction against, so the supervisor stops by rule. That is the expected cost, and it is also a finding about localization today: when the LiDAR map match is lost, nothing in the stack can tell a good belief from a bad one.

Detection delays here are the live run's (earlier thresholds); the current band is never later.
""")
K.table(s, 0.55, 1.05, 12.25, [
    ['fault', 'harmful, AV stack alone', 'harmful, + supervisor', 'supervisor action', 'alarm (median)', 'peak offset (m), alone → +sup.'],
    ['gyro bias 0.03 (harmless)', '0 / 6', '0 / 6', 'correct 6', '0.21 s', '0.46 → 0.07'],
    ['gyro bias 0.08', '2 / 6', '0 / 6', 'correct 6', '0.11 s', '1.00 → 0.10'],
    ['gyro scale ×1.8', '6 / 6', '0 / 6', 'correct 6', '2.1 s', '2.94 → 0.04'],
    ['gyro frozen', '6 / 6', '0 / 6', 'correct 6', '2.9 s', '2.12 → 0.06'],
    ['LiDAR shift 1 m, all', '7 / 7', '1 / 6', 'correct 6', '0.02 s', '0.84 → 0.43'],
    ['LiDAR yaw 2°, all (harmless)', '0 / 7', '0 / 6', 'correct 6', '0.01 s', '0.41 → 0.18'],
    ['LiDAR yaw 5°, all', '7 / 7', '0 / 6', 'correct 6', '0.04 s', '0.78 → 0.29'],
    ['LiDAR yaw 5°, top only', '2 / 2', '3 / 6 *', 'correct 4, stop 2', '0.32 s', '0.71 → 0.82'],
    ['LiDAR range 8 m, all', '0 / 1', '0 / 6', 'monitor 3, stop 3', '0.42 s', '0.20 → 0.20'],
    ['total', '30 / 48', '4 / 54', '', '', ''],
], [3.1, 2.0, 1.85, 2.0, 1.4, 1.9], size=12, rowh=0.4, first_bold=True)
K.text(s, 0.55, 5.6, 12.2, 1.3, [
    [('Fault-free: ', {'bold': True}), ('6 drives, 6.25 km: 0 alarms, 0 stops.', {})],
    [('* ', {'bold': True}), ('a re-arm bug after NDT came back (fixed 10 Dec; the recordings replayed through the fixed code are corrected). '
                              'Range 8 m: NDT silent, nothing to check a correction against, so stop by rule.', {'color': MUTED})]],
    size=13, space=4)

# ── backup: when stopping at once is right ───────────────────────────────────────────────────
s = d.slide('Backup: what if stopping at once is the right call?', notes="""
The objection to correcting first: if a stop was needed immediately, waiting for the prediction costs time. Two answers.

First, we do not replace the stack's own safety functions. Emergency braking and the obstacle stop stay on and keep their own triggers; our supervisor never overrides them. A situation where an immediate stop is right because something is in the way is handled by them, exactly as without us.

Second, for the case we add, a faulty belief steering the car off the road with nothing in the way, the correction is itself the fastest protective action. Why 0.3 s: the correction command goes out at the same 0.1 s step at which the sensor is named; 0.3 s is the time we budget for it to take effect: the relay applies it to the next sensor message (LiDAR scans come at 10 Hz, so up to 0.1 s), NDT has to match the corrected scan, and the EKF has to take the new pose or rate in. The twin assumes the same 0.3 s, so its predictions include that latency. (In the first live trials the command went out 2.3 s late because it waited for the early check; that was fixed, and live it now goes out at the naming step.)

An early check runs the twin with the correction at that same moment, and stops at once if even the corrected car leaves the road. The full prediction then refines this.
""")
K.card(s, 0.55, 1.2, 5.9, 2.6, 'The stack’s own safety functions stay on',
       ['Emergency braking and obstacle stop keep their own triggers.', 'The supervisor never overrides them.'], size=16,
       fill=GREY_T, col=INK)
K.card(s, 6.85, 1.2, 5.9, 2.6, 'The correction is the fastest protection',
       ['Sent at the step the sensor is named; in effect within 0.3 s (relay, next LiDAR scan at 10 Hz, NDT and EKF update).',
        'Early check at that moment: if even the corrected car leaves the road, stop now.'],
       size=16, fill=GREEN_T, col=GREEN)

# ── backup: calibration scores ───────────────────────────────────────────────────────────────
s = d.slide('Backup: how the band is set', notes=f"""
The calibration scores behind the band. For each of the {N_CAL:,} fault-free seconds and each residual, the largest absolute one-second change within that second; the count axis is logarithmic. The red line is the band edge: with alpha/3 = 1/(n+1) it is the largest score seen, {Q[0]:.3f} deg, {Q[1]:.3f} deg and {Q[2]:.3f} m. Split conformal: a new fault-free second exceeds it with probability at most 1/(n+1) per residual, at most {P_FA*100:.3f} percent for the three. The long thin tail is why a looser level cut into real small NDT jumps.
""")
K.figure(s, FIG + 'conformal_hist.png', 0.6, 1.2, w=12.1)

# ── backup: horizon ──────────────────────────────────────────────────────────────────────────
s = d.slide('Backup: how far must the twin look ahead?', notes="""
Today the supervisor decides once, when the fit settles, so that one prediction must cover the whole fault: 60 s is the fault window and the scoring window, not a safety derivation.

Single shot, from the live logs: the earliest harm the twin predicted under carry-on came a median 5.3 s after the decision, 12.6 s at the 90th percentile, 24.5 s at most. With a shorter single-shot horizon the twin would have seen no harm and carried on uncorrected in 55 of 100 decisions at 5 s, 16 at 10 s, 5 at 20 s. So a single shot needs about 30 s.

Rolling: re-predict every Delta seconds while correcting. If the check at t_k certifies the next H seconds safe and the next check fails, the stop starts at t_k + Delta + T_lat and must finish inside the certified window: H >= Delta + T_lat + T_act + T_stop(v). The compute latency grows with H: T_lat = k (H + T_w), with k = |P| |A| c / W: |P| plausible explanations (median 7, max 9), |A| = 2 actions, W = 6 workers, c = 0.026 s of compute per simulated second (one rollout runs about 38 times faster than real time), T_w = 15 s of warm-up per rollout. k = 0.06. Solving: H_min = (Delta + k T_w + T_act + T_stop) / (1 - k): 7.2 s at Delta = 1 s, 8.3 s at Delta = 2 s, at 11 m/s with 2.4 m/s^2 braking (4.6 s to stop). So 10 s rolling is just above the minimum.

Cost: the pool is busy a fraction k (H + T_w) / Delta of the time: 10 s every 2 s keeps 75 percent of the pool busy, against one 4-second burst for the single 60 s decision. Starting rollouts from the current state instead of a 15 s warm-up cuts that to 30 percent.

The upper limit on H is the twin's accuracy far ahead, not compute: the one live harm under correction (LiDAR shift 1 m, route B) came 53.5 s in, after the 60 s prediction said safe. A rolling check would re-predict with the refitted correction.

Dynamic version: recompute H at every check from the current speed and plausible-set size, re-check at once when the corrected residuals leave their band, and lengthen Delta while they stay quiet.
""")
K.box(s, 0.55, 1.1, 6.0, 2.9, GREY_T)
K.text(s, 0.75, 1.15, 5.7, 0.4, [[('Single decision (today)', {'bold': True, 'color': INK})]], size=16)
K.table(s, 0.75, 1.6, 5.6, [['horizon (s)', '5', '10', '20', '30'],
                            ['decisions that would carry on uncorrected', '55', '16', '5', '3']],
        [2.8, 0.7, 0.7, 0.7, 0.7], size=12, rowh=0.45, first_bold=True)
K.text(s, 0.75, 2.75, 5.7, 1.2, ['Earliest predicted harm after the decision: median 5.3 s, p90 12.6 s.',
                                 '→ one-shot needs ≈ 30 s; 60 s = the fault window.'], size=13, bullet=True, space=4)
K.box(s, 6.85, 1.1, 5.95, 2.9, TINT, PURPLE)
K.text(s, 7.05, 1.15, 5.6, 0.4, [[('Rolling check every Δ', {'bold': True, 'color': PURPLE})]], size=16)
K.text(s, 7.05, 1.6, 5.6, 2.3, [eq('H ≥ Δ + T_{lat} + T_{act} + T_{stop}(v)', size=16),
                                eq('T_{lat} = k (H + T_{w}),   k = |𝒫| |A| c ⁄ W ≈ 0.06', size=15),
                                eq('H_{min} = (Δ + k T_{w} + T_{act} + T_{stop}) ⁄ (1 − k)', size=16),
                                [('7.2 s at Δ = 1 s, 8.3 s at Δ = 2 s (11 m/s, 2.4 m/s²)', {'size': 13, 'color': MUTED})]],
       space=6)
K.card(s, 0.55, 4.2, 6.0, 2.6, 'Cost and limits',
       ['Pool busy k (H + T_w) ⁄ Δ: 10 s every 2 s → 75 %; one 60 s decision → one 4 s burst.',
        'Far-ahead twin error limits H: the one live harm under correction came at 53.5 s.'], size=14,
       fill=GREY_T, col=INK)
K.card(s, 6.85, 4.2, 5.95, 2.6, 'Dynamic horizon (proposal)',
       ['H from the current speed and plausible-set size, at every check.',
        'Re-check at once if corrected residuals leave their band; lengthen Δ while quiet.'], size=14,
       fill=GREEN_T, col=GREEN)

print(d.save(OUT))
