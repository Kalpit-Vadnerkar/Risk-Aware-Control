"""Update the 12/04/26 advisor deck: new Fault-to-Response story slides in the existing template."""
import copy
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR, MSO_AUTO_SIZE
from pptx.enum.shapes import MSO_SHAPE, MSO_CONNECTOR

A = 'assets/'
PURPLE = RGBColor(0x70, 0x30, 0xA0)
INK = RGBColor(0x1B, 0x1B, 0x1B)
MUTED = RGBColor(0x5D, 0x67, 0x6C)
TINT = RGBColor(0xE8, 0xDF, 0xF2)
ORANGE_T = RGBColor(0xFF, 0xF1, 0xE0)
ORANGE = RGBColor(0xE8, 0x77, 0x22)
GREEN = RGBColor(0x2E, 0x7D, 0x4F)
GREEN_T = RGBColor(0xE3, 0xF1, 0xE8)
RED = RGBColor(0xB2, 0x3A, 0x30)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
GREY_T = RGBColor(0xF2, 0xF2, 0xF0)

prs = Presentation('orig.pptx')
old = list(prs.slides)
layout = old[13].slide_layout
sldnum_xml = [sh._element for sh in old[13].shapes if sh.is_placeholder][0]


def new_slide(title, notes=''):
    s = prs.slides.add_slide(layout)
    for ph in list(s.placeholders):
        ph._element.getparent().remove(ph._element)
    s.shapes._spTree.append(copy.deepcopy(sldnum_xml))
    tb = s.shapes.add_textbox(Inches(0.14), Inches(0.15), Inches(11.4), Inches(0.6))
    tf = tb.text_frame
    tf.margin_left = tf.margin_top = tf.margin_bottom = 0
    tf.word_wrap = True
    tf.auto_size = MSO_AUTO_SIZE.NONE
    tf.paragraphs[0].alignment = PP_ALIGN.LEFT
    r = tf.paragraphs[0].add_run()
    r.text = title
    r.font.name, r.font.size, r.font.color.rgb = 'Play', Pt(34 if len(title) < 44 else 30), PURPLE
    if notes:
        s.notes_slide.notes_text_frame.text = notes
    return s


def text(s, x, y, w, h, paras, size=16, color=INK, font='Arial', anchor=None, align=None, space=6):
    """paras: list of str or list of runs [(text, {bold, italic, color, size, font})]"""
    tb = s.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = Inches(0.05)
    tf.margin_top = tf.margin_bottom = Inches(0.03)
    if anchor:
        tf.vertical_anchor = anchor
    for i, p in enumerate(paras):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.space_after = Pt(space)
        if align:
            para.alignment = align
        runs = [(p, {})] if isinstance(p, str) else p
        for t, o in runs:
            r = para.add_run()
            r.text = t
            r.font.name = o.get('font', font)
            r.font.size = Pt(o.get('size', size))
            r.font.bold = o.get('bold', False)
            r.font.italic = o.get('italic', False)
            r.font.color.rgb = o.get('color', color)
    return tb


def box(s, x, y, w, h, fill, line=None, shape=MSO_SHAPE.ROUNDED_RECTANGLE):
    b = s.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    b.fill.solid()
    b.fill.fore_color.rgb = fill
    if line is None:
        b.line.fill.background()
    else:
        b.line.color.rgb = line
        b.line.width = Pt(1.25)
    b.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        b.adjustments[0] = 0.06
    return b


def stat(s, x, y, w, h, big, label, fill=TINT, col=PURPLE):
    box(s, x, y, w, h, fill)
    text(s, x + 0.2, y + 0.15, w - 0.4, 0.9, [[(big, {'size': 44, 'bold': True, 'color': col, 'font': 'Play'})]])
    text(s, x + 0.2, y + 1.1, w - 0.4, h - 1.2, [label], size=15)


def table(s, x, y, w, rows, colw, size=14, hl=(), rowh=0.38, first_bold=False):
    shp = s.shapes.add_table(len(rows), len(rows[0]), Inches(x), Inches(y), Inches(w), Inches(rowh * len(rows)))
    tbl = shp.table
    tblPr = tbl._tbl.tblPr
    for k in ('bandRow', 'firstRow'):
        tblPr.set(k, '0')
    st = tblPr.find('{http://schemas.openxmlformats.org/drawingml/2006/main}tableStyleId')
    if st is not None:
        st.text = '{5940675A-B579-460E-94D1-54222C63F5DA}'  # No Style, Table Grid
    for j, cw in enumerate(colw):
        tbl.columns[j].width = Inches(cw)
    for i, row in enumerate(rows):
        tbl.rows[i].height = Inches(rowh)
        for j, val in enumerate(row):
            c = tbl.cell(i, j)
            c.margin_left = c.margin_right = Inches(0.06)
            c.margin_top = c.margin_bottom = Inches(0.03)
            c.vertical_anchor = MSO_ANCHOR.MIDDLE
            c.fill.solid()
            c.fill.fore_color.rgb = TINT if i == 0 else (ORANGE_T if i in hl else WHITE)
            tf = c.text_frame
            tf.word_wrap = True
            runs = [(val, {})] if isinstance(val, str) else val
            p = tf.paragraphs[0]
            for t, o in runs:
                r = p.add_run()
                r.text = t
                r.font.name = o.get('font', 'Arial')
                r.font.size = Pt(o.get('size', size))
                r.font.bold = o.get('bold', i == 0 or (first_bold and j == 0))
                r.font.italic = o.get('italic', False)
                r.font.color.rgb = o.get('color', INK)
    return tbl


def pic(s, f, x, y, w=None, h=None):
    return s.shapes.add_picture(A + f, Inches(x), Inches(y), Inches(w) if w else None, Inches(h) if h else None)


def movie(s, f, poster, x, y, w, h):
    return s.shapes.add_movie(A + f, Inches(x), Inches(y), Inches(w), Inches(h), poster_frame_image=A + poster, mime_type='video/mp4')


EQ = {'font': 'Cambria Math', 'size': 18}
NEW = {}

# ---------------------------------------------------------------- N1 story
s = new_slide('Since last meeting: the story in one slide', notes=(
    "The headline has changed since October. The question is no longer whether we can detect a sensor fault or stop safely. "
    "Stock Autoware already has stops. The question is whether the car can keep driving, correctly, while one of its sensors is wrong, "
    "and stock Autoware cannot do that. Our framework compares three witnesses of the same motion, explains a disagreement with one "
    "statistical test over six fault models, replays Autoware's own loop in a digital twin to see where the car would go, and keeps the "
    "gentlest response that stays in lane. In 26 of 30 consequential trials the car is kept driving and in lane with the faulty sensor "
    "taken out and corrected. One more needed a stop. No harmless drive was stopped. Prevention is still a twin counterfactual: the live "
    "test in Autoware is the next step."))
text(s, 0.62, 0.95, 12.1, 1.3, [
    [('Keep the car driving when a sensor goes wrong. ', {'bold': True, 'size': 20}),
     ('Compare three witnesses of the same motion; the moment one disagrees, take it out of Autoware\'s position estimate. '
      'Explain the disagreement with one test over six fault models, replay Autoware\'s own loop to see where the car would go, '
      'and keep the gentlest response that stays in lane. Stopping is the last resort.', {'size': 18})]])
stat(s, 0.62, 2.55, 3.9, 2.3, '26 / 30', 'consequential fault trials where the car is kept driving and in lane: sensor taken out and corrected, no stop')
stat(s, 4.72, 2.55, 3.9, 2.3, '1 / 30', 'needed a stop (the last resort). 3 not prevented: 1 dev IMU, 2 held-out LiDAR', fill=ORANGE_T, col=ORANGE)
stat(s, 8.82, 2.55, 3.9, 2.3, '0', 'harmless drives stopped. A harmless fault costs about 1 s of a held-out sensor', fill=GREEN_T, col=GREEN)
text(s, 0.62, 5.1, 12.1, 1.7, [
    [('Faults: ', {'bold': True}), ('IMU (gyro bias, scale, frozen) and LiDAR (mounting yaw / shift, dropout, delay, noise, range, sector). 58 dev trials + 29 held-out.', {})],
    [('Measured vs simulated: ', {'bold': True}), ('detection, fault explanation and consequence prediction are checked against what really happened. Prevention is replayed in the twin; the live supervisor in Autoware is next.', {})],
    [('Since October: ', {'bold': True}), ('v1 hand-written rules → v2, one statistical test; LiDAR faults added; "act at the alarm"; evaluator frozen for the IMU sweep.', {})]],
    size=15)
NEW['story'] = s

# ---------------------------------------------------------------- N2 stock autoware
s = new_slide('What stock Autoware does under the same faults', notes=(
    "Why not just rely on Autoware's own emergency handling? Across 34 consequential trials, Autoware's own minimum-risk stop came before "
    "the car left the lane or reached the road edge exactly once. In 8 it came after, and in 25, every LiDAR fault, it never came at all. "
    "Its error monitors do fire, but in this configuration they are not wired to a stop. And even a perfect stop has a physical limit: "
    "at 9 to 11 m/s a LiDAR mounting error puts the car over the edge 2 to 3 seconds after onset. A stop issued at the same moment our "
    "framework decides prevents only 4 of 10 held-out LiDAR consequences. So the contribution is not a better stop; it is keeping the car "
    "functional by taking the faulty sensor out and correcting it."))
stat(s, 0.62, 1.05, 3.9, 2.2, '1 / 34', "consequential trials where Autoware's own emergency stop came before the lane exit or road edge", fill=ORANGE_T, col=ORANGE)
stat(s, 4.72, 1.05, 3.9, 2.2, '8 / 34', 'where it came, but after the car had already left', fill=GREY_T, col=INK)
stat(s, 8.82, 1.05, 3.9, 2.2, '25 / 34', 'where it never came: every LiDAR fault. Its monitors fire but are not wired to a stop', fill=GREY_T, col=INK)
box(s, 0.62, 3.55, 12.1, 3.2, TINT)
text(s, 0.85, 3.7, 11.6, 3.0, [
    [('Stopping is not enough either', {'bold': True, 'size': 20, 'color': PURPLE})],
    [('At 9–11 m/s a LiDAR mounting error puts the car over the edge ', {}), ('2–3 s after onset', {'bold': True}), ('.', {})],
    [('A stop at the same decision time prevents ', {}), ('17/17', {'bold': True}), (' dev IMU consequences but only ', {}), ('4/10', {'bold': True}),
     (' held-out LiDAR ones: braking cannot beat the deadline.', {})],
    [('Holding the faulty sensor out at the alarm (≈0.3 s) and correcting it prevents ', {}), ('8/10', {'bold': True}), (' of those.', {})],
    [('→ The contribution is keeping the vehicle functional, which Autoware cannot do. The stop stays as the fallback.', {'bold': True})]],
    size=17, space=8)
NEW['stock'] = s

# ---------------------------------------------------------------- N3 architecture
s = new_slide('Four stages, one model of the car', notes=(
    "The architecture. Stage 1 compares redundant sources: the gyro, the NDT LiDAR-to-map pose, wheel speed and steering. Three residual "
    "channels, C, K and Y, raise an alarm when they leave their fault-free range. Stage 2 explains the disagreement: it fits six fault "
    "models and scores them with BIC. It first knows which sensor is wrong, in about a tenth of a second, and only later how wrong. "
    "Stage 3 runs a digital twin of Autoware's localization and control loop, built from Autoware's source, with the estimated fault, to "
    "see whether and when the car leaves the lane. Stage 4 responds: it holds the sensor out as soon as the side is known, then once the "
    "size settles picks the gentlest of monitor, correct, or stop that is predicted safe under every plausible model. Part 2 adds a world "
    "model of other road users at the respond stage."))
pic(s, 'arch.png', 0.75, 1.0, w=11.9)
text(s, 0.62, 6.25, 12.1, 0.6, [[('Stages 1–2 read the recorded sensor streams. Stages 3–4 run the twin, so the prediction includes what Autoware\'s controller will do with the wrong belief.', {'italic': True})]], size=14, color=MUTED)
NEW['arch'] = s

# ---------------------------------------------------------------- N4 how autoware localizes
s = new_slide('How Autoware knows where it is', notes=(
    "The whole approach rests on two of Autoware's localization components disagreeing when one of them is faulty. NDT matches the LiDAR "
    "scan to the prebuilt map ten times a second and gives an absolute pose. The EKF fuses wheel speed and the gyro with each NDT pose. "
    "The planner and the MPC controller only see the EKF's belief, so a 1 m error in belief becomes a 1 m error in the real car. "
    "A gyro fault bends the belief between NDT corrections; a frozen gyro outruns NDT and the car spins out. A LiDAR mounting error "
    "corrupts NDT itself, which reports it with full confidence, and the EKF follows."))
cards = [
    ('NDT: LiDAR to map', ['10 Hz scan matching against a prebuilt point-cloud map → absolute x, y, heading.',
                           'Publishes only when the match converges (NVTL > 2.3, < 30 iterations).',
                           'Heading guess > 6–7° off: usually fails.',
                           'A LiDAR mounting error shifts the matched pose by the same amount, reported with full confidence.']),
    ('EKF: the belief', ['50 Hz on x, y, heading, heading offset, speed, yaw rate.',
                         'Predicts with wheel speed + gyro; corrects with each NDT pose.',
                         'Rejects NDT only when very far (Mahalanobis gate 49.5): a steady offset is accepted.',
                         'NDT silent → dead-reckons on the gyro alone.']),
    ('Fault → lane exit', ['Planner and MPC see only the belief and steer the believed car along the lane.',
                           'Belief 1 m off → real car 1 m off.',
                           'Gyro fault: bends the belief between NDT fixes. Frozen gyro outruns NDT → spin-out.',
                           'LiDAR offset: corrupts NDT itself; the EKF follows it.']),
]
for i, (h, lines) in enumerate(cards):
    x = 0.62 + i * 4.1
    box(s, x, 1.05, 3.9, 4.9, TINT if i < 2 else ORANGE_T)
    text(s, x + 0.2, 1.2, 3.5, 0.5, [[(h, {'bold': True, 'size': 20, 'color': PURPLE if i < 2 else ORANGE})]])
    text(s, x + 0.2, 1.85, 3.5, 4.6, lines, size=15, space=10)
text(s, 0.62, 6.2, 12.1, 0.4, [[('The gyro and NDT are two independent witnesses of the same heading change; steering is a third.', {'bold': True})]], size=15)
NEW['localize'] = s

# ---------------------------------------------------------------- N5 channels
s = new_slide('Fault model 1: three residual channels', notes=(
    "Three residual channels, evaluated at each NDT pose time at 10 Hz. G is the heading the gyro integrates. W is the heading the "
    "steering angle implies through the bicycle model with the 2.79 m wheelbase. S is distance driven. C is NDT's heading minus the "
    "gyro heading, K is the steering heading minus the gyro heading, and Y is the sideways part of each NDT step in NDT's own heading. "
    "A car cannot move sideways, so a correct NDT keeps Y flat. With no fault all three are flat apart from noise. The gyro appears in "
    "C and K, NDT in C and Y, steering only in K, so each sensor's fault leaves a different signature."))
text(s, 0.62, 1.0, 6.3, 0.5, [[('Integrated headings and distance', {'bold': True, 'size': 18, 'color': PURPLE})]])
text(s, 0.62, 1.5, 6.3, 1.9, [
    [('G(t) = ∫₀ᵗ ω_g ds', EQ), ('     gyro heading', {'color': MUTED, 'size': 15})],
    [('W(t) = ∫₀ᵗ v·tan δ / L ds', EQ), ('     steering heading, L = 2.79 m', {'color': MUTED, 'size': 15})],
    [('S(t) = ∫₀ᵗ |v| ds', EQ), ('     distance driven', {'color': MUTED, 'size': 15})]], space=10)
text(s, 0.62, 3.35, 6.3, 0.5, [[('Residuals (at NDT times tᵢ, 10 Hz)', {'bold': True, 'size': 18, 'color': PURPLE})]])
text(s, 0.62, 3.85, 6.3, 2.0, [
    [('C(t) = ψ_NDT(t) − G(t)', EQ), ('   deg', {'color': MUTED, 'size': 15})],
    [('K(t) = W(t) − G(t)', EQ), ('   deg', {'color': MUTED, 'size': 15})],
    [('Y(tₙ) = Σᵢ₍ᵢ<ₙ₎ [ −sin ψ̄ᵢ Δxᵢ + cos ψ̄ᵢ Δyᵢ ]', EQ), ('   m', {'color': MUTED, 'size': 15})]], space=10)
text(s, 0.62, 5.75, 6.3, 1.1, ['Y = the sideways part of each NDT step, in NDT\'s own mid-step heading ψ̄. A car cannot move sideways, so a correct NDT keeps Y flat.'], size=14, color=MUTED)
table(s, 7.2, 1.1, 5.5, [
    ['Sensor', 'C', 'K', 'Y'],
    ['gyro', '✓', '✓', '–'],
    ['NDT (LiDAR)', '✓', '–', '✓'],
    ['steering', '–', '✓', '–'],
], [2.2, 1.1, 1.1, 1.1], size=16, rowh=0.5, first_bold=True)
box(s, 7.2, 3.4, 5.5, 2.4, ORANGE_T)
text(s, 7.4, 3.55, 5.1, 2.2, [
    [('Each sensor leaves its own signature', {'bold': True, 'color': ORANGE, 'size': 17})],
    'Gyro fault → C and K move together.',
    'NDT heading fault → C jumps, K stays, Y drifts with distance.',
    'NDT shift → Y jumps once, headings untouched.'], size=15, space=8)
text(s, 7.2, 6.0, 5.5, 0.8, ['Fault-free noise: σ_C = 0.021°, σ_K = 0.210°, σ_Y = 0.022 m, from fault-free drives only.'], size=14, color=MUTED)
NEW['channels'] = s

# ---------------------------------------------------------------- N6 six models
s = new_slide('Fault model 2: six models, one size parameter each', notes=(
    "A fault model is a short equation for what one fault does to the three channels. Each has one size parameter theta, a change time "
    "tau, and for NDT faults a ramp length r. u is time since the change; Delta W is the steering heading accumulated since the change. "
    "A gyro fault corrupts G, which C and K both subtract, so they move together: a bias grows linearly, a scale error follows the "
    "turning, a frozen gyro follows the turning minus the stuck value. A rotated NDT pose shifts C by d but not K, and the car's true "
    "forward motion seen in a heading rotated by d looks sideways at d metres per metre driven. A lateral NDT shift jumps Y once. "
    "Every model also has a constant offset per channel. These are written from how each sensor enters C, K and Y, not fitted to fault data."))
M = {'font': 'Cambria Math', 'size': 16}
table(s, 0.62, 1.05, 12.1, [
    ['Model', 'C', 'K', 'Y', 'Free parameters'],
    ['none', [('0', M)], [('0', M)], [('0', M)], '–'],
    ['gyro bias', [('−b·u', M)], [('−b·u', M)], [('0', M)], 'b (rad/s), τ'],
    ['gyro scale', [('−c·ΔW', M)], [('−c·ΔW', M)], [('0', M)], 'c, τ   (gain k = 1 + c > 0.1)'],
    ['gyro frozen', [('ΔW − g₀·u', M)], [('ΔW − g₀·u', M)], [('0', M)], 'g₀ (stuck value), τ'],
    ['NDT heading offset', [('d·h(t)', M)], [('0', M)], [('−d·∫h dS', M)], 'd (rad), τ, r ∈ {0, 1, 2, 4} s'],
    ['NDT lateral offset', [('0', M)], [('0', M)], [('l·h(t)', M)], 'l (m), τ, r'],
], [2.6, 2.0, 2.0, 2.0, 3.5], size=16, rowh=0.52, hl=(5, 6), first_bold=True)
text(s, 0.62, 4.85, 12.1, 0.5, [[('u = (t − τ)⁺,   ΔW = W(t) − W(τ) after τ,   h(t) = step at τ (r = 0) or min(1, u / r).   Every model also has a constant offset per channel.', {'font': 'Cambria Math', 'size': 15})]])
text(s, 0.62, 5.45, 12.1, 1.4, [
    [('Why these shapes: ', {'bold': True}), ('a gyro fault corrupts G, which C and K both subtract, so they move together. A rotated NDT pose shifts C by d but not K, and true forward motion seen in a heading rotated by d looks sideways at d metres per metre driven. A lateral NDT shift jumps Y once and leaves the headings alone.', {})]],
    size=15)
NEW['models'] = s

# ---------------------------------------------------------------- N7 one test
s = new_slide('Fault model 3: one test decides', notes=(
    "After the alarm, every 0.1 s, we fit every model by weighted least squares to the window from 3 s before the alarm to now, all three "
    "channels, weighted by their fault-free noise. The fit is linear in theta and the offsets; tau and r are profiled over a grid. If even "
    "the best model leaves more residual than the noise explains, we deflate every score by the same factor, so a noisy NDT makes the test "
    "less decisive, never more. Then BIC: misfit plus p log N. The side, gyro or NDT, is decided when every model on the other side is at "
    "least 10 BIC worse: Kass and Raftery's very strong evidence, fixed before any trial was scored. The plausible set is every model within "
    "10 of the best. The size is settled when the best model and theta stop changing by more than 10 percent over half a second, at most 6 s."))
E2 = {'font': 'Cambria Math', 'size': 19}
rows = [
    ('Fit', [('J_m = min  Σ_ch Σᵢ ( (y_ch,i − ŷ_ch,i) / σ_ch )²', E2)],
     'min over θ, τ, r and offsets; window [t_a − 3 s, now], rerun every 0.1 s; N = 3n residuals; linear in θ and offsets, τ and r on a grid'),
    ('Deflate', [('s² = max(1, J_best / (N − 3 − p_best))', E2)],
     'when even the best model misfits, all scores shrink by the same factor: noisy NDT → less decisive, never more'),
    ('Score', [('BIC_m = J_m / s² + p_m · ln N', E2)],
     'p = 0 for none, 2 for θ and τ, 3 with a ramp'),
    ('Side', [('min over other side (BIC_m) − BIC_best ≥ 10', E2)],
     'gyro {bias, scale, frozen} vs NDT {heading, lateral} vs none. ΔBIC = 10 = Kass & Raftery "very strong"; the only decision constant'),
    ('Plausible', [('𝒫 = { m : BIC_m − BIC_best ≤ 10 }', E2)],
     'every model the response must be safe under'),
    ('Settled', [('same best m,  |θ(t) − θ(t − 0.5 s)| ≤ 0.1·|θ| + 10⁻³', E2)],
     '𝒫 on one side only; at most t_a + 6 s'),
]
for i, (lab, eq, note) in enumerate(rows):
    y = 1.0 + i * 0.97
    box(s, 0.62, y, 1.55, 0.82, TINT)
    text(s, 0.62, y, 1.55, 0.82, [[(lab, {'bold': True, 'color': PURPLE, 'size': 17})]], anchor=MSO_ANCHOR.MIDDLE, align=PP_ALIGN.CENTER)
    text(s, 2.35, y, 5.9, 0.82, [eq], anchor=MSO_ANCHOR.MIDDLE)
    text(s, 8.35, y, 4.4, 0.82, [note], size=13, color=MUTED, anchor=MSO_ANCHOR.MIDDLE, space=0)
NEW['test'] = s

# ---------------------------------------------------------------- N8 acting at the alarm
s = new_slide('Acting at the alarm', notes=(
    "Why act before the fault is sized? At 9 to 11 m/s a LiDAR mounting error puts the car over the edge 2 to 3 s after onset, and a stop "
    "issued after sizing comes too late. So the response starts as soon as the test knows which sensor is wrong, which takes a fraction of "
    "a second, and is refined once it knows how wrong. Taking a sensor out needs no size estimate. At the same instant as the hold-out, "
    "the twin checks hold-out then correct with the current estimate; if even that leaves the lane, stop now. When the size settles, "
    "decide: release and monitor, keep the correction, or stop. The stop is the gate's external emergency, 0.2 s to engage then 2.4 m/s2. "
    "It was used in 1 of 30 consequential trials."))
steps = [
    ('t_a', 'Alarm', 'A residual leaves its fault-free range. Nothing is done yet.', MUTED),
    ('t_s ≈ t_a + 0.1 s', 'Side decided', 'Gyro or NDT models beat the other side by ΔBIC ≥ 10.', ORANGE),
    ('t_s + 0.3 s', 'Hold the sensor out', 'Gyro side: EKF uses the steering yaw rate. NDT side: NDT off, EKF dead-reckons.', PURPLE),
    ('same instant', 'Early check', 'Twin runs "hold out, then correct". If even that leaves the lane, stop now.', PURPLE),
    ('t_e + 0.3 s', 'Decide', 'Size settled: release (monitor), keep the correction, or stop: the gentlest predicted safe.', GREEN),
    ('last resort', 'Stop', 'Gate external emergency: 0.2 s, then −2.4 m/s². Used in 1 of 30.', RED),
]
n = len(steps)
x0, x1, ly = 1.75, 11.6, 2.35
ln = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x0), Inches(ly), Inches(x1), Inches(ly))
ln.line.color.rgb = RGBColor(0x9A, 0xA4, 0xA8)
ln.line.width = Pt(2.5)
cw = (x1 - x0) / (n - 1)
for i, (t, h, d, c) in enumerate(steps):
    cx = x0 + i * cw
    dot = s.shapes.add_shape(MSO_SHAPE.OVAL, Inches(cx - 0.16), Inches(ly - 0.16), Inches(0.32), Inches(0.32))
    dot.fill.solid(); dot.fill.fore_color.rgb = c; dot.line.color.rgb = WHITE; dot.line.width = Pt(2); dot.shadow.inherit = False
    text(s, cx - 1.0, 1.25, 2.0, 0.8, [[(t, {'font': 'Cambria Math', 'size': 15, 'color': c, 'bold': True})]], align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.BOTTOM)
    text(s, cx - 1.0, 2.65, 2.0, 0.75, [[(h, {'bold': True, 'size': 16, 'color': c})]], align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.TOP)
    text(s, cx - 1.0, 3.4, 2.0, 1.9, [d], size=13, align=PP_ALIGN.CENTER)
box(s, 0.62, 5.35, 12.1, 1.45, TINT)
text(s, 0.85, 5.45, 11.6, 1.3, [
    [('Why: ', {'bold': True, 'color': PURPLE}), ('at 9–11 m/s a LiDAR mounting error reaches the road edge 2–3 s after onset; a response issued after sizing (v1) prevented 1/10 held-out LiDAR consequences, acting at the alarm (v2) prevents 8/10. ', {}),
     ('Taking a sensor out needs no size estimate.', {'bold': True})]], size=16)
NEW['alarm'] = s

# ---------------------------------------------------------------- N9 response rule
s = new_slide('Fault model 4: the response rule', notes=(
    "The response rule. Each decision takes 0.3 s to act. The chosen action is the first of monitor, correct, stop for which the twin, "
    "driven by every plausible model's estimate, with the hold-out, stays in lane. Correct requires the plausible set to be on one side. "
    "Stays in lane means lateral deviation under 1.5 m and drivable-area margin non-negative over 60 s. Correction on the gyro side keeps "
    "the steering yaw rate in place of the gyro; on the NDT side NDT comes back with the estimated offset subtracted."))
E3 = {'font': 'Cambria Math', 'size': 22}
box(s, 0.62, 1.05, 12.1, 1.55, TINT)
text(s, 0.85, 1.15, 11.6, 1.4, [
    [('a* = first a ∈ (monitor, correct, stop)  with  ∀ m ∈ 𝒫 :  twin(θ̂_m, hold-out, a) stays in lane', E3)],
    [('t_hold = t_s + 0.3 s     t_r = t_e + 0.3 s     (0.3 s actuation latency after each decision)', {'font': 'Cambria Math', 'size': 16, 'color': MUTED})]],
    anchor=MSO_ANCHOR.MIDDLE, space=10)
table(s, 0.62, 2.9, 12.1, [
    ['Action', 'Gyro side', 'NDT side', 'When'],
    ['hold out', 'EKF gets the steering yaw rate', 'NDT trigger off; EKF dead-reckons', 'at t_hold, needs only the side'],
    ['monitor', 'release the sensor', 'release NDT', 'fault predicted harmless'],
    ['correct', 'keep the steering yaw rate', 'NDT back with (d̂, l̂) subtracted', '𝒫 on one side, safe under all of 𝒫'],
    ['stop', 'v(t) = max(0, v₀ − 2.4·(t − t_r − 0.2))', 'same', 'nothing gentler is safe'],
], [1.8, 3.6, 3.6, 3.1], size=15, rowh=0.55, first_bold=True)
text(s, 0.62, 5.85, 12.1, 1.0, [
    [('Stays in lane: ', {'bold': True}), ('|lateral deviation| < 1.5 m and drivable-area margin ≥ 0 over 60 s.  ', {}),
     ('Early check: ', {'bold': True}), ('if correct-from-hold fails under the current estimate at t_hold, stop at t_hold.', {})]], size=15)
NEW['response'] = s

# ---------------------------------------------------------------- N-data
s = new_slide('Trials in this evaluation', notes=(
    "What the numbers are computed on. Dev: 31 IMU trials across bias, scale, frozen gyro and the H2 bias cells, plus 27 LiDAR trials, one "
    "per cell across mounting errors, dropout, decimation, delay, noise, range and sector faults. Held-out: 29 LiDAR mounting-error "
    "trials that no v2 setting was tuned on. They are semi-held-out, because v1's failure on them is what led to acting at the alarm. "
    "The clean test is the IMU sweep, scored once with the frozen evaluator."))
table(s, 0.62, 1.05, 12.1, [
    ['Set', 'Trials', 'Faults', 'Role'],
    ['dev IMU', '31', 'gyro bias 0.03 / 0.08 rad/s, scale ×1.8, frozen; H2 bias cells; frozen on straight / turn', 'settings chosen here'],
    ['dev LiDAR', '27', 'mounting yaw 0.5–5°, shift 0.3 / 1 m, ramp; dropout, decimation, delay, noise, range, sector (one per cell)', 'settings chosen here'],
    ['held-out LiDAR', '29', 'mounting yaw 0.5° / 2° / 5° / ramp (all or top LiDAR), shift 1 m', 'semi-held-out: nothing tuned on it'],
    ['fault-free', '0.36 h', 'held-out nominal driving', 'false-alarm check: 0 alarms'],
    ['IMU sweep (next)', '7 blocks', 'control, frozen, scale, bias, drift pulse, harmless, H2', 'clean test, scored once with frozen v2'],
], [2.2, 1.2, 6.0, 2.7], size=15, rowh=0.62, hl=(5,), first_bold=True)
text(s, 0.62, 5.4, 12.1, 1.4, [
    [('Setup: ', {'bold': True}), ('AWSIM Labs + Autoware Universe, Nishishinjuku map; faults gated on route zones, not timers. Consequence = the real car leaves the lane or reaches the road edge (AWSIM ground truth).', {})]],
    size=15)
NEW['data'] = s

# ---------------------------------------------------------------- videos
s = new_slide('Example: frozen gyro on a turn', notes=(
    "A real AWSIM trial, gyro frozen on goal 7. Top: C and K move together, the signature of a gyro fault. The alarm comes at 1.3 s, the "
    "side is known at once, the gyro is held out at 1.6 s and the correction is chosen at 2.1 s. Bottom: black is where the car really "
    "went: it left the lane at 6 s and spun out. Grey is what Autoware believed. Blue is the twin with the estimated fault and no response: "
    "it reproduces the departure. Green is the twin with the true fault under hold-out and correction: the car stays in lane. Play the video."))
movie(s, 'stuck.mp4', 'stuck_poster.png', 0.62, 0.95, 12.1, 5.67)
text(s, 0.62, 6.65, 12.1, 0.35, [[('Real AWSIM trial (dev). Green = twin replay of the chosen response against the true fault; prevention is a counterfactual until the live test.', {'italic': True})]], size=13, color=MUTED)
NEW['vid_stuck'] = s

s = new_slide('Example: 5° LiDAR mounting error, held-out', notes=(
    "A held-out LiDAR trial: a 5 degree mounting yaw error. C jumps by 5 degrees while K stays flat, so the NDT side is known 0.06 s after "
    "onset. NDT is held out at 0.36 s and corrected at 0.86 s. The real car reached the road edge 3.6 s after onset. Autoware's monitors "
    "fired but it never stopped. The twin under hold-out and correction keeps the car centred. This is the case where a stop at decision "
    "time would often be too late."))
movie(s, 'lidar_yaw.mp4', 'lidar_yaw_poster.png', 0.62, 0.95, 12.1, 5.67)
text(s, 0.62, 6.65, 12.1, 0.35, [[('Held-out trial: no v2 setting was tuned on it. Autoware\'s own emergency stop never came.', {'italic': True})]], size=13, color=MUTED)
NEW['vid_lidar'] = s

# ---------------------------------------------------------------- results table
s = new_slide('Results: what is measured, what is simulated', notes=(
    "Stage by stage. Detect and explain, measured: the right sensor was named in every alarmed trial, held-out median 0.06 s after onset, "
    "and the right fault model in 29 of 31, 8 of 8 and 29 of 29. No alarms in 0.36 h of held-out fault-free driving. Predict, measured "
    "against what really happened: 29 of 30, 10 of 10, 24 of 26. Prevent, twin only: 16 of 17, 3 of 3, 8 of 10, none caused. v1, which "
    "acted only after sizing, got 1 of 10 on held-out LiDAR. A stop alone at the same moment gets 17 of 17 dev IMU but only 4 of 10 "
    "held-out LiDAR."))
G = {'color': GREEN, 'bold': True}
table(s, 0.62, 1.05, 12.1, [
    ['Stage', 'Evidence', 'dev IMU', 'dev LiDAR', 'held-out LiDAR'],
    ['1–2 Detect + explain: right sensor', 'measured', '31 / 31', '11 / 14', [('29 / 29', G)]],
    ['     right fault model', 'measured', '29 / 31', '8 / 8', [('29 / 29', G)]],
    ['3 Predict the consequence', 'measured', '29 / 30', '10 / 10', '24 / 26'],
    ['4 Prevent it (v2, act at alarm)', 'twin replay', '16 / 17', '3 / 3', [('8 / 10', G)]],
    ['     v1 (act after sizing)', 'twin replay', '17 / 17', '3 / 3', [('1 / 10', {'color': RED, 'bold': True})]],
    ['     stop alone, same moment', 'twin replay', '17 / 17', '–', [('4 / 10', {'color': RED, 'bold': True})]],
], [4.0, 1.9, 2.0, 2.0, 2.2], size=16, rowh=0.55, hl=(4,), first_bold=False)
text(s, 0.62, 5.1, 12.1, 1.8, [
    [('Held-out: ', {'bold': True}), ('median 0.06 s from onset to the right sensor; 0 alarms in 0.36 h of fault-free driving; responses caused no consequence.', {})],
    [('Misses: ', {'bold': True}), ('a scale fault on a near-straight read as a small bias; a 5° top-LiDAR error sized at 0.4°; a 1 m shift that the twin predicts still reaches the edge (next slide).', {})]],
    size=15, space=8)
NEW['results'] = s

# ---------------------------------------------------------------- harmless + miss
s = new_slide('A harmless fault: held out briefly, released', notes=(
    "The cost side. A 0.03 rad/s gyro bias on goal 7 is harmless: the real car stays within 0.54 m. The test names the gyro at 0.25 s, "
    "holds it out at 0.55 s, sizes it as a 0.031 rad/s bias and the twin predicts no consequence, so it releases the gyro and only "
    "monitors. No stop. Every harmless fault trial had a sensor briefly held out, about 1 s, before release. The sweep's control runs "
    "measure what that costs on a fault-free drive."))
pic(s, 'trial2.png', 0.75, 0.95, h=5.9)
NEW['harmless'] = s

s = new_slide('Where it fails: a 1 m LiDAR shift, held-out', notes=(
    "A miss, shown on purpose. A 1 m lateral LiDAR shift on goal 12. Y jumps, the NDT side is known at 0.09 s and the shift is sized "
    "correctly at 0.92 m. But the road edge is close: the real car reaches it 2.2 s after onset, and even the twin under hold-out and "
    "correction reaches it at 2.0 s. Dead-reckoning without NDT cannot pull the car back fast enough here. A stop at the same moment "
    "reaches it too, at 1.8 s. This is the class where the levers beyond hold-out and stop, such as a lateral offset in lane, matter."))
pic(s, 'trial5.png', 0.75, 0.95, h=5.9)
NEW['miss'] = s

# ---------------------------------------------------------------- provenance
s = new_slide('Where every rule and number comes from', notes=(
    "Nothing is fitted to fault outcomes. The twin's structure and parameters are read from Autoware's source. Two twin assumptions are "
    "fitted on dev fault data. The alarm thresholds and channel noise come from fault-free drives only. The six fault models are written "
    "from how each sensor enters the channels. The one decision constant is from the literature. A handful of window settings were chosen "
    "on dev and are now frozen; the IMU sweep will be scored once with them."))
table(s, 0.62, 1.05, 12.1, [
    ['Piece', 'Source', 'Detail'],
    ['Twin structure + parameters', 'Autoware source', 'EKF with yaw-bias state, NDT gates and covariances, MPC weights and delays, steering limits'],
    ['Two twin assumptions', 'dev fault data', 'NDT lock-loss vs heading error (dev lock table); EKF yaw noise ×1.5 (3 bias windows)'],
    ['Alarm thresholds', 'fault-free only', '1.2 × max of 6 fault-free drives: heading gap 0.30°, sideways 0.14 m, NDT silence 0.5 s'],
    ['Channel noise σ', 'fault-free only', 'C 0.021°, K 0.210°, Y 0.022 m; frozen in a file'],
    ['Fault models', 'design choice', 'six equations, one size parameter each; written from physics, not data'],
    ['Decision margin', 'literature', 'ΔBIC = 10 (Kass & Raftery 1995, "very strong"): the only decision constant'],
    ['Window settings', 'set on dev', '3 s before alarm, every 0.1 s, settled < 10 % / 0.5 s, ≤ 6 s, ramps 0/1/2/4 s. Frozen 2026-12-04'],
    ['Response settings', 'Autoware source', '0.3 s to act; stop = gate emergency −2.4 m/s² after 0.2 s; MRM ramp = sensitivity row'],
], [3.0, 2.2, 6.9], size=14, rowh=0.55, hl=(6,), first_bold=True)
NEW['provenance'] = s

# ---------------------------------------------------------------- ladder
s = new_slide('Between "do nothing" and "stop"', notes=(
    "Part 1 uses two rungs: take the sensor out, and stop. A source review of this Autoware install found more levers a supervisor can pull "
    "at runtime without a relaunch. A veto of lane changes and avoidance shifts through RTC auto mode; live parameter changes to widen "
    "envelopes, including taking AEB off the gyro path; a speed cap with our own sender tag; a lateral offset in lane; a preferred-lane "
    "request; approving the avoidance of a stalled car, where stock Autoware waits for an operator; and finally crawl, comfortable stop and "
    "emergency stop. Part 2 will need these."))
table(s, 0.62, 1.05, 12.1, [
    ['#', 'Rung', 'Autoware interface (runtime, no relaunch)', 'For'],
    ['0', 'Take the faulty sensor out', 'EKF input swap / NDT trigger off', 'Part 1: used'],
    ['1', 'Veto lane changes + avoidance shifts', 'RTC auto mode off per module', 'no lateral manoeuvre on a wrong pose'],
    ['2', 'Widen safety envelopes', 'live params: BDP localization envelope, out-of-lane offsets; AEB off the gyro path', 'fault of uncertain size'],
    ['3', 'Speed cap, own sender tag', 'VelocityLimit on max_velocity_candidates', 'buys time before a deadline'],
    ['4', 'Lateral offset in lane (≈ ±0.35 m)', 'side-shift LateralOffset', 'steer away from the threatened edge'],
    ['5', 'Lane change', 'set_preferred_lane service', 'leave a blocked / threatened lane'],
    ['6', 'Approve avoidance of a stalled car', 'RTC ACTIVATE, static obstacle avoidance', 'stock Autoware stops and waits for an operator'],
    ['7–9', 'Crawl, comfortable stop, emergency stop', 'velocity limit 1–2 m/s; MRM; gate emergency', 'last resort (Part 1: used)'],
], [0.6, 3.6, 4.7, 3.2], size=14, rowh=0.55, hl=(1, 8))
NEW['ladder'] = s

# ---------------------------------------------------------------- step 2
s = new_slide('Step 2: perception scenarios, ranked', notes=(
    "Preparing step 2. AWSIM's running binary already accepts scripted NPCs on the dummy perception topic, so cut-ins and stalled cars need "
    "no Unity rebuild: we spawn a car and move it frame by frame, and it is seen through the real LiDAR and perception. Stock Autoware keeps "
    "AEB on the raw point cloud as an object-independent backstop, so the comparison is stock ends in a hard stop, the supervisor degrades "
    "gently. The strongest keep-functional case is the stalled car near the lane centre: stock Autoware plans an avoidance path and waits "
    "for operator approval, so it stays blocked. A supervisor that approves only when the twin and world model predict it is safe shows "
    "keeping the vehicle functional directly. Infrastructure and the first scenario: about 3 to 4 weeks."))
table(s, 0.62, 1.05, 12.1, [
    ['Rank', 'Scenario (+ perception fault arm)', 'Stock Autoware', 'Keep-functional response', 'Trials'],
    ['1', 'Stalled car seen late, offset 0 / 0.5 / 1.2 m (+ missed / late detection)', 'centred: plans avoidance, waits for approval → blocked', 'approve avoidance via RTC when predicted safe', '~70'],
    ['2', 'Cut-in: gap 5–20 m × TTC 1–4 s (+ prediction fault)', 'cruise only if prediction flags it; else stop → AEB', 'open the gap early (speed cap)', '~100'],
    ['3', 'Lead car hard brake −3 to −8 m/s² (+ velocity bias / latency)', 'cruise → stop → AEB', 'pre-emptive gap; gentle stop instead of AEB', '60–90'],
    ['4', 'Ghost object', 'phantom braking', 'suppress without point support', '~40'],
], [0.8, 3.9, 3.3, 3.2, 0.9], size=14, rowh=0.7, hl=(1,))
text(s, 0.62, 5.0, 12.1, 1.9, [
    [('How: ', {'bold': True}), ('scripted NPCs via AWSIM\'s dummy-perception topic, no Unity rebuild; real LiDAR returns through CenterPoint and tracking; ground truth = our commanded poses.', {})],
    [('Why it fits: ', {'bold': True}), ('AEB reads the raw point cloud, so object-level faults leave stock with a hard-stop backstop: stock stops hard, the supervisor degrades gently.', {})],
    [('Effort: ', {'bold': True}), ('≈ 3–4 weeks for infrastructure + scenario 1, then ≈ 1 week per scenario. After the Part-1 paper.', {})]],
    size=15, space=6)
NEW['step2'] = s

# ---------------------------------------------------------------- plan
s = new_slide('Plan to the Part-1 paper (1 March 2027)', notes=(
    "The plan. First the IMU severity sweep: the evaluator is frozen and committed, so the sweep is scored once with no tuning, which is "
    "the clean test the held-out LiDAR set cannot be. Then the live supervisor in Autoware: a residual node, the test, the twin fast "
    "enough to run online, and the two actuators, hold-out and stop. That turns prevention from a twin counterfactual into a measured "
    "result, including the real actuator delay. Then the paper for SAFECOMP, ITSC or IROS around 1 March."))
steps = [
    ('1', 'IMU severity sweep', 'v2 frozen 2026-12-04; 7 blocks, one collection wrapper ready; scored once: the clean held-out test. Nominal bags compressed (195 GB freed).', 'next'),
    ('2', 'Live supervisor in Autoware', 'residual node (C, K, Y) → test (0.04 s per fit) → twin online (60 s run = 2.2 s now: shorter horizon / parallel) → hold-out + stop actuators.', 'Dec–Jan'),
    ('3', 'Closed-loop comparison', 'stock vs + detect-and-stop vs + full framework, same faults; measured prevention, availability, harmless-stop rate.', 'Jan–Feb'),
    ('4', 'Paper', 'SAFECOMP / ITSC / IROS, ≈ 1 March 2027. Step 2 (perception) → IV / DSN 2028 + journal.', 'Feb'),
]
for i, (k, h, d, w) in enumerate(steps):
    y = 1.05 + i * 1.42
    c = s.shapes.add_shape(MSO_SHAPE.OVAL, Inches(0.7), Inches(y + 0.15), Inches(0.7), Inches(0.7))
    c.fill.solid(); c.fill.fore_color.rgb = PURPLE; c.line.fill.background(); c.shadow.inherit = False
    text(s, 0.7, y + 0.15, 0.7, 0.7, [[(k, {'bold': True, 'size': 22, 'color': WHITE})]], align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    text(s, 1.65, y + 0.05, 8.9, 0.45, [[(h, {'bold': True, 'size': 19})]])
    text(s, 1.65, y + 0.5, 8.9, 0.85, [d], size=14, color=MUTED)
    box(s, 10.9, y + 0.25, 1.8, 0.55, TINT)
    text(s, 10.9, y + 0.25, 1.8, 0.55, [[(w, {'bold': True, 'color': PURPLE, 'size': 15})]], align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
NEW['plan'] = s

# ---------------------------------------------------------------- limits
s = new_slide('Limits to state with these results', notes=(
    "The limits I will state in the paper. Prevention is a twin counterfactual until the live test. The held-out LiDAR set is semi-held-out. "
    "Braking has a physical limit at speed. Holding a sensor out has a small cost on harmless faults. The twin uses the trial's recorded "
    "speed and starts from the true pose 15 s before onset; live, it must start from the believed state. And in Autoware's stricter "
    "diagnostic configuration, switching NDT off raises Autoware's own emergency stop about 2 s later."))
lim = [
    ('Prevention is a counterfactual in the twin.', 'The live supervisor turns it into a measured result, including the real actuator delay (twin assumes 0.2 s).'),
    ('Held-out LiDAR is semi-held-out.', 'No v2 setting was tuned on it, but v1\'s failure there motivated acting at the alarm. The IMU sweep is the clean test.'),
    ('Braking has a physical limit.', 'At 9–11 m/s a stop prevents 4/10 held-out LiDAR consequences; acting at the alarm closes the gap, so the stop is the fallback.'),
    ('Hold-out costs ≈ 1 s on harmless faults.', 'Its effect on fault-free drives is measured by the sweep\'s control runs.'),
    ('Twin start and speed.', 'Uses recorded speed and starts from the true pose 15 s before onset; live it must start from the belief. Assumes the fault persists.'),
    ('Autoware diagnostics.', 'In the stricter config, NDT off raises Autoware\'s own emergency stop ≈ 2 s later; hold-out experiments use the relaxed one.'),
]
for i, (h, d) in enumerate(lim):
    col, row = i % 2, i // 2
    x, y = 0.62 + col * 6.15, 1.05 + row * 1.9
    box(s, x, y, 5.95, 1.7, GREY_T)
    text(s, x + 0.2, y + 0.12, 5.55, 0.5, [[(h, {'bold': True, 'size': 17, 'color': PURPLE})]])
    text(s, x + 0.2, y + 0.62, 5.55, 1.05, [d], size=14)
NEW['limits'] = s

# ---------------------------------------------------------------- questions
s = new_slide('Where I need your call', notes=(
    "Four decisions I would like your view on."))
qs = [
    ('Headline', 'Is "keeps the vehicle functional under a sensor fault; stop only as the fallback" the right headline for the Part-1 paper?'),
    ('Evidence bar', 'Is twin-replayed prevention + measured detection / prediction enough for a March submission, or must the live supervisor run first?'),
    ('Held-out', 'Is the semi-held-out LiDAR set acceptable if the IMU sweep, scored once with the frozen evaluator, is reported as the clean test?'),
    ('Step 2', 'First perception scenario: the stalled car (RTC approval, clearest "stock only stops") or the cut-in sweep (dose-response plot)?'),
]
for i, (h, q) in enumerate(qs):
    y = 1.05 + i * 1.42
    box(s, 0.62, y, 12.1, 1.25, TINT if i % 2 == 0 else ORANGE_T)
    text(s, 0.85, y, 0.6, 1.25, [[(str(i + 1), {'bold': True, 'size': 30, 'color': PURPLE, 'font': 'Play'})]], anchor=MSO_ANCHOR.MIDDLE)
    text(s, 1.55, y + 0.1, 2.2, 1.05, [[(h, {'bold': True, 'size': 18})]], anchor=MSO_ANCHOR.MIDDLE)
    text(s, 3.8, y + 0.1, 8.7, 1.05, [q], size=16, anchor=MSO_ANCHOR.MIDDLE)
NEW['questions'] = s

# ---------------------------------------------------------------- title date
for sh in old[0].shapes:
    if sh.has_text_frame:
        for p in sh.text_frame.paragraphs:
            for r in p.runs:
                if 'October 2026' in r.text:
                    r.text = r.text.replace('October 2026', 'December 2026')

# ---------------------------------------------------------------- order + visibility
# old slide numbers (1-based): 1 title, 4 lit review, 14 platform, 16-17 fault injection, 37 backup divider
O = lambda n: old[n - 1]
visible = [O(1), NEW['story'], NEW['stock'], O(4), NEW['arch'], NEW['localize'], NEW['channels'], NEW['models'], NEW['test'],
           NEW['alarm'], NEW['response'], NEW['data'], O(16), NEW['vid_stuck'], NEW['vid_lidar'], NEW['results'],
           NEW['harmless'], NEW['miss'], NEW['provenance'], NEW['ladder'], NEW['step2'], NEW['plan'], NEW['limits'], NEW['questions']]
divider = O(37)
rest = [sl for sl in old if sl not in visible and sl is not divider]
order = visible + [divider] + rest
sldIdLst = prs.slides._sldIdLst
ids = {sl.slide_id: el for el in sldIdLst for sl in prs.slides if sl.slide_id == int(el.get('id'))}
els = [ids[sl.slide_id] for sl in order]
for el in list(sldIdLst):
    sldIdLst.remove(el)
for el in els:
    sldIdLst.append(el)
for sl in visible + [divider]:
    if sl._element.get('show') is not None:
        del sl._element.attrib['show']
for sl in rest:
    sl._element.set('show', '0')

# divider text: update what's behind it
for sh in divider.shapes:
    if sh.has_text_frame:
        for p in sh.text_frame.paragraphs:
            for r in p.runs:
                if r.text.startswith('Slides after this point'):
                    r.text = ('Slides after this point are hidden: the October story (ST-GAT digital twin, conformal calibration, '
                              'pose-error filter and envelope), the earlier obstacle-avoidance framing, and the original architecture.')
prs.save('12-04-26_updated.pptx')
print('visible', len(visible), 'hidden', len(rest), 'total', len(order))
