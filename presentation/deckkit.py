"""Shared slide helpers for the advisor decks (template: the 2026-12-04 deck, Clemson layout).

Every deck build script imports this so titles, cards, tables, diagrams and figure links look the
same across decks. Figures are inserted with `src=<repo path>` in the alt text, so
`experiments/scripts/deck.py refresh` can update them in place after `figures.py make`.

  import deckkit as K
  d = K.Deck('presentation/2026-12-04_advisor_update.pptx', keep=[0])   # template, slides to keep
  s = d.slide('Title', notes='...')
  K.text(s, x, y, w, h, ['para', [('bold run', {'bold': True}), (' plain', {})]])
  K.figure(s, 'experiments/analysis/figures/slide/fault_impact.png', x, y, w=...)
  d.save('presentation/2026-12-11_advisor_meeting.pptx')
"""
import copy
import os

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, MSO_AUTO_SIZE, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))

PURPLE = RGBColor(0x70, 0x30, 0xA0)
INK = RGBColor(0x1B, 0x1B, 0x1B)
MUTED = RGBColor(0x5D, 0x67, 0x6C)
TINT = RGBColor(0xE8, 0xDF, 0xF2)
ORANGE_T = RGBColor(0xFF, 0xF1, 0xE0)
ORANGE = RGBColor(0xE8, 0x77, 0x22)
GREEN = RGBColor(0x2E, 0x7D, 0x4F)
GREEN_T = RGBColor(0xE3, 0xF1, 0xE8)
RED = RGBColor(0xB2, 0x3A, 0x30)
RED_T = RGBColor(0xFB, 0xE7, 0xE5)
BLUE = RGBColor(0x25, 0x7D, 0xE0)        # = figstyle C['live']
BLUE_T = RGBColor(0xE3, 0xEE, 0xFB)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
GREY_T = RGBColor(0xF2, 0xF2, 0xF0)
LINE = RGBColor(0x9A, 0xA4, 0xA8)
EQ = {'font': 'Cambria Math', 'size': 18}


class Deck:
    def __init__(self, template, keep=(0,), layout_from=13):
        self.prs = Presentation(template)
        old = list(self.prs.slides)
        self.layout = old[layout_from].slide_layout
        self.sldnum = copy.deepcopy([sh._element for sh in old[layout_from].shapes if sh.is_placeholder][0])
        lst = self.prs.slides._sldIdLst
        for i, sid in reversed(list(enumerate(list(lst)))):
            if i not in keep:
                self.prs.part.drop_rel(sid.get(qn('r:id')))
                lst.remove(sid)

    @property
    def slides(self):
        return list(self.prs.slides)

    def slide(self, title, notes=''):
        s = self.prs.slides.add_slide(self.layout)
        for ph in list(s.placeholders):
            ph._element.getparent().remove(ph._element)
        s.shapes._spTree.append(copy.deepcopy(self.sldnum))
        tb = s.shapes.add_textbox(Inches(0.14), Inches(0.15), Inches(11.4), Inches(0.6))
        tf = tb.text_frame
        tf.margin_left = tf.margin_top = tf.margin_bottom = 0
        tf.word_wrap = True
        tf.auto_size = MSO_AUTO_SIZE.NONE
        r = tf.paragraphs[0].add_run()
        r.text = title
        r.font.name, r.font.size, r.font.color.rgb = 'Play', Pt(32 if len(title) < 48 else 28), PURPLE
        tb.name = 'Title'
        if notes:
            s.notes_slide.notes_text_frame.text = notes.strip()
        return s

    def save(self, path):
        self.prs.save(path)
        return path


def text(s, x, y, w, h, paras, size=16, color=INK, font='Arial', anchor=None, align=None, space=6, bullet=False):
    """paras: list of str or of runs [(text, {bold, italic, color, size, font})]."""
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
        if bullet:
            runs = [('•  ', {'color': PURPLE, 'bold': True})] + list(runs)
        for t, o in runs:
            r = para.add_run()
            r.text = t
            r.font.name = o.get('font', font)
            r.font.size = Pt(o.get('size', size))
            r.font.bold = o.get('bold', False)
            r.font.italic = o.get('italic', False)
            r.font.color.rgb = o.get('color', color)
            if o.get('sub') or o.get('sup'):
                r._r.get_or_add_rPr().set('baseline', '-25000' if o.get('sub') else '30000')
    return tb


def box(s, x, y, w, h, fill, line=None, shape=MSO_SHAPE.ROUNDED_RECTANGLE, dash=False, lw=1.25):
    b = s.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    if fill is None:
        b.fill.background()
    else:
        b.fill.solid()
        b.fill.fore_color.rgb = fill
    if line is None:
        b.line.fill.background()
    else:
        b.line.color.rgb = line
        b.line.width = Pt(lw)
        if dash:
            from pptx.enum.dml import MSO_LINE
            b.line.dash_style = MSO_LINE.DASH
    b.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        b.adjustments[0] = 0.08
    return b


def card(s, x, y, w, h, head, body, fill=TINT, col=PURPLE, size=14, head_size=17, line=None):
    box(s, x, y, w, h, fill, line)
    text(s, x + 0.15, y + 0.1, w - 0.3, 0.45, [[(head, {'bold': True, 'color': col, 'size': head_size})]])
    paras = body if isinstance(body, list) else [body]
    return text(s, x + 0.15, y + 0.55, w - 0.3, h - 0.6, paras, size=size, space=4)


def stat(s, x, y, w, h, big, label, fill=TINT, col=PURPLE, big_size=40, size=14):
    box(s, x, y, w, h, fill)
    text(s, x + 0.15, y + 0.1, w - 0.3, 0.8, [[(big, {'size': big_size, 'bold': True, 'color': col, 'font': 'Play'})]])
    text(s, x + 0.15, y + 0.95, w - 0.3, h - 1.0, [label], size=size)


def arrow(s, x1, y1, x2, y2, color=LINE, w=1.75, head=True):
    c = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1), Inches(x2), Inches(y2))
    c.line.color.rgb = color
    c.line.width = Pt(w)
    if head:
        ln = c.line._get_or_add_ln()
        tail = ln.makeelement(qn('a:tailEnd'), {'type': 'triangle', 'w': 'med', 'len': 'med'})
        ln.append(tail)
    return c


def table(s, x, y, w, rows, colw, size=14, hl=(), rowh=0.38, first_bold=False, head_fill=TINT, hl_fill=ORANGE_T):
    shp = s.shapes.add_table(len(rows), len(rows[0]), Inches(x), Inches(y), Inches(w), Inches(rowh * len(rows)))
    tbl = shp.table
    tblPr = tbl._tbl.tblPr
    for k in ('bandRow', 'firstRow'):
        tblPr.set(k, '0')
    st = tblPr.find(qn('a:tableStyleId'))
    if st is not None:
        st.text = '{5940675A-B579-460E-94D1-54222C63F5DA}'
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
            c.fill.fore_color.rgb = head_fill if i == 0 else (hl_fill if i in hl else WHITE)
            p = c.text_frame.paragraphs[0]
            c.text_frame.word_wrap = True
            for t, o in ([(val, {})] if isinstance(val, str) else val):
                r = p.add_run()
                r.text = t
                r.font.name = o.get('font', 'Arial')
                r.font.size = Pt(o.get('size', size))
                r.font.bold = o.get('bold', i == 0 or (first_bold and j == 0))
                r.font.italic = o.get('italic', False)
                r.font.color.rgb = o.get('color', INK)
    return tbl


def figure(s, path, x, y, w=None, h=None, caption=None, cap_size=12):
    """Insert a pipeline figure and link it (alt text src=<repo path>) for deck.py refresh."""
    full = path if os.path.isabs(path) else os.path.join(REPO, path)
    p = s.shapes.add_picture(full, Inches(x), Inches(y), Inches(w) if w else None, Inches(h) if h else None)
    p._element.nvPicPr.cNvPr.set('descr', f'src={os.path.relpath(full, REPO)}')
    if caption:
        text(s, x, y + p.height / 914400 + 0.03, p.width / 914400, 0.5, [caption], size=cap_size, color=MUTED)
    return p


def path(s, pts, color=LINE, w=1.75, dash=False):
    """Polyline arrow through pts [(x, y), ...] (inches); arrowhead on the last segment."""
    segs = []
    for i in range(len(pts) - 1):
        c = arrow(s, *pts[i], *pts[i + 1], color, w, head=(i == len(pts) - 2))
        if dash:
            from pptx.enum.dml import MSO_LINE
            c.line.dash_style = MSO_LINE.DASH
        segs.append(c)
    return segs


def label(s, x, y, txt, size=11, color=MUTED, w=1.6, bold=False, font='Arial', align=None, fill=None):
    """Small label centred on (x, y); optional background fill so it can sit on a line."""
    from pptx.enum.text import PP_ALIGN as _A, MSO_ANCHOR as _M
    h = 0.28 * (txt.count('\n') + 1) * size / 11
    if fill is not None:
        box(s, x - w / 2, y - h / 2, w, h, fill, shape=MSO_SHAPE.RECTANGLE)
    runs = [eq(ln, size=size, color=color, font=font, bold=bold) for ln in txt.split('\n')]
    return text(s, x - w / 2, y - h / 2, w, h, runs, align=align or _A.CENTER, anchor=_M.MIDDLE, space=0)


def eq(src, size=18, color=INK, font='Cambria Math', **kw):
    """Runs for one equation line: 'x_{sub}' and 'x^{sup}' become sub/superscripts; '**bold**' bold.
    Extra run options (e.g. bold) apply to every run."""
    import re
    runs = []
    for tok in re.split(r'(_\{[^}]*\}|\^\{[^}]*\}|\*\*[^*]+\*\*)', src):
        if not tok:
            continue
        o = dict(size=size, color=color, font=font, **kw)
        if tok.startswith('_{'):
            o['sub'] = True
            tok = tok[2:-1]
        elif tok.startswith('^{'):
            o['sup'] = True
            tok = tok[2:-1]
        elif tok.startswith('**'):
            o['bold'] = True
            tok = tok[2:-2]
        runs.append((tok, o))
    return runs
