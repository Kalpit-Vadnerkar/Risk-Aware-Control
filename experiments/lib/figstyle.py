"""One style for every paper / slide figure (2026-12-10). Change a colour, font or size HERE and
regenerate (`experiments/scripts/figures.py make all`); never style a figure locally.

Colours follow the dataviz method: categorical slots in fixed order (the reference palette's first
three, validated all-pairs in light and dark), one meaning per colour across every figure, status
colours reserved for state and always paired with a text label.

  import figstyle as S
  S.use('paper')                      # or 'slide'
  fig, ax = S.figure('single')        # 'single' / 'double' column, or 'slide' / 'slide_half'
  ax.plot(..., color=S.C['live'])
  S.save(fig, 'peak_dev', inputs=[...], note='...')
"""
import datetime
import json
import os
import subprocess

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
OUT = os.path.join(REPO, 'experiments', 'analysis', 'figures')
MANIFEST = os.path.join(OUT, 'manifest.json')

# ── meaning -> colour (fixed; never reuse a slot for another meaning) ───────────────────────────
C = {
    'live': '#257de0',       # slot 1 blue: the v3 supervisor (live, closed loop)
    'stock': '#f47230',      # slot 2 orange: stock Autoware (control arm, no response)
    'twin': '#00b894',       # slot 3 aqua: twin predictions
    'harm': '#dc3c3d',       # status critical: road-edge departure / lane exit (always labelled)
    'ok': '#0aac23',         # status good
    'warn': '#fbb315',       # status warning
    'fault': '#ebe7f0',      # fault-active window shading (neutral, recessive)
    'band': '#d9dde0',       # nominal band (fault-free spread)
    'ink': '#1b1b1b',        # text
    'muted': '#5d676c',      # secondary text, axes
    'grid': '#e6e6e6',
    'surface': '#ffffff',
}
# event markers on time series (vertical lines), one style each, same in every figure
EVENT = {
    'onset': dict(color=C['ink'], ls='-', lw=1.0, label='fault onset'),
    'alarm': dict(color=C['live'], ls='--', lw=1.0, label='alarm'),
    'decision': dict(color=C['live'], ls='-.', lw=1.0, label='decision'),
    'release': dict(color=C['live'], ls=':', lw=1.2, label='release'),
    'fault_end': dict(color=C['muted'], ls='-', lw=1.0, label='fault end'),
    'departure': dict(color=C['harm'], ls='-', lw=1.2, label='road-edge departure'),
}
# inches; IEEE two-column: 3.5 / 7.16 wide
SIZES = {'single': (3.5, 2.4), 'single_tall': (3.5, 3.4), 'double': (7.16, 2.8),
         'double_tall': (7.16, 4.6), 'slide': (11.0, 5.2), 'slide_half': (5.4, 4.4)}
FONTS = {'paper': dict(base=8, title=8.5, small=7), 'slide': dict(base=14, title=16, small=12)}
_MODE = 'paper'


def use(mode='paper'):
    """'paper' (8 pt, for the PDF) or 'slide' (14 pt, for the deck)."""
    global _MODE
    _MODE = mode
    f = FONTS[mode]
    plt.rcParams.update({
        'font.family': 'DejaVu Sans', 'font.size': f['base'], 'axes.titlesize': f['title'],
        'axes.labelsize': f['base'], 'xtick.labelsize': f['small'], 'ytick.labelsize': f['small'],
        'legend.fontsize': f['small'], 'axes.edgecolor': C['muted'], 'axes.labelcolor': C['ink'],
        'xtick.color': C['muted'], 'ytick.color': C['muted'], 'text.color': C['ink'],
        'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
        'grid.color': C['grid'], 'grid.linewidth': 0.6, 'axes.axisbelow': True,
        'lines.linewidth': 1.5 if mode == 'paper' else 2.0, 'lines.markersize': 4 if mode == 'paper' else 7,
        'legend.frameon': False, 'figure.dpi': 100, 'savefig.dpi': 300, 'savefig.bbox': 'tight',
        'pdf.fonttype': 42, 'ps.fonttype': 42, 'axes.titlelocation': 'left',
        'figure.facecolor': C['surface'], 'axes.facecolor': C['surface'],
    })


def mode():
    return _MODE


def figure(size='single', nrows=1, ncols=1, **kw):
    if _MODE == 'slide' and not size.startswith('slide'):
        size = 'slide' if size.startswith('double') else 'slide_half'
    return plt.subplots(nrows, ncols, figsize=SIZES[size], **kw)


def events(ax, times, which=None, labels=True):
    """Vertical event lines. times: {'onset': t, 'alarm': t, ...} (None skipped)."""
    for k, t in times.items():
        if t is None or (which and k not in which):
            continue
        st = dict(EVENT[k])
        lab = st.pop('label')
        ax.axvline(t, **st, label=lab if labels else None)


def fault_span(ax, on, off, label='fault active'):
    if on is not None and off is not None:
        ax.axvspan(on, off, color=C['fault'], lw=0, zorder=0, label=label)


def _git():
    try:
        h = subprocess.run(['git', '-C', REPO, 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
        dirty = subprocess.run(['git', '-C', REPO, 'status', '--porcelain', '--untracked-files=no'],
                               capture_output=True, text=True).stdout.strip()
        return h + ('+dirty' if dirty else '')
    except OSError:
        return None


def save(fig, name, inputs=(), note='', kinds=('png', 'pdf'), out=None):
    """Write <out>/<mode>/<name>.png/.pdf and record provenance in the manifest (inputs, git
    commit, time, note), so every figure in the paper / deck can be traced and regenerated."""
    d = os.path.join(out or OUT, _MODE)
    os.makedirs(d, exist_ok=True)
    paths = []
    for k in kinds:
        p = os.path.join(d, f'{name}.{k}')
        fig.savefig(p)
        paths.append(os.path.relpath(p, REPO))
    plt.close(fig)
    man = json.load(open(MANIFEST)) if os.path.exists(MANIFEST) else {}
    man[f'{_MODE}/{name}'] = dict(files=paths, inputs=[os.path.relpath(i, REPO) if os.path.isabs(i) else i for i in inputs],
                                  git=_git(), time=datetime.datetime.now().isoformat(timespec='seconds'), note=note)
    os.makedirs(os.path.dirname(MANIFEST), exist_ok=True)
    json.dump(man, open(MANIFEST, 'w'), indent=1, sort_keys=True)
    return paths


use('paper')
