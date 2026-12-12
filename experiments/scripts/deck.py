#!/usr/bin/env python3
"""Keep the advisor / conference deck (presentation/*.pptx) consistent: read it, keep the speaker
notes as text, link its figures to the figure pipeline and refresh them in place, check it.

  python3 experiments/scripts/deck.py outline [DECK] [--full]
  python3 experiments/scripts/deck.py notes-export [DECK]           # -> presentation/notes/<deck>.md
  python3 experiments/scripts/deck.py notes-import [DECK] [FILE]    # write the notes back
  python3 experiments/scripts/deck.py pictures [DECK]               # every picture + its link
  python3 experiments/scripts/deck.py link DECK SLIDE PIC SOURCE    # tie picture PIC on SLIDE to a file
  python3 experiments/scripts/deck.py refresh [DECK]                # re-insert every linked picture
  python3 experiments/scripts/deck.py check [DECK]                  # notes, fonts, stale / missing figures
  python3 experiments/scripts/deck.py render [DECK]                 # PDF + slide PNGs (LibreOffice)

DECK defaults to the newest presentation/*.pptx. Slides and pictures are numbered from 1 as
`outline` / `pictures` print them. Every command that writes the deck first copies it to
presentation/_backups/<deck>_<time>.pptx.

A picture is linked by writing `src=<repo-relative path>` into its alt text (descr), so the link
travels inside the pptx: `refresh` replaces the image with the current file, keeping the frame's
position and fitting the new image inside the old frame (aspect ratio kept, centred). Link deck
figures to experiments/analysis/figures/slide/<name>.png (the paper-figures skill), so a figure
changes in the deck when it changes in the pipeline.

Speaker notes are edited as markdown: one `## Slide N: title` section per slide; the text under
it becomes that slide's notes. Import matches by slide number and refuses if a title changed.
"""
import argparse
import datetime
import glob
import os
import re
import shutil
import subprocess
import sys

from pptx import Presentation
from pptx.util import Emu

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
PRES = os.path.join(REPO, 'presentation')
FONTS_OK = {'Play', 'Arial', 'Calibri', 'Cambria Math', None}   # template faces + equations


def default_deck():
    ds = sorted(glob.glob(os.path.join(PRES, '*.pptx')))
    if not ds:
        sys.exit('no presentation/*.pptx')
    return ds[-1]


def backup(path):
    d = os.path.join(PRES, '_backups')
    os.makedirs(d, exist_ok=True)
    b = os.path.join(d, f"{os.path.basename(path)[:-5]}_{datetime.datetime.now():%Y%m%d_%H%M%S}.pptx")
    shutil.copy2(path, b)
    return b


def title_of(slide):
    if slide.shapes.title is not None and slide.shapes.title.has_text_frame:
        t = slide.shapes.title.text_frame.text.strip()
        if t:
            return t
    tx = [s for s in slide.shapes if s.has_text_frame and s.text_frame.text.strip()]
    if not tx:
        return ''
    top = min(tx, key=lambda s: (s.top or 0, s.left or 0))
    return top.text_frame.text.strip().split('\n')[0]


def pictures(slide):
    return [s for s in slide.shapes if s.shape_type == 13]          # MSO_SHAPE_TYPE.PICTURE


def link_of(pic):
    d = pic._element.nvPicPr.cNvPr.get('descr') or ''
    m = re.search(r'src=(\S+)', d)
    return m.group(1) if m else None


def notes_of(slide):
    return slide.notes_slide.notes_text_frame.text.strip() if slide.has_notes_slide else ''


def cmd_outline(a):
    prs = Presentation(a.deck)
    print(f'{os.path.relpath(a.deck, REPO)}: {len(prs.slides)} slides')
    for i, s in enumerate(prs.slides, 1):
        n = notes_of(s)
        pics = pictures(s)
        print(f'\n[{i}] {title_of(s)}   ({len(pics)} pictures, notes {len(n)} chars)')
        if a.full:
            for sh in s.shapes:
                if sh.has_text_frame and sh.text_frame.text.strip() and sh.text_frame.text.strip() != title_of(s):
                    print('   ', sh.text_frame.text.strip().replace('\n', ' | ')[:200])
            if n:
                print('    notes:', n.replace('\n', ' ')[:300])


def cmd_pictures(a):
    prs = Presentation(a.deck)
    for i, s in enumerate(prs.slides, 1):
        for j, p in enumerate(pictures(s), 1):
            src = link_of(p)
            stale = ''
            if src:
                f = os.path.join(REPO, src)
                stale = 'MISSING' if not os.path.exists(f) else ''
            print(f'slide {i:2} pic {j}: {p.name:28} {Emu(p.width).inches:.2f}x{Emu(p.height).inches:.2f} in  '
                  f'{"-> " + src if src else "(unlinked)"} {stale}')


def notes_file(deck):
    return os.path.join(PRES, 'notes', os.path.basename(deck)[:-5] + '.md')


def cmd_notes_export(a):
    prs = Presentation(a.deck)
    out = a.file or notes_file(a.deck)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    L = [f'# Speaker notes: {os.path.basename(a.deck)}', '',
         'Edit the text under each heading, then `deck.py notes-import`. Keep the headings.', '']
    for i, s in enumerate(prs.slides, 1):
        L += [f'## Slide {i}: {title_of(s)}', '', notes_of(s), '']
    open(out, 'w').write('\n'.join(L).rstrip() + '\n')
    print('wrote', os.path.relpath(out, REPO))


def cmd_notes_import(a):
    src = a.file or notes_file(a.deck)
    text = open(src).read()
    secs = re.split(r'^## Slide (\d+): (.*)$', text, flags=re.M)
    prs = Presentation(a.deck)
    slides = list(prs.slides)
    changed, bad = 0, []
    for k in range(1, len(secs), 3):
        i, title, body = int(secs[k]), secs[k + 1].strip(), secs[k + 2].strip()
        if not 1 <= i <= len(slides):
            bad.append(f'slide {i} does not exist')
            continue
        s = slides[i - 1]
        if title != title_of(s):
            bad.append(f'slide {i}: title in file "{title}" != deck "{title_of(s)}"')
            continue
        if body != notes_of(s):
            s.notes_slide.notes_text_frame.text = body
            changed += 1
    if bad:
        sys.exit('refused, nothing written:\n  ' + '\n  '.join(bad))
    if changed:
        print('backup', os.path.relpath(backup(a.deck), REPO))
        prs.save(a.deck)
    print(f'{changed} slides\' notes updated')


def cmd_link(a):
    prs = Presentation(a.deck)
    s = list(prs.slides)[a.slide - 1]
    p = pictures(s)[a.pic - 1]
    rel = os.path.relpath(os.path.abspath(a.source), REPO)
    if not os.path.exists(os.path.join(REPO, rel)):
        sys.exit(f'{rel} does not exist')
    c = p._element.nvPicPr.cNvPr
    d = re.sub(r'\s*src=\S+', '', c.get('descr') or '').strip()
    c.set('descr', (d + ' ' if d else '') + f'src={rel}')
    print('backup', os.path.relpath(backup(a.deck), REPO))
    prs.save(a.deck)
    print(f'slide {a.slide} pic {a.pic} -> {rel}')


def _replace(slide, pic, path):
    from PIL import Image
    w, h = Image.open(path).size
    bw, bh = pic.width, pic.height
    scale = min(bw / w, bh / h)
    nw, nh = int(w * scale), int(h * scale)
    left, top = pic.left + (bw - nw) // 2, pic.top + (bh - nh) // 2
    new = slide.shapes.add_picture(path, left, top, nw, nh)
    old_c, new_c = pic._element.nvPicPr.cNvPr, new._element.nvPicPr.cNvPr
    new_c.set('name', old_c.get('name'))
    new_c.set('descr', old_c.get('descr') or '')
    pic._element.addprevious(new._element)          # keep the z-order
    pic._element.getparent().remove(pic._element)


def cmd_refresh(a):
    prs = Presentation(a.deck)
    n, missing = 0, []
    for i, s in enumerate(prs.slides, 1):
        for p in list(pictures(s)):
            src = link_of(p)
            if not src:
                continue
            f = os.path.join(REPO, src)
            if not os.path.exists(f):
                missing.append(f'slide {i}: {src}')
                continue
            _replace(s, p, f)
            n += 1
    if n:
        print('backup', os.path.relpath(backup(a.deck), REPO))
        prs.save(a.deck)
    print(f'{n} linked pictures refreshed')
    for m in missing:
        print('MISSING', m)


def cmd_check(a):
    prs = Presentation(a.deck)
    t_deck = os.path.getmtime(a.deck)
    issues = []
    for i, s in enumerate(prs.slides, 1):
        if not notes_of(s):
            issues.append(f'slide {i} "{title_of(s)[:40]}": no speaker notes')
        fonts = set()
        for sh in s.shapes:
            if sh.has_text_frame:
                for para in sh.text_frame.paragraphs:
                    for r in para.runs:
                        fonts.add(r.font.name)
        odd = fonts - FONTS_OK
        if odd:
            issues.append(f'slide {i}: fonts outside the template {sorted(odd)}')
        for j, p in enumerate(pictures(s), 1):
            src = link_of(p)
            if not src:
                issues.append(f'slide {i} pic {j}: unlinked (deck.py link ... to tie it to a figure)')
            elif not os.path.exists(os.path.join(REPO, src)):
                issues.append(f'slide {i} pic {j}: source missing {src}')
            elif os.path.getmtime(os.path.join(REPO, src)) > t_deck:
                issues.append(f'slide {i} pic {j}: source newer than the deck, run refresh ({src})')
    print('\n'.join(issues) if issues else 'no issues')
    print(f'{len(issues)} issues, {len(prs.slides)} slides')


def cmd_render(a):
    out = os.path.join(PRES, '_render')
    os.makedirs(out, exist_ok=True)
    subprocess.run(['soffice', '--headless', '--convert-to', 'pdf', '--outdir', out, a.deck], check=True,
                   capture_output=True, timeout=300)
    pdf = os.path.join(out, os.path.basename(a.deck)[:-5] + '.pdf')
    if shutil.which('pdftoppm'):
        subprocess.run(['pdftoppm', '-png', '-r', '60', pdf, pdf[:-4]], check=True, timeout=300)
    print('rendered', os.path.relpath(pdf, REPO), '(+ PNG per slide)' if shutil.which('pdftoppm') else '')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('outline', 'pictures', 'notes-export', 'notes-import', 'refresh', 'check', 'render'):
        p = sub.add_parser(name)
        p.add_argument('deck', nargs='?')
        if name == 'outline':
            p.add_argument('--full', action='store_true')
        if name in ('notes-export', 'notes-import'):
            p.add_argument('file', nargs='?')
    p = sub.add_parser('link')
    p.add_argument('deck')
    p.add_argument('slide', type=int)
    p.add_argument('pic', type=int)
    p.add_argument('source')
    a = ap.parse_args()
    a.deck = os.path.abspath(a.deck) if a.deck else default_deck()
    {'outline': cmd_outline, 'pictures': cmd_pictures, 'notes-export': cmd_notes_export,
     'notes-import': cmd_notes_import, 'link': cmd_link, 'refresh': cmd_refresh, 'check': cmd_check,
     'render': cmd_render}[a.cmd](a)


if __name__ == '__main__':
    main()
