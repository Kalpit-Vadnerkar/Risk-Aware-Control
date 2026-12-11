---
name: deck
description: Read, update or check the advisor / conference slide deck (presentation/*.pptx) with experiments/scripts/deck.py - outline, speaker notes edited as markdown and written back into the pptx, figures linked to the figure pipeline and refreshed in place, consistency checks, render to PDF/PNG. Use for any change to the presentation, its speaker notes or its figures, after figures are regenerated, and before a meeting.
---

# The deck

The deck lives in the repo: `presentation/<YYYY-MM-DD>_<name>.pptx` (newest = the current one;
`presentation/2026-12-04_advisor_update.pptx` as of 2026-12-10, 70 slides). The script that built
its 12-04 slides and their assets are archived in `presentation/_build_2026-12-04/` (it read an
`orig.pptx` that no longer exists; do not re-run it, edit the deck instead).

**The speaker notes live inside the pptx**, mirrored as markdown in
`presentation/notes/<deck>.md` for editing and review. **The figures are linked** to files from
the figure pipeline (`paper-figures` skill), so a regenerated figure reaches the deck with one
`refresh`, never by pasting.

## Commands (DECK defaults to the newest presentation/*.pptx)

```bash
python3 experiments/scripts/deck.py outline [--full]        # slide titles, picture / notes counts; --full: text + notes
python3 experiments/scripts/deck.py notes-export            # -> presentation/notes/<deck>.md
python3 experiments/scripts/deck.py notes-import            # markdown -> the pptx's notes
python3 experiments/scripts/deck.py pictures                # every picture, size, link
python3 experiments/scripts/deck.py link DECK 17 1 experiments/analysis/figures/slide/harm_rate.png
python3 experiments/scripts/deck.py refresh                 # re-insert every linked picture from its file
python3 experiments/scripts/deck.py check                   # missing notes, off-template fonts, unlinked / stale / missing figures
python3 experiments/scripts/deck.py render                  # presentation/_render/<deck>.pdf + PNG per slide
```

Every write (`notes-import`, `link`, `refresh`) first copies the deck to
`presentation/_backups/` (git-ignored). Slide and picture numbers are 1-based, as `outline` and
`pictures` print them.

## Workflows

- **Speaker points:** `notes-export`, edit `presentation/notes/<deck>.md` (text under each
  `## Slide N: title`), `notes-import`. Import matches slide number AND title and writes nothing if
  any title differs (a slide was added / moved: re-export first). Commit the pptx and the md together.
- **New results figure on a slide:** make it with `figures.py make <name> --mode slide`, put a
  placeholder picture on the slide (or reuse an existing one), `link` it to
  `experiments/analysis/figures/slide/<name>.png`, `refresh`, `render`, look at the PNG.
- **After any figure change:** `figures.py make all --mode both`, then `deck.py refresh`, then
  `deck.py check` (flags any linked figure newer than the deck).
- **Text / layout edits** (new slides, moved boxes): python-pptx on the deck, or PowerPoint by
  hand; then `notes-export` so the markdown stays the mirror. For a new slide reuse the template's
  layout and the title style of the 12-04 slides (Play, purple 7030A0; body Arial; colours in
  `_build_2026-12-04/build.py`). Read the `pptx` skill before structural edits.
- **Before a meeting:** `check` (0 missing notes on presented slides, no stale figures), `render`,
  page through the PNGs for overflow.

## Rules

- Never paste an image into the deck that the figure pipeline can make; link it.
- Numbers on slides come from `experiments/analysis/paper_results/table.md` (or `findings.md`),
  never from memory; harm = recorded outcome within onset + 60 s, not goal reached.
- Speaker notes say what to say and the caveat, in plain sentences; the slide carries the figure
  and at most a few words.
- 45 of the 12-04 deck's pictures are unlinked (screenshots, logos, older plots). Link a picture
  when its slide is next updated; leave logos unlinked.

## Building a new deck

New decks are built by a script, `presentation/_build_<date>/build.py`, on the shared helpers in
`presentation/deckkit.py`, which reproduce the template's title, cards, stats, tables, arrows and
figure insertion (figures are linked with `src=` automatically). Start from the template, keep its
title slide, and put the speaker notes in the script. After the first build, edit the notes through
`notes-export` / `notes-import`, and update figures with `refresh`. Rebuild only to change the layout:
a rebuild overwrites notes edited in PowerPoint, so export them first and copy them into the script.
