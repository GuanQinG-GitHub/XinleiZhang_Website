# Paper Reading Notes — pipeline for adding a paper to the website

This file is the guide for a Claude Code session (or a person) turning a new paper subfolder into a page under **Random Notes → Paper Reading** on the site. Follow the steps in order. The finished example to copy is `2026Karnik/`, which becomes `docs/Course_Notes/Paper_Reading/2026Karnik.md`.

## How it fits together

```
PaperReadingNotes/<Folder>/            ← source of truth, edited by Xinlei
  <Folder>.pdf                         ← paper PDF: local only, git-ignored (PaperReadingNotes/**/*.pdf)
  <Note>.md                            ← original note, usually in Chinese
  <Note>.en.md                         ← English translation (made in step 2)

docs/Course_Notes/Paper_Reading/
  index.md                             ← list of all papers (one row per language)
  <Folder>.md                          ← thin wrapper page: pulls both notes in with pymdownx.snippets

mkdocs.yml                             ← nav entry under Random Notes → Paper Reading
```

The page itself holds no note text. `--8<--` snippet lines include the two note files at build time, so later edits only touch `PaperReadingNotes/`. The infrastructure below already exists, so **don't recreate or change it** for a new paper:

- `docs/mkdocs/javascripts/lang-switch.js` adds the English / 中文 switch to any page that has `<div class="lang-block" data-lang="...">` blocks. English is the default, the choice is remembered in localStorage, and `?lang=zh` in the URL overrides it. It also hides table-of-contents entries for the hidden language.
- The CSS at the end of `docs/mkdocs/stylesheets/extra.css` hides the inactive language and styles the switch.
- `asset/partials/toc.html` overrides the theme so the table of contents lists headings under **every** H1, not just the first.
- In `mkdocs.yml`: `pymdownx.snippets` with `check_paths: true` (the build fails if an included file is missing), and `watch: [PaperReadingNotes]` so the preview reloads when a note changes.

## Steps for a new subfolder `PaperReadingNotes/<Folder>/`

### 1. Inspect the folder
- List the files and identify the PDF and the note (`.md`). If there is no `.md` note, or there are several, ask Xinlei which one to use.
- Read the note in full. Get the paper title, authors, year, and a short name (method name such as `TRUST`, or else the first author). If the note doesn't name the paper and give a link, ask for one, because the PDF is not committed.
- Folder naming convention: `<Year><FirstAuthorSurname>`, e.g. `2026Karnik`. Use the folder name as given; don't rename it.

### 2. Write the English translation → `<Note>.en.md` (same folder, same base name + `.en`)
- Translate everything, keeping exactly the same structure: same headings and numbering, same tables (columns, alignment markers such as `---:`), same blockquote callouts, the same bold emphasis.
- Keep **all math byte-for-byte** (`$...$`, `$$...$$` blocks), keep every URL, and keep numbers, units and citations (Fig./Table/Eq. numbers) unchanged.
- Paper titles, author names and English technical terms that appear in the original stay as they are. Chinese terms that have a standard English name use it (e.g. 思维链 → chain-of-thought, 反向可达管 → backward reachable tube).
- Write in natural academic English; don't translate word for word. Keep the original's hedging: statements like "教学假设" or "论文未证明" must keep that exact strength (illustrative assumption; the paper does not prove).
- Full-width section separators in headings (`｜`) become ` | `. The full-width space after a bold callout label (`**核心结论**　`) can stay.
- If the note is already in English, ask whether a Chinese version is wanted. The page works with one language too: use a single `lang-block` and still keep the wrapper.

### 3. Create the wrapper page `docs/Course_Notes/Paper_Reading/<Folder>.md`
Copy this template; only the title and the two paths change:

```markdown
---
title: "<ShortName>: <short paper title> (<FirstAuthor> et al., <Year>)"
---

<!-- Content lives in PaperReadingNotes/<Folder>/ (zh original + en translation); the PDF is not committed. -->

<div class="lang-block" data-lang="en" markdown>

--8<-- "PaperReadingNotes/<Folder>/<Note>.en.md"

</div>

<div class="lang-block" data-lang="zh" markdown>

--8<-- "PaperReadingNotes/<Folder>/<Note>.md"

</div>
```

The blank lines around the `--8<--` lines and the `markdown` attribute are required. Without them the note renders as raw text.

### 4. Register the page
- **`mkdocs.yml` nav**, under `Random Notes → Paper Reading`, after the index. Order is newest year first; within a year, newest addition first:
  ```yaml
     - Paper Reading:
       - Course_Notes/Paper_Reading/index.md
       - "<ShortName> (<FirstAuthor> et al., <Year>)": Course_Notes/Paper_Reading/<Folder>.md
  ```
- **`docs/Course_Notes/Paper_Reading/index.md`**: add one row to **both** tables, the English one and the Chinese one, in the same order as the nav:
  - EN: `| <Year> | <Authors> et al., *<Full title>* | [<ShortName>](<Folder>.md) |`
  - ZH: `| <Year> | <Authors> 等，*<Full title>* | [<ShortName>](<Folder>.md) |`

### 5. Build and check
mkdocs isn't installed globally. Use a throwaway venv in the session's scratchpad:

```bash
python3 -m venv <scratchpad>/venv && <scratchpad>/venv/bin/pip install -q mkdocs-material
NO_MKDOCS_2_WARNING=1 <scratchpad>/venv/bin/mkdocs build -d <scratchpad>/site
```

- The build must not add new warnings. The existing ones are known and can be ignored: `Unrecognised configuration name: home_*` and the missing `Week7-*.png` images in `Heat_Transfer/Week_7.md`.
- In `<scratchpad>/site/Course_Notes/Paper_Reading/<Folder>/index.html`, check that:
  - there are two `lang-block` divs (`en`, `zh`);
  - there's no leftover `--8<--`, raw `|---|` table text, or `$$` outside `<div class="arithmatex">`;
  - the table count is even (the same tables in both languages), and the arithmatex count is even too (the same math in both);
  - the sidebar table of contents (`md-nav--secondary`) lists headings of both languages.
- Preview it: `mkdocs serve -a 127.0.0.1:8000` (run it in the background). The page is at `http://127.0.0.1:8000/personal-wbsite/Course_Notes/Paper_Reading/<Folder>/` (note the `/personal-wbsite/` prefix from `site_url`). Give Xinlei the link and ask them to check the switch.

### 6. Commit (only after Xinlei approves the preview)
- `git check-ignore PaperReadingNotes/<Folder>/*.pdf` must report the PDF as ignored. **Never commit PDFs** from this folder.
- Stage only these files: `PaperReadingNotes/<Folder>/<Note>.md`, `<Note>.en.md`, `docs/Course_Notes/Paper_Reading/<Folder>.md`, `docs/Course_Notes/Paper_Reading/index.md` and `mkdocs.yml`. Don't stage `.DS_Store` or other untracked files in the repo root (`.tex`, `.mp4`, unrelated PDFs).
- Commit message style: `Add paper reading note: <ShortName> (<FirstAuthor> et al., <Year>)`.
- Pushing to `main` deploys the site through GitHub Actions, so push only when Xinlei asks.

## Updating an existing note
Edit `<Note>.md` and update `<Note>.en.md` to match, changing only the parts that changed. Rebuild (step 5), then commit both files together.
