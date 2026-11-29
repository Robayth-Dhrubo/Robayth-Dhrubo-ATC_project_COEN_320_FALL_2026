#!/usr/bin/env python3
"""
Render docs/REPORT.md to submission/COEN320_ATC_Report.pdf.

Two things this does beyond a plain pandoc call.

1. A title page and running headers, so the artefact looks like a report
   rather than a printed README.

2. Transliterates box-drawing and mathematical characters to ASCII INSIDE
   fenced code blocks only. Code blocks are set in a monospace font, and the
   default LaTeX mono face has no glyph for U+2500 and friends, so the
   architecture diagram and the captured display frame would come out as a
   field of warnings and blank boxes. Prose is left untouched: the serif face
   does have the real glyphs, so the separation predicate keeps its proper
   conjunction symbol and the response-time recurrence keeps its real sigma
   and ceiling brackets.
"""
import os
import re
import subprocess
import sys

SRC = 'docs/REPORT.md'
OUT = 'submission/COEN320_ATC_Report.pdf'

# Applied only within fenced code blocks.
CODE_MAP = {
    '─': '-', '━': '-', '│': '|', '┃': '|',
    '┌': '+', '┍': '+', '┎': '+', '┏': '+',
    '┐': '+', '┓': '+', '└': '+', '┗': '+',
    '┘': '+', '┛': '+', '├': '+', '┣': '+',
    '┤': '+', '┫': '+', '┬': '+', '┳': '+',
    '┴': '+', '┻': '+', '┼': '+', '╋': '+',
    '═': '=', '║': '|', '╔': '+', '╗': '+',
    '╚': '+', '╝': '+', '╠': '+', '╣': '+',
    '╦': '+', '╩': '+', '╬': '+',
    '╴': '-', '╶': '-', '╸': '-', '╺': '-',
    '►': '>', '◄': '<', '▼': 'v', '▲': '^',
    '●': '*', '○': 'o', '■': '#', '·': '.',
    '→': '->', '←': '<-', '↑': '^', '↓': 'v',
    '⇒': '=>',
    '≡': '==', '∧': ' and ', '∨': ' or ',
    '≤': '<=', '≥': '>=', '≠': '!=', '≈': ' approx ',
    '⌈': 'ceil(', '⌉': ')', '⌊': 'floor(', '⌋': ')',
    'Σ': 'SUM', '×': 'x', '²': '^2', '³': '^3',
    '₁': '1', '₂': '2', 'ᵢ': 'i', 'ⱼ': 'j',
    'μ': 'u', '…': '...', '—': '--', '–': '-',
    '∈': ' in ', '∉': ' not in ',
    '∩': ' INTERSECT ', '∪': ' UNION ',
    '‘': "'", '’': "'", '“': '"', '”': '"',
}

FRONT = r'''---
title: "Simplified En-Route Air Traffic Monitoring and Control"
subtitle: "Project Report --- Experiments 4 and 5"
author:
  - "COEN 320 --- Introduction to Real-Time Systems"
  - "Concordia University --- Fall 2026"
  - "Target platform: QNX Neutrino (SDP 7.0+)"
date: "%(date)s"
documentclass: article
fontsize: 11pt
geometry: margin=1in
colorlinks: true
linkcolor: black
urlcolor: blue
toc: true
toc-depth: 2
numbersections: false
header-includes:
  - \usepackage{fancyhdr}
  - \pagestyle{fancy}
  - \fancyhf{}
  - \fancyhead[L]{\small COEN 320 --- En-Route ATC}
  - \fancyhead[R]{\small Project Report}
  - \fancyfoot[C]{\small\thepage}
  - \renewcommand{\headrulewidth}{0.4pt}
  - \usepackage{setspace}
  - \setstretch{1.07}
  - \usepackage{fvextra}
  - \DefineVerbatimEnvironment{Highlighting}{Verbatim}{breaklines,breakanywhere,fontsize=\footnotesize,commandchars=\\\{\}}
  - \DefineVerbatimEnvironment{verbatim}{Verbatim}{breaklines,breakanywhere,fontsize=\footnotesize}
---

'''


def _map(text):
    n = 0
    for src, dst in CODE_MAP.items():
        if src in text:
            n += text.count(src)
            text = text.replace(src, dst)
    return text, n


def transliterate_code_blocks(text):
    """Rewrite exotic glyphs wherever a monospace font will be used.

    That means fenced blocks AND inline `code` spans: both are set in the mono
    face, which has no box-drawing or set-theory glyphs, so an inline span like
    "t in (22.5, 37.5)" would otherwise print blank boxes. Prose outside
    backticks is deliberately left alone, because the serif face does carry
    the real symbols and the report reads better with them.
    """
    out, in_code, replaced = [], False, 0
    inline = re.compile(r'(`+)(.+?)\1')

    for line in text.split('\n'):
        if line.lstrip().startswith('```'):
            in_code = not in_code
            out.append(line)
            continue

        if in_code:
            line, n = _map(line)
            replaced += n
        else:
            def sub(m):
                nonlocal replaced
                body, n = _map(m.group(2))
                replaced += n
                return m.group(1) + body + m.group(1)
            line = inline.sub(sub, line)

        out.append(line)

    if in_code:
        print('warning: unbalanced code fence in %s' % SRC, file=sys.stderr)
    return '\n'.join(out), replaced


def main():
    if not os.path.exists(SRC):
        print('cannot find %s' % SRC, file=sys.stderr)
        return 1

    src = open(SRC).read()
    lines = src.split('\n')

    # Strip the Markdown title block; the front matter supplies a title page.
    i = 1 if lines and lines[0].startswith('# ') else 0
    while i < len(lines) and not lines[i].startswith('---'):
        i += 1
    body = '\n'.join(lines[i + 1:]).lstrip('\n')

    body, n = transliterate_code_blocks(body)
    print('transliterated %d characters inside code blocks' % n)

    date = subprocess.check_output(['date', '+%-d %B %Y']).decode().strip()
    md = (FRONT % {'date': date}) + body

    os.makedirs('submission', exist_ok=True)
    tmp = '/tmp/_report_pdf.md'
    open(tmp, 'w').write(md)

    # stderr is captured, not piped to a pager: piping pandoc into head closes
    # the pipe and kills it before it writes the PDF.
    proc = subprocess.run(
        ['pandoc', tmp, '-o', OUT, '--pdf-engine=xelatex'],
        capture_output=True, text=True)

    warns = [l for l in proc.stderr.split('\n') if 'Missing character' in l]
    others = [l for l in proc.stderr.split('\n')
              if l.strip() and 'Missing character' not in l]

    if proc.returncode != 0 or not os.path.exists(OUT):
        print('pandoc failed:', file=sys.stderr)
        print(proc.stderr[-3000:], file=sys.stderr)
        return 1

    if warns:
        missing = sorted({l.split('There is no ')[1].split(' ')[0]
                          for l in warns if 'There is no ' in l})
        print('WARNING: %d glyphs still missing: %s'
              % (len(warns), ' '.join(missing)))
    for l in others:
        print('  pandoc:', l)

    pages = subprocess.run(['pdfinfo', OUT], capture_output=True, text=True).stdout
    pg = re.search(r'Pages:\s+(\d+)', pages)
    size = os.path.getsize(OUT)
    print('wrote %s (%d pages, %.0f KiB)'
          % (OUT, int(pg.group(1)) if pg else 0, size / 1024.0))

    if pg and int(pg.group(1)) < 10:
        print('ERROR: the report must be at least 10 pages', file=sys.stderr)
        return 1
    return 1 if warns else 0


if __name__ == '__main__':
    sys.exit(main())
