WAHCHEY - TSYP14 Phase 1 technical report (LaTeX source)

Compile with XeLaTeX or LuaLaTeX (NOT pdfLaTeX), run it twice so the "n / 6" page counter is right:
    xelatex main.tex && xelatex main.tex
On Overleaf: Menu > Compiler > XeLaTeX.

Files
  main.tex                  whole report (preamble at the top, then the content)
  figures/fig1..fig6.png    the six figures (replace with your own originals if you have them)
  main_compiled_preview.pdf what the source produces (6 pages, A4)

Font: DejaVu Sans Condensed. If your system does not have it, change the \setmainfont line
in the preamble to DejaVu Sans or any other font that has the symbols used in the text.
Section/table/figure numbers are automatic. Edit the text directly in main.tex.
