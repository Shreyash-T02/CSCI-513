# Final report

- [`CSCI513_Final_Report.pdf`](CSCI513_Final_Report.pdf): the submitted report.
- [`src/`](src/): LaTeX source. Build with `pdflatex main.tex` (run twice) or `tectonic main.tex`
  from inside `src/`; it also uploads to Overleaf as is.
  - `img/`: photos, screenshots and pre-rendered figures.
  - `data/`: the plotted numbers for Figures 9 and 10, taken from the sweeps in `fastsim`.
  - `figure_sources/`: TikZ sources of the scenario drawings, concept cards and robot drawing
    (compile each `.tex` standalone to get the PDFs in `img/`), and `clouds.py` for the point clouds.

All numbers in the report come from commit `a349089` and can be regenerated with the commands in
the top-level README, section "Reproducing the results".
