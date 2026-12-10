# Final report

- [`CSCI513_Final_Report.pdf`](CSCI513_Final_Report.pdf): the submitted report.
- [`src/`](src/): LaTeX source. Build with `pdflatex main.tex` (run twice) or `tectonic main.tex`
  from inside `src/`; it also uploads to Overleaf as is.
  - `img/`: photos, screenshots and pre-rendered figures.
  - `data/`: the plotted numbers for Figures 9 and 10, written by `figure_sources/make_data.py`
    from the sweeps in `fastsim`.
  - `figure_sources/`: TikZ sources of the scenario drawings and concept cards (compile each
    `.tex` standalone to get the PDFs in `img/`), and `clouds.py` for the point clouds.
    The robot figure is `robot.tex` on top of `robot_render.png`, which `render_robot.py` renders
    from the JetAuto MuJoCo model (URDF meshes, `jetauto.xml` of the campus twin on the
    `shreyash-dev` branch): `python render_robot.py path/to/jetauto.xml .`

All numbers in the report come from the code as submitted (after the peer-table and filter fixes
described in Section 6.5 of the report) and can be regenerated with the commands in the top-level
README, section "Reproducing the results".
