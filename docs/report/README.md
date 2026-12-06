# Report, slides and demo

| File | What |
| --- | --- |
| `report.pdf`, `report.docx` | Technical report (handout deliverable 6) |
| `slides.pptx` | Final presentation, 10 slides, with speaker notes |
| `DEMO_VIDEO.md` | Shot list for the demonstration video |
| `figures/` | Figures used by the report and the slides |
| `content.js` | Report text: the single source of both `report.pdf` and `report.docx` |
| `build.js`, `slides.js` | Generators |
| `tools/` | Figure scripts (matplotlib); `make_slide_figures.py` draws the slide figures from the recordings |

The dataset (all eight device recordings, calibration, map, survey, README)
is packaged outside the repository because of its size (342 MB; 60 MB for
the representative closed loop alone).

## Rebuilding

```bash
npm install docx pptxgenjs          # once, in this folder
node build.js                       # report.html + report.docx
"/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" --headless --no-pdf-header-footer --print-to-pdf=report.pdf "file://$PWD/report.html"
node slides.js                      # slides.pptx
```

Figures: process the sessions on the Mac (the same code as the app, through
a `flutter test` replay) and copy each run's `results/` folder into one
directory per run, then
`python3 tools/make_figures.py <runs dir> figures <map_lab.json> <ground_truth_room2.json>`
and `python3 tools/make_diagram.py figures`.
