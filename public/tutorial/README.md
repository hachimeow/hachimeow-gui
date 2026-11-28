# HachiMeow GUI tutorial media

Tutorial screenshots and recordings are referenced by
`src/components/Tutorial.tsx`. Vite serves `public/` at the site root, so
`public/tutorial/01-connect.png` is loaded as `/tutorial/01-connect.png`.

## Landing-page "Getting started" guide

`HOME_SLIDES` references these files, which have not been supplied yet:

- `01-connect.png`  — choosing the CAN interface and pressing Connect
- `02-select.png`   — picking a motor from the sidebar
- `03-drive.mp4`    — driving a motor and watching the chart

## Current screenshot tutorials

The **Tutorial / 使用教程** button opens the matching entry in `TUTORIALS`.
These screenshot sets are currently referenced:

- `control/01.png` through `08.png` — Motor Control.
- `smartknob/01.png` through `04.png` — SmartKnob.
- `canalyzer/01.png` through `02.png` — CAN Analyzer.

`changeId/01.png` through `04.png` and `zero/01.png` through `02.png` are
historical assets with no current tutorial reference. Device Settings now
documents communication settings and position presets in `SETTINGS_SLIDES`.
Do not reuse those older screenshots without checking them against the
current workflow.

## Placeholder and text tutorials

`hopea3`, `zenoh`, `arm`, `config`, and `calibrationUpdate` each use three
placeholder screenshot paths, `/<tool>/01.png` through `03.png` under
`/tutorial/`. These files have not been supplied yet. Other written guides,
including Device Settings, use text slides without requiring an image.

When supplying a placeholder tutorial, add the media and replace its step
titles and body text in `TUTORIALS`. Adjust the `placeholderSlides` count if
needed. For a recording, add an `.mp4` and set `media.type` to `"video"`.

Slides whose media file is missing fall back to a "(screenshot / video goes here)"
caption automatically, so every tutorial works before you add real media.
Capture new screenshots from HachiMeow GUI, with its current title, icon, and
device labels. Keep genuine hardware model names and raw protocol identities
as reported. Recommended image size: ~1200×840 (the slide area is 640px wide ×
280px tall).
