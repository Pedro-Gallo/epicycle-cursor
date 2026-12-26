# Project context

Decisions and working notes that the code does not show. The math is in [paper.md](paper.md): the main text describes `still.html`, and Appendix A describes `index.html`.

## Goal

A chain of circles (epicycles) whose tip follows the mouse. It will later become a Windows wallpaper; hosting it is out of scope for now.

- There is no picture to draw. The only input is the mouse.
- The radii stay fixed during the motion. This is an aesthetic requirement.
- Plain HTML, JavaScript and Canvas, with no build step or dependencies.

## Two versions, both kept

- `still.html`: the circles rest when the mouse stops. **This is the preferred one.**
- `index.html`: the circles keep turning when the mouse stops.

They share all the code and differ only in `start({ rest })`. With `rest` on, the natural speeds are multiplied by `|s'| / (|s'| + HALF_SPEED)`, where `s'` is the velocity of the smoothed mouse. The paper calls this factor the activity.

## Decisions

| Decision | Reason |
|---|---|
| Fixed radii, free angles (inverse kinematics) | Constant speeds cannot react to the mouse, a DFT of recent samples changes the radii, and moving the base only makes the chain orbit the cursor |
| Radii shrink by a constant ratio | With `k^(-p)` the first circles were too big and the last ones looked all the same |
| Arm length is 1.2 times the center-to-corner distance | With 1.5 the circles were too big |
| First size capped at 0.7 of the sum of the others | Avoids a hole around the center; only acts for N = 5 or 6 with small q |
| Classic scripts, not ES modules | The pages must open by double-click, and browsers block modules on `file://` |

The default slider values are in `js/panel.js` and were chosen by eye.

## Known behavior

- Most of the visible delay comes from the mouse smoothing: about `2 / kappa` seconds at constant speed. Raise `kappa` to reduce it; `lambda` does not help.
- `index.html` can freeze when the mouse stops far from the center and `q` is 0.25 or more. No case was found for `q` up to 0.2.
- For N = 5 or 6, the tip can briefly lose accuracy near singular poses.

## Conventions

- Code: simple and direct, with few comments.
- Paper: introduce each symbol and idea in the text before its definition, motivate concepts from other fields, use small rigorous steps, and keep what is proved separate from what was only observed.
- Measured numbers in the paper come from simulations. If the solver, the radii or the test settings change, rerun them before editing the text.
- The math must render in GitHub Markdown.

## Testing

There is no test suite. So far the checks were temporary scripts that load `js/solver.js` in headless Chrome (Node is not installed in WSL):

    "/mnt/c/Program Files/Google/Chrome/Application/chrome.exe" --headless --dump-dom <file URL>

With `--dump-dom`, `requestAnimationFrame` did not advance the page. To test a whole page, replace it with a timer.

## Open

- Wallpaper hosting.
