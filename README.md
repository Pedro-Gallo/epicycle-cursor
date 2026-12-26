# epicycle-cursor

A chain of circles, like Fourier epicycles, whose tip follows your mouse. The circles keep their sizes and only turn. When the mouse stops, they come to rest.

Fourier epicycles replay a drawing that is known in advance. Here the only input is the mouse, so the chain works like a robot arm: at each step it finds the rotations that move the tip as needed while staying as close as possible to an epicycle-like motion.

## Run

Open `still.html` in a browser. There is nothing to install or build.

Press **H** to show or hide the settings: number of circles, their sizes, speeds, mouse smoothing and trail.

## Files

- `js/solver.js`: the math
- `js/draw.js`: the drawing
- `js/panel.js`: the settings and their default values
- `js/main.js`: the animation loop
- `docs/paper.md`: the full explanation, with proofs
