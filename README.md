# epicycle-cursor

A chain of circles whose tip follows your mouse.

**[Try it in your browser](https://pedro-gallo.github.io/epicycle-cursor/still.html)**

Move the mouse and the circles turn to follow it. Stop, and they come to rest. Press **H** to show the settings.

## The idea

Fourier epicycles are a well-known animation: circles riding on circles, each turning at a constant speed, while the last one draws a picture. The picture has to be known in advance, because it determines the size and speed of every circle.

This project keeps the look but drops the picture. The only input is the mouse, and nobody knows where it will go next. The circles keep their sizes, so the only thing that can react is how they turn.

## How it works

The chain is treated as a robot arm with one joint per circle. At every step:

1. The mouse position is smoothed, so that the motion has no jerks.
2. Each circle gets a speed at which it would like to turn, as in Fourier epicycles. These speeds fade to zero as the mouse stops.
3. Many combinations of rotations move the tip in the same way. The code picks the one closest to those preferred speeds.

The third step is a small least-squares problem with an exact formula, so it is fast even with many circles. The [paper](docs/paper.md) derives it step by step and proves its main properties, including that the circles always come to rest.

## Settings

| Setting | Effect |
|---|---|
| Circles N | number of circles; more circles means smaller ones |
| Last / first size q | size of the last circle compared with the first |
| Eagerness λ | how fast the tip corrects its error |
| Mouse smoothing κ | higher values follow the mouse more closely, with less smoothing |
| Natural speed | how fast the circles like to turn while the mouse moves |
| Trail | how long the trail lasts, in seconds |

## Run it locally

Download the repo and open `still.html`. It is plain HTML, JavaScript and Canvas, with nothing to install or build.

## Files

| File | Content |
|---|---|
| `still.html` | the page |
| `js/solver.js` | the math |
| `js/draw.js` | the drawing |
| `js/panel.js` | the settings and their default values |
| `js/main.js` | the animation loop |
| `docs/paper.md` | the full explanation, with proofs |
