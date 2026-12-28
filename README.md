# epicycle-cursor

A chain of circles whose tip follows your mouse.

**[Try it in your browser](https://pedro-gallo.github.io/epicycle-cursor/still.html)**

Move the mouse and the circles turn to follow it. Stop, and they come to rest. Press **H** to show the settings.

## The idea

Fourier epicycles are a well-known [animation](https://www.youtube.com/watch?v=r6sGWTCMz2k&t=43s) (video by 3Blue1Brown). Circles ride on circles, each turning at a constant speed, and the tip of the last radius draws a picture. In this case, the picture has to be known in advance, because it determines the size and speed of every circle.

This project does something similar, but it tracks the mouse instead of a picture. With a set of fixed radii, the circles turn so that the tip follows the mouse (with some restrictions, to make the movement smoother).

## How it works

The chain is treated as a robot arm with one joint per circle. At every step:

1. The mouse position is smoothed, so that the motion has no jerks.
2. Each circle gets a speed at which it would like to turn, as in Fourier epicycles.
3. Many combinations of rotations move the tip in the same way. The code picks the one closest to those preferred speeds.

The third step is a small least-squares problem with an exact formula, so it is fast even with many circles. 

The [docs/paper.md](docs/paper.md) derives it step by step and proves its main properties, including that the circles always come to rest.

## Settings

| Setting | Effect |
|---|---|
| Circles N | number of circles |
| Last / first size q | size of the last circle compared with the first |
| Eagerness λ | how fast the tip corrects its error |
| Mouse smoothing κ | higher values follow the mouse more closely, with less smoothing |
| Natural speed | how fast the circles like to turn while the mouse moves |
| Trail | how long the trail lasts, in seconds |
