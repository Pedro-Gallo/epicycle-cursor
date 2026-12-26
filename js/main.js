"use strict";

const DT = 1 / 240;   // simulation step (s)
const REACH = 1.2;    // total arm length / distance from center to a corner

// rest: true makes the circles stop when the mouse stops.
function start({ rest }) {
  const canvas = document.getElementById("canvas");
  const ctx = canvas.getContext("2d");
  const panel = createPanel(configure);
  const params = panel.values;

  let width, height, radii, omega, state;
  let points = [];
  let clock = 0, last = null, pending = 0;

  function configure() {
    radii = makeRadii(params.count, params.taper, REACH * Math.hypot(width, height) / 2);
    omega = makeOmega(params.count, params.speed);
    if (!state || state.theta.length !== params.count) {
      state = makeState(radii);
      points = [];
    }
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    width = innerWidth;
    height = innerHeight;
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    points = [];
    configure();
  }

  function frame(now) {
    // The cap avoids a jump when returning to a hidden tab.
    if (last !== null) pending += Math.min(0.1, (now - last) / 1000);
    last = now;
    while (pending >= DT) {
      step(state, radii, omega, mouse, { ...params, rest }, DT);
      pending -= DT;
      clock += DT;
    }

    const [x, y] = tip(state.theta, radii);
    points.push({ x, y, t: clock });
    while (points.length && clock - points[0].t > params.trail) points.shift();
    panel.showDistance(Math.hypot(mouse[0] - x, mouse[1] - y));
    draw(ctx, width, height, radii, state.theta, { points, now: clock, duration: params.trail });
    requestAnimationFrame(frame);
  }

  resize();
  let mouse = [width * 0.2, -height * 0.15];
  addEventListener("resize", resize);
  addEventListener("pointermove", e => {
    mouse = [e.clientX - width / 2, e.clientY - height / 2];
  });
  requestAnimationFrame(frame);
}
