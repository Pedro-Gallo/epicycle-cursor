"use strict";
// The math, explained in docs/paper.md. Lengths in pixels, origin at the screen center.

const HALF_SPEED = 200;   // mouse speed (px/s) at which activity() is 1/2

// Sizes from 1 to q with a constant ratio; the first is capped so that the reachable disk has no hole.
function makeRadii(n, q, reach) {
  const r = Array.from({ length: n }, (_, i) => Math.pow(q, i / (n - 1)));
  const others = r.slice(1).reduce((a, b) => a + b, 0);
  r[0] = Math.min(r[0], 0.7 * others);
  const scale = reach / (r[0] + others);
  return r.map(x => x * scale);
}

// base * (1, -1, 2, -2, 3, ...)
function makeOmega(n, base) {
  return Array.from({ length: n }, (_, i) =>
    base * (Math.floor(i / 2) + 1) * (i % 2 ? -1 : 1));
}

function makeState(r) {
  const theta = r.map((_, k) => k * 2.399963);   // golden angle: avoids an aligned start
  const [sx, sy] = tip(theta, r);
  return { theta, sx, sy, svx: 0, svy: 0 };
}

function tip(theta, r) {
  let x = 0, y = 0;
  for (let k = 0; k < r.length; k++) {
    x += r[k] * Math.cos(theta[k]);
    y += r[k] * Math.sin(theta[k]);
  }
  return [x, y];
}

// theta' = omega + J^T (J J^T + d I)^(-1) (v - J omega), with d > 0 only near singular poses
function angularVelocity(theta, r, omega, vx, vy) {
  let a = 0, b = 0, c = 0, jx = 0, jy = 0, rr = 0;
  for (let k = 0; k < r.length; k++) {
    const ux = -r[k] * Math.sin(theta[k]), uy = r[k] * Math.cos(theta[k]);
    a += ux * ux; b += ux * uy; c += uy * uy;
    jx += ux * omega[k]; jy += uy * omega[k];
    rr += r[k] * r[k];
  }
  const minEig = (a + c) / 2 - Math.hypot((a - c) / 2, b);
  const threshold = 0.02 * rr;
  if (minEig < threshold) {
    const d = threshold * (1 - minEig / threshold) ** 2;
    a += d; c += d;
  }
  const det = a * c - b * b;
  const ex = vx - jx, ey = vy - jy;
  const mx = (c * ex - b * ey) / det, my = (a * ey - b * ex) / det;
  return theta.map((t, k) =>
    omega[k] + r[k] * (-Math.sin(t) * mx + Math.cos(t) * my));
}

// 0 when the smoothed mouse is at rest, close to 1 when it is fast.
function activity(svx, svy) {
  const speed = Math.hypot(svx, svy);
  return speed / (speed + HALF_SPEED);
}

function step(state, r, omega, mouse, { lambda, kappa, rest }, dt) {
  const reach = 0.98 * r.reduce((a, b) => a + b, 0);
  const shrink = Math.min(1, reach / (Math.hypot(mouse[0], mouse[1]) || 1));
  const mx = mouse[0] * shrink, my = mouse[1] * shrink;

  state.svx += dt * (kappa * kappa * (mx - state.sx) - 2 * kappa * state.svx);
  state.svy += dt * (kappa * kappa * (my - state.sy) - 2 * kappa * state.svy);
  state.sx += dt * state.svx;
  state.sy += dt * state.svy;

  const [zx, zy] = tip(state.theta, r);
  const vx = state.svx + lambda * (state.sx - zx);
  const vy = state.svy + lambda * (state.sy - zy);

  if (rest) {
    const g = activity(state.svx, state.svy);
    omega = omega.map(w => g * w);
  }
  const rate = angularVelocity(state.theta, r, omega, vx, vy);
  for (let k = 0; k < r.length; k++) state.theta[k] += dt * rate[k];
}
