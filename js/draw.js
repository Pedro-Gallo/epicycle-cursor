"use strict";

const COOL = [125, 170, 230];   // first circle
const WARM = [255, 190, 115];   // last circle, trail and tip

function draw(ctx, width, height, radii, theta, trail) {
  ctx.save();
  ctx.translate(width / 2, height / 2);
  drawBackground(ctx, width, height);
  const joints = drawCircles(ctx, radii, theta);
  drawArm(ctx, joints);
  drawTrail(ctx, trail);
  drawTip(ctx, joints[joints.length - 1]);
  ctx.restore();
}

function rgba([r, g, b], alpha) {
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

function drawBackground(ctx, width, height) {
  const glow = ctx.createRadialGradient(0, 0, 0, 0, 0, Math.hypot(width, height) / 2);
  glow.addColorStop(0, "#27324a");
  glow.addColorStop(1, "#161c2b");
  ctx.fillStyle = glow;
  ctx.fillRect(-width / 2, -height / 2, width, height);
}

// Colors go from COOL to WARM along the chain.
function drawCircles(ctx, radii, theta) {
  let x = 0, y = 0;
  const joints = [[x, y]];
  ctx.lineWidth = 1.25;
  for (let k = 0; k < radii.length; k++) {
    const mix = k / (radii.length - 1);
    ctx.strokeStyle = rgba(COOL.map((c, i) => Math.round(c + mix * (WARM[i] - c))), 0.45);
    ctx.beginPath();
    ctx.arc(x, y, radii[k], 0, 2 * Math.PI);
    ctx.stroke();
    x += radii[k] * Math.cos(theta[k]);
    y += radii[k] * Math.sin(theta[k]);
    joints.push([x, y]);
  }
  return joints;
}

function drawArm(ctx, joints) {
  ctx.strokeStyle = "rgba(215, 225, 240, 0.3)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (const [x, y] of joints) ctx.lineTo(x, y);
  ctx.stroke();

  ctx.fillStyle = "rgba(215, 225, 240, 0.55)";
  for (const [x, y] of joints) drawDot(ctx, x, y, 1.75);
}

// The trail gets thinner and fainter with age. trail: { points: [{ x, y, t }], now, duration }
function drawTrail(ctx, { points, now, duration }) {
  for (let i = 1; i < points.length; i++) {
    const life = Math.max(0, 1 - (now - points[i].t) / duration);
    ctx.strokeStyle = rgba(WARM, life);
    ctx.lineWidth = 0.5 + 2.5 * life;
    ctx.beginPath();
    ctx.moveTo(points[i - 1].x, points[i - 1].y);
    ctx.lineTo(points[i].x, points[i].y);
    ctx.stroke();
  }
}

function drawTip(ctx, [x, y]) {
  const halo = ctx.createRadialGradient(x, y, 0, x, y, 22);
  halo.addColorStop(0, rgba(WARM, 0.45));
  halo.addColorStop(1, rgba(WARM, 0));
  ctx.fillStyle = halo;
  drawDot(ctx, x, y, 22);
  ctx.fillStyle = rgba(WARM, 1);
  drawDot(ctx, x, y, 4);
}

function drawDot(ctx, x, y, radius) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  ctx.fill();
}
