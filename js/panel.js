"use strict";

const CONTROLS = [
  { id: "count",  label: "Circles N",               min: 5, max: 60, step: 1,    value: 10 },
  { id: "taper",  label: "Last / first size q",     min: 0.05, max: 1, step: 0.05, value: 0.05 },
  { id: "lambda", label: "Eagerness λ (1/s)",       min: 1, max: 30, step: 0.5,  value: 10 },
  { id: "kappa",  label: "Mouse smoothing κ (1/s)", min: 2, max: 40, step: 1,    value: 5 },
  { id: "speed",  label: "Natural speed",           min: 0, max: 2,  step: 0.05, value: 0.3 },
  { id: "trail",  label: "Trail (s)",               min: 0, max: 10, step: 0.5,  value: 3 },
];

function createPanel(onChange) {
  const form = document.createElement("form");
  form.id = "panel";
  form.innerHTML = CONTROLS.map(c => `
    <label><span class="row">${c.label} <output>${c.value}</output></span>
      <input type="range" id="${c.id}" min="${c.min}" max="${c.max}" step="${c.step}" value="${c.value}"></label>`
  ).join("") + `
    <div class="row">Tip to mouse <span id="stats"></span></div>
    <p>Press H to hide this panel.</p>`;
  document.body.append(form);

  const stats = form.querySelector("#stats");
  const values = Object.fromEntries(CONTROLS.map(c => [c.id, c.value]));

  form.addEventListener("input", e => {
    values[e.target.id] = +e.target.value;
    e.target.parentElement.querySelector("output").value = e.target.value;
    onChange();
  });
  form.addEventListener("submit", e => e.preventDefault());
  form.hidden = !form.hidden;
  addEventListener("keydown", e => {
    if (e.key.toLowerCase() === "h") form.hidden = !form.hidden;
  });

  return {
    values,
    showDistance(px) { stats.textContent = px.toFixed(1) + " px"; },
  };
}
