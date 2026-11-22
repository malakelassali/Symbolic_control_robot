"use strict";

const $ = (id) => document.getElementById(id);
const names = ["R1", "R2", "R3", "R4"];
const roles = {R1: "First destination A", R2: "First destination B", R3: "Final goal", R4: "Forbidden zone"};
const colors = {R1: ["#f8e5e8", "#b6505d"], R2: ["#e4f0e7", "#337e54"], R3: ["#ebe7f6", "#7562ad"], R4: ["#f7f0d4", "#907410"]};
const bounds = ["xmin", "ymin", "xmax", "ymax"];
let token = "", defaults = null, busy = false, picking = false, activeJob = null, pollTimer = null;
const storage = {
  get(key) { try { return JSON.parse(sessionStorage.getItem(key)); } catch { return null; } },
  set(key, value) { try { sessionStorage.setItem(key, JSON.stringify(value)); } catch {} },
  remove(key) { try { sessionStorage.removeItem(key); } catch {} }
};

function createFields() {
  for (const name of names) {
    const row = document.createElement("div");
    row.className = "zone-row";
    row.style.setProperty("--zone-fill", colors[name][0]);
    row.style.setProperty("--zone-stroke", colors[name][1]);
    row.innerHTML = `<div class="zone-heading"><span class="zone-badge">${name}</span><p>${roles[name]}</p></div><div class="bounds-grid"></div>`;
    for (const bound of bounds) {
      const label = document.createElement("label");
      label.textContent = bound[0] + " " + bound.slice(1);
      const input = document.createElement("input");
      Object.assign(input, {id: `${name}-${bound}`, type: "number", min: "0", max: "10", step: "0.1", required: true});
      input.setAttribute("aria-label", `${name} ${bound}`);
      label.append(input);
      row.querySelector(".bounds-grid").append(label);
    }
    $("zones").append(row);
  }
}

function number(id) {
  const input = $(id);
  return input.value.trim() === "" ? NaN : Number(input.value);
}

function readForm() {
  const zones = {};
  for (const name of names) {
    zones[name] = {lower: [number(`${name}-xmin`), number(`${name}-ymin`)],
                   upper: [number(`${name}-xmax`), number(`${name}-ymax`)]};
  }
  return {zones, initial_state: [number("start-x"), number("start-y"), number("heading")],
          branch: $("branch").value, runs: number("runs"), seed: number("seed")};
}

function fillForm(data) {
  for (const name of names) {
    const box = data.zones[name];
    const values = [...box.lower.slice(0, 2), ...box.upper.slice(0, 2)];
    bounds.forEach((bound, i) => { $(`${name}-${bound}`).value = values[i]; });
  }
  if (data.initial_state) {
    ["start-x", "start-y", "heading"].forEach((id, i) => { $(id).value = data.initial_state[i]; });
  }
  for (const key of ["branch", "runs", "seed"]) {
    if (data[key] !== undefined) $(key).value = data[key];
  }
}

function overlaps(a, b) {
  return a.lower.every((lo, i) => lo <= b.upper[i] && b.lower[i] <= a.upper[i]);
}

function validate(data) {
  for (const name of names) {
    const box = data.zones[name];
    if (![...box.lower, ...box.upper].every(Number.isFinite)) return `${name}: enter all four coordinates.`;
    if (box.lower.some((lo, i) => lo >= box.upper[i])) return `${name}: each minimum must be smaller than its maximum.`;
    if (box.lower.some(v => v < 0) || box.upper.some(v => v > 10)) return `${name}: keep the rectangle inside the 0–10 m workspace.`;
    if (name !== "R4" && box.lower.some((lo, axis) => {
      for (let i = 0; i < 100; i++) if (lo <= i / 10 && (i + 1) / 10 <= box.upper[axis]) return false;
      return true;
    })) return `${name}: enlarge this goal so at least one whole 0.1 m grid cell fits inside.`;
  }
  for (let i = 0; i < names.length; i++) for (let j = i + 1; j < names.length; j++) {
    if (overlaps(data.zones[names[i]], data.zones[names[j]])) return `${names[i]} and ${names[j]} overlap or touch. Leave a gap between zones.`;
  }
  if (!data.initial_state.every(Number.isFinite)) return "Enter a finite start x, start y and heading.";
  if (data.initial_state.slice(0, 2).some(v => v < 0 || v > 10)) return "Keep the start inside the 0–10 m workspace.";
  const source = data.initial_state.slice(0, 2).map(v => Math.min(99, Math.floor(v * 10)));
  const cell = {lower: source.map(i => i / 10), upper: source.map(i => (i + 1) / 10)};
  if (overlaps(cell, data.zones.R4)) return "The starting cell touches R4. Move the start away from the forbidden zone.";
  if (data.branch !== "auto") {
    const other = data.branch === "R1" ? "R2" : "R1";
    if (overlaps(cell, data.zones[other])) return `The starting cell touches ${other}, which is excluded by your destination choice.`;
  }
  if (!Number.isInteger(data.runs) || data.runs < 0 || data.runs > 100) return "Choose a whole number of disturbed runs from 0 to 100.";
  if (!Number.isInteger(data.seed) || data.seed < 0 || data.seed > 4294967295) return "Choose a whole random seed from 0 to 4294967295.";
  return "";
}

function svgNode(tag, attributes, text) {
  const node = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  if (text !== undefined) node.textContent = text;
  $("workspace").append(node);
  return node;
}

function drawMap(data) {
  const svg = $("workspace");
  svg.replaceChildren();
  const x = v => 62 + v * 44, y = v => 478 - v * 44;
  svgNode("rect", {x: 62, y: 38, width: 440, height: 440, rx: 1, fill: "#fbfcfd", stroke: "#a8bac6"});
  for (let i = 0; i <= 10; i++) {
    svgNode("line", {x1: x(i), y1: y(0), x2: x(i), y2: y(10), stroke: "#e3eaf0", "stroke-width": 1});
    svgNode("line", {x1: x(0), y1: y(i), x2: x(10), y2: y(i), stroke: "#e3eaf0", "stroke-width": 1});
    if (i % 2 === 0) {
      svgNode("text", {x: x(i), y: 502, fill: "#647c8c", "font-size": 13, "text-anchor": "middle"}, i);
      svgNode("text", {x: 46, y: y(i) + 5, fill: "#647c8c", "font-size": 13, "text-anchor": "end"}, i);
    }
  }
  for (const name of names) {
    const box = data.zones[name];
    if (![...box.lower, ...box.upper].every(Number.isFinite) || box.lower.some((v, i) => v >= box.upper[i])) continue;
    const lo = box.lower.map(v => Math.min(10, Math.max(0, v))), hi = box.upper.map(v => Math.min(10, Math.max(0, v)));
    if (lo.some((v, i) => v >= hi[i])) continue;
    svgNode("rect", {x: x(lo[0]), y: y(hi[1]), width: (hi[0] - lo[0]) * 44, height: (hi[1] - lo[1]) * 44,
      rx: 3, fill: colors[name][0], stroke: colors[name][1], "stroke-width": 1.4});
    svgNode("text", {x: x((lo[0] + hi[0]) / 2), y: y((lo[1] + hi[1]) / 2) + 5,
      "text-anchor": "middle", "font-size": 15, "font-weight": 650, fill: colors[name][1]}, name);
  }
  const [px, py, heading] = data.initial_state;
  if ([px, py, heading].every(Number.isFinite) && px >= 0 && px <= 10 && py >= 0 && py <= 10) {
    const cx = x(px), cy = y(py), dx = Math.cos(heading), dy = -Math.sin(heading);
    svgNode("circle", {cx, cy, r: 12, fill: "#14776d", "fill-opacity": ".10"});
    svgNode("circle", {cx, cy, r: 5, fill: "#14776d", stroke: "white", "stroke-width": 2});
    svgNode("line", {x1: cx, y1: cy, x2: cx + dx * 23, y2: cy + dy * 23, stroke: "#14776d", "stroke-width": 2.5});
    const tipX = cx + dx * 25, tipY = cy + dy * 25;
    svgNode("path", {d: `M ${tipX - dx * 7 - dy * 4} ${tipY - dy * 7 + dx * 4} L ${tipX} ${tipY} L ${tipX - dx * 7 + dy * 4} ${tipY - dy * 7 - dx * 4}`,
      stroke: "#14776d", "stroke-width": 2.5, fill: "none"});
  }
  svgNode("text", {x: 282, y: 530, "text-anchor": "middle", fill: "#647c8c", "font-size": 14}, "x (m)");
  svgNode("text", {x: 18, y: 258, transform: "rotate(-90 18 258)", "text-anchor": "middle", fill: "#647c8c", "font-size": 14}, "y (m)");
}

function feedback(message, error = false) {
  $("validation").textContent = message;
  $("validation").classList.toggle("error", error);
}

function updateForm() {
  const data = readForm(), error = validate(data);
  drawMap(data);
  feedback(error || "Four zones are valid. Ready to compute the mission.", !!error);
  $("compute").disabled = busy || !token || !!error;
  if (!busy) storage.set("robot-form", data);
}

function setBusy(value) {
  busy = value;
  $("zone-fields").disabled = value;
  $("settings-fields").disabled = value;
  for (const id of ["reset", "import-zones", "pick-start"]) $(id).disabled = value;
  $("cancel").hidden = !value;
  $("compute-label").textContent = value ? "Computing…" : "Compute & visualize";
  $("ready-label").textContent = value ? "Computing your mission" : "Ready when you are";
  $("compute-note").textContent = value ? "You can cancel safely. Your computer is doing the calculation locally." : "A new layout usually takes about a minute. Saved layouts load faster.";
  picking = false;
  $("pick-start").setAttribute("aria-pressed", "false");
  $("workspace").classList.remove("picking");
  $("map-subtitle").textContent = "Updates as you edit the coordinates";
  updateForm();
}

async function api(path, options = {}) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 10000);
  try {
    const response = await fetch(path, {...options, signal: controller.signal,
      headers: {"Content-Type": "application/json", "X-Robot-Token": token, ...options.headers}});
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || `Request failed (${response.status})`);
    return data;
  } finally { clearTimeout(timeout); }
}

function showProgress(job) {
  $("progress-panel").hidden = false;
  $("progress-panel").classList.toggle("failed", job.status === "failed");
  $("progress-title").textContent = ({running: "Computing controller", cancelling: "Cancelling computation", cancelled: "Computation cancelled", failed: "Could not complete this mission", completed: "Computation complete"})[job.status];
  $("progress-spinner").hidden = !["running", "cancelling"].includes(job.status);
  $("elapsed").textContent = `${Math.round(job.elapsed_seconds)} s`;
  $("progress-message").textContent = job.message;
  $("progress-log").textContent = (job.logs || []).join("\n");
}

function showResults(job) {
  const summary = job.summary, base = `/api/jobs/${job.id}`;
  $("result-image").src = `${base}/plot`;
  $("download-plot").href = `${base}/plot`;
  $("download-data").href = `${base}/data`;
  $("result-stats").replaceChildren();
  const values = [[summary.nominal_steps, "nominal model steps"], [summary.completed_runs, "completed runs"],
    [summary.checked_actions, "independently checked actions"], [`${summary.synthesis_or_load_seconds.toFixed(2)} s`, "controller computation / load"]];
  for (const [value, label] of values) {
    const item = document.createElement("div");
    item.className = "stat";
    const strong = document.createElement("strong"), caption = document.createElement("span");
    strong.textContent = value; caption.textContent = label;
    item.append(strong, caption); $("result-stats").append(item);
  }
  const visits = summary.disturbed_first_visits;
  $("result-context").textContent = summary.disturbed_runs ? `Observed first visits in ${summary.disturbed_runs} disturbed runs: R1 = ${visits.R1}, R2 = ${visits.R2}. All runs then reached R3.` : "Nominal trajectory only. Increase disturbed runs to compare disturbance experiments.";
  $("results").hidden = false;
  $("progress-panel").hidden = true;
  $("results").scrollIntoView({behavior: "smooth", block: "start"});
}

async function pollJob() {
  if (!activeJob) return;
  try {
    const job = await api(`/api/jobs/${activeJob}`);
    showProgress(job);
    if (["completed", "failed", "cancelled"].includes(job.status)) {
      activeJob = null; storage.remove("robot-job"); setBusy(false);
      if (job.status === "completed") {
        storage.set("robot-last-job", {id: job.id, request: job.request});
        showResults(job);
      }
      else feedback(job.message, job.status === "failed");
      return;
    }
  } catch (error) {
    if (error.message.includes("not found")) {
      activeJob = null; storage.remove("robot-job"); setBusy(false);
      feedback("The local server restarted. Start a new computation to continue.", true);
      $("progress-panel").hidden = true;
      return;
    }
    $("progress-message").textContent = "Connection interrupted. Keep the local server running; reconnecting…";
  }
  pollTimer = setTimeout(pollJob, 1000);
}

$("mission-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (busy || !token) return;
  const data = readForm(), error = validate(data);
  if (error) { feedback(error, true); return; }
  $("results").hidden = true;
  setBusy(true);
  try {
    const job = await api("/api/jobs", {method: "POST", body: JSON.stringify(data)});
    activeJob = job.id; storage.set("robot-job", {id: job.id, request: data});
    showProgress(job); pollJob();
  } catch (error) { setBusy(false); feedback(error.message, true); }
});

$("mission-form").addEventListener("input", () => {
  if (!busy) { $("results").hidden = true; storage.remove("robot-last-job"); }
  updateForm();
});
$("mission-form").addEventListener("change", updateForm);
$("cancel").addEventListener("click", async () => {
  if (!activeJob) return;
  $("cancel").disabled = true;
  try { showProgress(await api(`/api/jobs/${activeJob}/cancel`, {method: "POST", body: "{}"})); }
  catch (error) { feedback(error.message, true); }
  finally { $("cancel").disabled = false; }
});
$("reset").addEventListener("click", () => {
  fillForm({zones: defaults.zones}); $("results").hidden = true; storage.remove("robot-last-job"); updateForm();
});
$("pick-start").addEventListener("click", () => {
  picking = !picking;
  $("pick-start").setAttribute("aria-pressed", String(picking));
  $("workspace").classList.toggle("picking", picking);
  $("map-subtitle").textContent = picking ? "Click inside the map to place the robot start" : "Updates as you edit the coordinates";
});
$("workspace").addEventListener("click", (event) => {
  if (!picking || busy) return;
  const point = $("workspace").createSVGPoint(); point.x = event.clientX; point.y = event.clientY;
  const local = point.matrixTransform($("workspace").getScreenCTM().inverse());
  const px = (local.x - 62) / 44, py = (478 - local.y) / 44;
  if (px < 0 || px > 10 || py < 0 || py > 10) return;
  $("start-x").value = px.toFixed(2); $("start-y").value = py.toFixed(2);
  $("results").hidden = true; updateForm();
});
$("import-zones").addEventListener("click", () => $("zone-file").click());
$("zone-file").addEventListener("change", async () => {
  const file = $("zone-file").files[0]; if (!file || busy) return;
  try {
    if (file.size > 16384) throw new Error("Choose a small zone JSON file (under 16 KB).");
    const zones = JSON.parse((await file.text()).replace(/^\uFEFF/, ""));
    if (!zones || Object.keys(zones).sort().join() !== names.join()) throw new Error("The JSON must define exactly R1, R2, R3 and R4.");
    for (const name of names) {
      if (!zones[name] || !Array.isArray(zones[name].lower) || !Array.isArray(zones[name].upper)
          || zones[name].lower.length !== 2 || zones[name].upper.length !== 2
          || ![...zones[name].lower, ...zones[name].upper].every(v => typeof v === "number" && Number.isFinite(v))) {
        throw new Error(`${name}: expected lower [xmin, ymin] and upper [xmax, ymax].`);
      }
    }
    fillForm({zones}); $("results").hidden = true; updateForm();
  } catch (error) { feedback(error.message, true); }
  finally { $("zone-file").value = ""; }
});
$("export-zones").addEventListener("click", () => {
  const data = readForm(), error = validate(data);
  if (error) { feedback(error, true); return; }
  const url = URL.createObjectURL(new Blob([JSON.stringify(data.zones, null, 2) + "\n"], {type: "application/json"}));
  const anchor = document.createElement("a"); anchor.href = url; anchor.download = "robot-zones.json";
  document.body.append(anchor); anchor.click(); anchor.remove(); setTimeout(() => URL.revokeObjectURL(url), 1000);
});

async function initialize() {
  if (location.protocol === "file:") return;
  createFields();
  try {
    defaults = await api("/api/config"); token = defaults.token;
    fillForm({...defaults, branch: "auto", runs: 50, seed: 7});
    $("startup-help").hidden = true;
    $("app-content").hidden = false;
    const saved = storage.get("robot-form");
    if (saved && saved.zones && names.every(name => saved.zones[name]?.lower?.length === 2 && saved.zones[name]?.upper?.length === 2)) fillForm(saved);
    updateForm();
    const existing = storage.get("robot-job");
    if (existing?.id && existing?.request) {
      fillForm(existing.request); activeJob = existing.id; setBusy(true); pollJob();
    } else {
      const last = storage.get("robot-last-job");
      if (last?.id && JSON.stringify(readForm()) === JSON.stringify(last.request)) {
        try {
          const job = await api(`/api/jobs/${last.id}`);
          if (job.status === "completed") showResults(job);
        } catch { storage.remove("robot-last-job"); }
      }
    }
  } catch (error) {
    $("startup-help").hidden = false;
    $("app-content").hidden = true;
    $("startup-message").textContent = "Cannot connect to the robot controller. In the project folder, double-click Start Robot UI.cmd, keep its terminal window open, and use the local address it prints. Then reload this page.";
  }
}
initialize();
