// Operator screen. It shows what pendulum_rig reports and sends requests; it never computes a
// torque. Closing or hiding it stops the motors, because the program then misses its sign of life.

const SECONDS_SHOWN = 10;
const STALE_AFTER_MS = 600;
const ALIVE_EVERY_MS = 300;
const ANGLE_SCALE = 180;
const DEGREES = 180 / Math.PI;

const CONTROLLERS = {
  pid: "PID",
  mpc: "Model predictive (MPC)",
  neural: "Neural network (imitation)",
  cascade: "Loops inside the ODrive",
  rl: "Neural network (reinforced)",
  external: "Another program (ROS 2)",
};

const FAULTS = {
  EstopOpen: "The stop button is pressed. Turn it to release it.",
  HeartbeatLost: "The motor drive is silent. Check its power, the stop button and the CAN cable.",
  MotorAngleLost: "No motor angle arrives. Check the CAN cable and the drive settings.",
  DriveError: "The motor drive reports an error. Clear the fault once the cause is gone.",
  DriveNotArmed: "The motor drive switched itself off.",
  EncoderJump: "An encoder reading jumped. Check the encoder cable and the magnet.",
  EncoderFrozen: "An encoder is stuck on one value. Check the magnet and the cable.",
  SpeedLimit: "A link turned too fast.",
  OffReference: "A link was not where it should be. Look for something in its way, then check " +
    "its belt before you start again.",
  BusVoltage: "The supply voltage is out of range. Check the supply and the stop button.",
  LoopOverrun: "The control loop was late. Close other programs on this computer.",
  BadCommand: "The controller returned an invalid command, or the other program sent none in time.",
  ArmTimeout: "The motor drive did not start in time.",
  OperatorStop: "You stopped the motors.",
  OperatorLost: "This screen was closed or hidden, so the motors stopped.",
  HomeUnknown: "Hang both links straight down by hand, let go, and look: the lower link may need " +
    "a push. Then confirm.",
  NotHanging: "A link does not hang where its encoder says. Straighten it. If it is straight, its " +
    "belt has slipped or its zero has moved. Measure the zero again.",
  ForeignSender: "Another program is sending commands to the drive. Close it.",
};

/** Bits that only say which motor or link a fault belongs to. */
const PLACES = { AxisUpper: "upper link, motor 1", AxisLower: "lower link, motor 2" };

/** Poses in degrees from hanging, or speeds in rad/s. */
const POSES = {
  up: [{ value: 180 }, { value: 180 }],
  folded: [{ value: 180 }, { value: 0 }],
  level: [{ value: 90 }, { value: 90 }],
  turn: [{ spin: true, value: 4 }, { spin: true, value: -4 }],
  rest: [{ spin: true, value: 0 }, { spin: true, value: 0 }],
};

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

let info = null;
let status = null;
let lastMessage = -Infinity;
const history = {
  t: [], upper: [], lower: [], upper_speed: [], lower_speed: [],
  upper_target: [], lower_target: [], upper_torque: [], lower_torque: [],
};

/** Angle from hanging, in degrees between -180 and 180. */
function fromHanging(angle) {
  const turn = 2 * Math.PI;
  return (angle - turn * Math.round(angle / turn)) * DEGREES;
}

async function send(path, body = "") {
  try {
    const response = await fetch(`/api/${path}`, {
      method: "POST",
      headers: { "X-Pendulum": "operator", "Content-Type": "text/plain" },
      body,
    });
    return response.ok;
  } catch {
    return false; // The stream shows a lost connection within half a second.
  }
}

// ---------------------------------------------------------------- Dial

const SVG = "http://www.w3.org/2000/svg";

/** Point at a radius; angle zero hangs down and grows counter-clockwise, as in the model. */
const point = (radius, angle) => [radius * Math.sin(angle), radius * Math.cos(angle)];

function drawScale() {
  for (let degrees = 0; degrees < 360; degrees += 10) {
    const angle = degrees / DEGREES;
    const major = degrees % 30 === 0;
    const [x1, y1] = point(138, angle);
    const [x2, y2] = point(major ? 147 : 143, angle);
    const tick = document.createElementNS(SVG, "line");
    for (const [name, value] of Object.entries({ x1, y1, x2, y2 })) tick.setAttribute(name, value);
    tick.setAttribute("class", major ? "tick major" : "tick");
    $("ticks").append(tick);
    if (major) {
      const label = document.createElementNS(SVG, "text");
      const [x, y] = point(158, angle);
      label.setAttribute("x", x);
      label.setAttribute("y", y);
      label.setAttribute("class", "tick-label");
      label.textContent = `${degrees > 180 ? degrees - 360 : degrees}°`;
      $("ticks").append(label);
    }
  }
}

/** Elbow and tip of the drawn links at one sample. Their lengths are to scale. */
function joints(upper, lower) {
  const scale = 128 / (info.upper_length + info.lower_length);
  const elbow = point(scale * info.upper_length, upper);
  const reach = point(scale * info.lower_length, lower);
  return { elbow, tip: [elbow[0] + reach[0], elbow[1] + reach[1]] };
}

function placeLine(id, [x1, y1], [x2, y2]) {
  for (const [name, value] of Object.entries({ x1, y1, x2, y2 })) $(id).setAttribute(name, value);
}

function drawDial() {
  const angle = history.upper.at(-1);
  const { elbow, tip } = joints(angle, history.lower.at(-1));
  placeLine("upper", [0, 0], elbow);
  placeLine("lower", elbow, tip);
  $("elbow").setAttribute("cx", elbow[0]);
  $("elbow").setAttribute("cy", elbow[1]);

  const lower = history.lower.slice(-40);
  const path = history.upper.slice(-40).map((a, i) => joints(a, lower[i]).tip.join(" "));
  $("trail").setAttribute("d", `M${path.join(" L")}`);

  const running = status?.mode === "active";
  const target = joints(history.upper_target.at(-1), history.lower_target.at(-1));
  placeLine("upper-target", [0, 0], running ? target.elbow : [0, 0]);
  placeLine("lower-target", target.elbow, running ? target.tip : target.elbow);
}

// ---------------------------------------------------------------- Charts

/** One or two lines over the last seconds. Limits are dashed; the pointer reads off the values. */
class Chart {
  constructor(id, lines, range, limit, convert = (values) => values) {
    Object.assign(this, { lines, range, limit, convert, pointer: null });
    this.canvas = $(id);
    this.canvas.addEventListener("pointermove", (e) => (this.pointer = e.offsetX));
    this.canvas.addEventListener("pointerleave", () => (this.pointer = null));
  }

  draw() {
    const { canvas } = this;
    const values = this.lines.map(({ key }) => this.convert(history[key]));
    const scale = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
      canvas.width = Math.round(width * scale);
      canvas.height = Math.round(height * scale);
    }
    const g = canvas.getContext("2d");
    g.setTransform(scale, 0, 0, scale, 0, 0);
    g.clearRect(0, 0, width, height);
    g.font = `12px ${getComputedStyle(canvas).fontFamily}`;

    const left = 38;
    const right = width - 6;
    const top = 8;
    const bottom = height - 20;
    const end = history.t.at(-1) ?? 0;
    const x = (t) => right - ((end - t) / SECONDS_SHOWN) * (right - left);
    const y = (v) => top + ((this.range - v) / (2 * this.range)) * (bottom - top);

    g.lineWidth = 1;
    g.textBaseline = "middle";
    for (const value of [-this.range, 0, this.range]) {
      g.strokeStyle = css("--line");
      g.beginPath();
      g.moveTo(left, y(value));
      g.lineTo(right, y(value));
      g.stroke();
      g.fillStyle = css("--quiet");
      g.textAlign = "right";
      g.fillText(Number(value.toFixed(2)), left - 6, y(value));
    }
    g.textBaseline = "bottom";
    g.fillText("now", right, height);
    g.textAlign = "left";
    g.fillText(`${SECONDS_SHOWN} s ago`, left, height);
    if (this.limit) {
      g.setLineDash([5, 4]);
      g.strokeStyle = css("--quiet");
      for (const value of [-this.limit, this.limit]) {
        g.beginPath();
        g.moveTo(left, y(value));
        g.lineTo(right, y(value));
        g.stroke();
      }
      g.setLineDash([]);
      g.textBaseline = "bottom";
      g.fillText("limit", left + 4, y(this.limit) - 1);
    }

    g.save();
    g.beginPath();
    g.rect(left, 0, right - left, height);
    g.clip();
    g.lineWidth = 2;
    g.lineJoin = "round";
    this.lines.forEach(({ color, dashed }, line) => {
      g.strokeStyle = css(color);
      g.setLineDash(dashed ? [2, 4] : []);
      g.beginPath();
      let previous = null;
      history.t.forEach((t, i) => {
        const value = values[line][i];
        // Going past the edge of the scale is not a jump of the link, so the line is broken there.
        const jump = previous !== null && Math.abs(value - previous) > this.range;
        if (previous === null || jump) g.moveTo(x(t), y(value));
        else g.lineTo(x(t), y(value));
        previous = value;
      });
      g.stroke();
    });
    g.restore();

    if (this.pointer !== null && history.t.length > 0) {
      const time = end - ((right - this.pointer) / (right - left)) * SECONDS_SHOWN;
      let nearest = history.t.findIndex((t) => t >= time);
      if (nearest < 0) nearest = history.t.length - 1;
      const at = x(history.t[nearest]);
      const shown = this.lines.map((line, i) => [line, i]).filter(([line]) => !line.dashed);
      const read = shown.map(([{ name }, i]) => `${name}${values[i][nearest].toFixed(2)}`);
      g.strokeStyle = css("--quiet");
      g.lineWidth = 1;
      g.beginPath();
      g.moveTo(at, top);
      g.lineTo(at, bottom);
      g.stroke();
      const text = `${read.join(", ")}, ${(end - history.t[nearest]).toFixed(1)} s ago`;
      const wide = g.measureText(text).width + 12;
      const box = Math.min(Math.max(at + 6, left), right - wide);
      g.fillStyle = css("--ink");
      g.fillRect(box, top, wide, 20);
      g.fillStyle = css("--panel");
      g.textBaseline = "middle";
      g.fillText(text, box + 6, top + 10);
    }
  }
}

let charts = [];

// ---------------------------------------------------------------- State

const ACTIONS = {
  start: ["Start motors", "arm"],
  clear: ["Clear fault", "reset"],
  hanging: ["Both links hang straight", "hanging"],
  lower: ["Lower and switch off", "lower"],
};

/** What the main button does in the current state, or null if there is nothing to do. */
function nextAction() {
  if (!status) return null;
  if (status.mode === "fault") return "clear";
  if (status.mode === "active") return status.lowering ? null : "lower";
  if (status.mode !== "disarmed") return null;
  if (status.faults.length === 0) return "start";
  if (status.faults.includes("DriveError") || status.faults.includes("ForeignSender")) return "clear";
  return status.faults.includes("HomeUnknown") ? "hanging" : null;
}

function describe() {
  if (!status) return ["No connection", "The motors stop by themselves when this program ends."];
  switch (status.mode) {
    case "disarmed":
      if (status.faults.length > 0) return ["Not ready", "Before the motors can start:"];
      return ["Ready", info.real
        ? "Keep everyone and everything out of the circle of both links, and the stop button within reach."
        : "The motors are off and both links hang freely."];
    case "arming":
      return ["Starting", "Waiting for the motor drive."];
    case "active":
      return status.lowering
        ? ["Lowering", "The motors switch off once both links hang."]
        : ["Running", "Both links follow their targets. Pick a pose or a speed."];
    case "recovering":
      return ["Clearing", "Waiting for the motor drive."];
    default:
      return ["Stopped", "The motors are off. Fix the cause, then clear the fault:"];
  }
}

/** Faults as sentences, with the place they came from. */
function explainFaults() {
  const faults = status?.faults ?? [];
  const places = faults.filter((name) => PLACES[name]).map((name) => PLACES[name]);
  const texts = faults.filter((name) => !PLACES[name]).map((name) => FAULTS[name] ?? name);
  if (places.length > 0 && texts.length > 0) texts.push(`Where: ${places.join(" and ")}.`);
  return texts;
}

function setText(element, text) {
  if (element.textContent !== text) element.textContent = text;
}

function showState() {
  const [title, advice] = describe();
  $("status").dataset.mode = status ? status.mode : "offline";
  setText($("state"), title);
  setText($("advice"), advice);
  const reasons = explainFaults();
  if ($("reasons").dataset.shown !== reasons.join()) {
    $("reasons").dataset.shown = reasons.join();
    $("reasons").replaceChildren(...reasons.map((text) => {
      const item = document.createElement("li");
      item.textContent = text;
      return item;
    }));
  }
  const action = nextAction();
  $("action").disabled = action === null;
  setText($("action"), ACTIONS[action ?? "start"][0]);
  const running = ["active", "arming", "recovering"].includes(status?.mode);
  $("motion").disabled = status?.mode !== "active" || status.lowering;
  $("controller").disabled = !status || running;
  if (status && document.activeElement !== $("controller")) {
    $("controller").value = info.controllers[status.controller];
  }
}

function showReadings() {
  const turns = (key) => Math.round(history[key].at(-1) / (2 * Math.PI));
  setText($("upper-angle"), `${fromHanging(history.upper.at(-1)).toFixed(1)}°`);
  setText($("lower-angle"), `${fromHanging(history.lower.at(-1)).toFixed(1)}°`);
  setText($("turns"), `${turns("upper")} / ${turns("lower")}`);
  setText($("bus"), `${status.bus.toFixed(1)} V`);
}

function receive(message) {
  for (const key of Object.keys(history)) history[key].push(...message[key]);
  const oldest = history.t.at(-1) - SECONDS_SHOWN;
  const keep = history.t.findIndex((t) => t >= oldest);
  for (const key of Object.keys(history)) history[key].splice(0, keep);
  status = message;
  lastMessage = performance.now();
}

function frame() {
  const stale = performance.now() - lastMessage > STALE_AFTER_MS;
  document.body.classList.toggle("stale", stale);
  if (stale) status = null;
  if (info) {
    showState();
    if (status) {
      showReadings();
      drawDial();
      for (const chart of charts) chart.draw();
    }
  }
  requestAnimationFrame(frame);
}

function move(link, { spin = false, value }) {
  const speed = document.querySelector(`form[data-link="${link}"] [name="speed"]`);
  speed.value = spin ? value : 0;
  speed.parentElement.querySelector("output").value = speed.value;
  return send("move", JSON.stringify({ link, spin, value: spin ? value : value / DEGREES }));
}

function connectMotion() {
  $("motion").addEventListener("click", (e) => {
    POSES[e.target.dataset.pose]?.forEach((target, link) => move(link, target));
  });
  for (const form of document.querySelectorAll("form[data-link]")) {
    const link = Number(form.dataset.link);
    form.addEventListener("submit", (e) => {
      e.preventDefault();
      if (form.angle.checkValidity()) move(link, { value: form.angle.valueAsNumber });
    });
    form.speed.max = info.motion_speed;
    form.speed.min = -info.motion_speed;
    form.speed.addEventListener("input", () => {
      move(link, { spin: true, value: form.speed.valueAsNumber });
    });
  }
}

async function start() {
  $("stop").addEventListener("click", () => send("stop"));
  $("action").addEventListener("click", () => {
    const action = nextAction();
    if (action) send(ACTIONS[action][1]);
  });
  $("controller").addEventListener("change", (e) => {
    send("controller", e.target.value);
    e.target.blur();
  });
  $("lab").addEventListener("click", (e) => {
    if (e.target.dataset.act) send("simulate", e.target.dataset.act);
  });
  // Space always stops, wherever the focus is, and must not press the focused button as well.
  for (const type of ["keydown", "keyup"]) {
    window.addEventListener(type, (e) => {
      if (e.code !== "Space") return;
      e.preventDefault();
      if (type === "keydown" && !e.repeat) send("stop");
    }, { capture: true });
  }

  while (!info) {
    try {
      info = await (await fetch("/api/info")).json();
    } catch {
      await new Promise((resolve) => setTimeout(resolve, 1000));
    }
  }
  $("rig").textContent = info.real ? "Real motors" : "Simulation";
  $("rig").dataset.real = info.real;
  $("lab").hidden = info.real;
  for (const name of info.controllers) $("controller").add(new Option(CONTROLLERS[name] ?? name, name));
  drawScale();
  connectMotion();
  const both = (suffix) => [
    { key: `upper${suffix}`, color: "--upper", name: "upper " },
    { key: `lower${suffix}`, color: "--lower", name: "lower " },
  ];
  const targets = both("_target").map((line) => ({ ...line, dashed: true }));
  charts = [
    new Chart("chart-angle", [...targets, ...both("")], ANGLE_SCALE, null,
      (angles) => angles.map(fromHanging)),
    new Chart("chart-speed", both("_speed"), 1.25 * info.link_speed, info.link_speed),
    new Chart("chart-torque", both("_torque"), 1.25 * info.torque_limit, info.torque_limit),
  ];

  const stream = new EventSource("/api/stream");
  stream.onmessage = (event) => receive(JSON.parse(event.data));
  setInterval(() => {
    if (!document.hidden) send("alive");
  }, ALIVE_EVERY_MS);
}

requestAnimationFrame(frame);
start();
