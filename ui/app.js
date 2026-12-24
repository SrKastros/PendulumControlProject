// Operator screen. It shows what pendulum_rig reports and sends requests; it never computes a
// torque. Closing or hiding it stops the motor, because the program then misses its sign of life.

const SECONDS_SHOWN = 10;
const STALE_AFTER_MS = 600;
const ALIVE_EVERY_MS = 300;
const ANGLE_SCALE = 200;
const DEGREES = 180 / Math.PI;

const CONTROLLERS = {
  pid: "PID",
  mpc: "Model predictive (MPC)",
  neural: "Neural network",
};

const FAULTS = {
  EstopOpen: "The stop button is pressed or its wire is broken. Release it.",
  HeartbeatLost: "The motor drive is silent. Check its power and the CAN cable.",
  MotorAngleLost: "No motor angle arrives. Check the CAN cable and the drive settings.",
  DriveError: "The motor drive reports an error. Clear the fault once the cause is gone.",
  DriveNotArmed: "The motor drive switched itself off.",
  ElbowEncoderLost: "The elbow encoder does not answer. Check its cable and the plug in the shoulder drum.",
  Magnet: "The elbow magnet is too weak, too close or missing.",
  EncoderDrift: "The lower link reads off vertical while it balances, so an encoder magnet has " +
    "probably moved. Check the paint lines and measure both zeros again.",
  ElbowSpeedLimit: "The lower link turned too fast.",
  SpeedLimit: "The upper link turned too fast.",
  BusVoltage: "The supply voltage is out of range.",
  LoopOverrun: "The control loop was late. Close other programs on this computer.",
  BadCommand: "The controller returned an invalid torque.",
  ArmTimeout: "The motor drive did not start in time.",
  EncoderFrozen: "An encoder is stuck on one value. Check the magnet and the cable.",
  OperatorStop: "You stopped the motor.",
  OperatorLost: "This screen was closed or hidden, so the motor stopped.",
  RestCheckMissing: "Let both links hang down, still, for one second. This checks the encoder " +
    "zeros. If they already hang still, a zero has moved. Find out why before you go on.",
  TurnsUnknown: "Look at the cable at the shoulder. Turn the upper link by hand until the cable is " +
    "unwound and both links hang straight, then confirm.",
  ForeignSender: "Another program is sending commands to the drive. Close it.",
};

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

let info = null;
let status = null;
let lastMessage = -Infinity;
const history = { t: [], upper: [], lower: [], upper_speed: [], lower_speed: [], torque: [] };

/** What to do about links outside their allowed range. */
function angleLimitText() {
  const turned = Math.abs(history.upper.at(-1) ?? 0);
  if (turned > info.shoulder_travel) {
    const way = history.upper.at(-1) > 0 ? "clockwise" : "counter-clockwise";
    return `The upper link has wound up its cable. Turn it back ${way} by hand until it hangs.`;
  }
  return info.balance_window > 0
    ? "The links are outside the allowed range. Lift both upright by hand."
    : "The upper link left its allowed range.";
}

/** Angle error from upright, in degrees between -180 and 180. */
function fromUpright(angle) {
  const turn = 2 * Math.PI;
  const error = angle - Math.PI;
  return (error - turn * Math.round(error / turn)) * DEGREES;
}

/** Angles from upright for a line. A link that sways around hanging stays on one side. */
function angleLine(angles) {
  let previous = 0;
  return angles.map((angle) => {
    const value = fromUpright(angle);
    const other = value - 360 * Math.sign(value);
    previous = Math.abs(other - previous) < Math.abs(value - previous) && Math.abs(other) < ANGLE_SCALE
      ? other : value;
    return previous;
  });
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

function arc(radius, from, to) {
  const steps = Math.max(2, Math.ceil(Math.abs(to - from) / 0.1));
  const points = [];
  for (let i = 0; i <= steps; i++) {
    points.push(point(radius, from + ((to - from) * i) / steps).map((v) => v.toFixed(2)).join(" "));
  }
  return points.join(" L");
}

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
      label.textContent = degrees === 0 ? "180°" : `${Math.round(fromUpright(angle))}°`;
      $("ticks").append(label);
    }
  }
  if (info.balance_window > 0) {
    const [from, to] = [Math.PI - info.balance_window, Math.PI + info.balance_window];
    $("window").setAttribute("d", `M0 0 L${arc(135, from, to)} Z`);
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

  const torque = history.torque.at(-1) / info.torque_limit;
  const visible = Math.abs(torque) > 0.02;
  $("torque-arc").setAttribute("d", visible ? `M${arc(28, angle, angle + 2 * torque)}` : "");
  if (visible) {
    const end = angle + 2 * torque;
    const tip = point(28, end + 0.35 * Math.sign(torque));
    $("torque-head").setAttribute(
      "d", `M${point(21, end).join(" ")} L${point(35, end).join(" ")} L${tip.join(" ")} Z`);
  } else {
    $("torque-head").setAttribute("d", "");
  }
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
    this.lines.forEach(({ color }, line) => {
      g.strokeStyle = css(color);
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
      const read = this.lines.map(({ name }, i) => `${name}${values[i][nearest].toFixed(2)}`);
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
  start: ["Start motor", "arm"],
  clear: ["Clear fault", "reset"],
  cable: ["Cable is unwound", "cable"],
  lower: ["Lower the links", "lower"],
};

/** True if both links point down within 20 degrees, whatever the number of turns. */
function bothHang() {
  return ["upper", "lower"].every((key) => Math.cos(history[key].at(-1)) > Math.cos(20 / DEGREES));
}

/** Faults to explain. Without a turn count, the angle and the rest check mean nothing yet. */
function shownFaults() {
  const faults = status?.faults ?? [];
  return faults.includes("TurnsUnknown")
    ? faults.filter((name) => name !== "AngleLimit" && name !== "RestCheckMissing") : faults;
}

/** What the main button does in the current state, or null if there is nothing to do. */
function nextAction() {
  if (!status) return null;
  if (status.mode === "fault") return "clear";
  if (status.mode === "active") return status.lowering || info.balance_window > 0 ? null : "lower";
  if (status.mode !== "disarmed") return null;
  if (status.faults.length === 0) return "start";
  return status.faults.includes("DriveError") || status.faults.includes("ForeignSender")
    ? "clear" : status.faults.includes("TurnsUnknown") && bothHang() ? "cable" : null;
}

function describe() {
  if (!status) return ["No connection", "The motor stops by itself when this program ends."];
  switch (status.mode) {
    case "disarmed":
      if (status.faults.length > 0) return ["Not ready", "Before the motor can start:"];
      return ["Ready", info.real
        ? "Clear the full circle of both links and keep the stop button within reach."
        : "The motor is off and both links swing freely."];
    case "arming":
      return ["Starting", "Waiting for the motor drive."];
    case "active": {
      if (status.lowering) return ["Lowering", "The motor stops once both links hang still."];
      const farthest = Math.max(...["upper", "lower"].map((key) =>
        Math.abs(fromUpright(history[key].at(-1)))));
      return farthest < 10
        ? ["Balancing", "The controller holds both links upright."]
        : ["Swinging up", "After a fall it lets the links settle, then tries again."];
    }
    case "recovering":
      return ["Clearing", "Waiting for the motor drive."];
    default:
      return ["Stopped", "The motor is off. Fix the cause, then clear the fault:"];
  }
}

function setText(element, text) {
  if (element.textContent !== text) element.textContent = text;
}

function showState() {
  const [title, advice] = describe();
  $("status").dataset.mode = status ? status.mode : "offline";
  setText($("state"), title);
  setText($("advice"), advice);
  const reasons = shownFaults().map((name) =>
    name === "AngleLimit" ? angleLimitText() : FAULTS[name] ?? name);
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
  $("controller").disabled = !status || running;
  if (status && document.activeElement !== $("controller")) {
    $("controller").value = info.controllers[status.controller];
  }
}

function showReadings() {
  setText($("upper-angle"), `${fromUpright(history.upper.at(-1)).toFixed(1)}°`);
  setText($("lower-angle"), `${fromUpright(history.lower.at(-1)).toFixed(1)}°`);
  setText($("torque"), `${history.torque.at(-1).toFixed(2)} N m`);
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
  $("rig").textContent = info.real ? "Real motor" : "Simulation";
  $("rig").dataset.real = info.real;
  $("lab").hidden = info.real;
  for (const name of info.controllers) $("controller").add(new Option(CONTROLLERS[name] ?? name, name));
  drawScale();
  const both = (suffix) => [
    { key: `upper${suffix}`, color: "--upper", name: "upper " },
    { key: `lower${suffix}`, color: "--lower", name: "lower " },
  ];
  charts = [
    new Chart("chart-angle", both(""), ANGLE_SCALE, null, angleLine),
    new Chart("chart-speed", both("_speed"), 2 * info.shoulder_speed, info.shoulder_speed),
    new Chart("chart-torque", [{ key: "torque", color: "--ink", name: "" }],
      1.5 * info.torque_limit, info.torque_limit),
  ];

  const stream = new EventSource("/api/stream");
  stream.onmessage = (event) => receive(JSON.parse(event.data));
  setInterval(() => {
    if (!document.hidden) send("alive");
  }, ALIVE_EVERY_MS);
}

requestAnimationFrame(frame);
start();
