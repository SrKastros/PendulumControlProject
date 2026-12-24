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
  swingup: "Swing-up, then MPC",
};

const FAULTS = {
  EstopOpen: "The stop button is pressed or its wire is broken. Release it.",
  HeartbeatLost: "The motor drive is silent. Check its power and the CAN cable.",
  MotorAngleLost: "No motor angle arrives. Check the CAN cable and the drive settings.",
  DriveError: "The motor drive reports an error. Clear the fault once the cause is gone.",
  DriveNotArmed: "The motor drive switched itself off.",
  ArmEncoderLost: "The encoder on the arm does not answer. Check its cable.",
  Magnet: "The magnet on the arm is too weak, too close or missing.",
  EncodersDisagree: "The two encoders disagree. A magnet or the coupling has slipped.",
  AngleLimit: "The arm is outside its allowed range. Lift it upright by hand.",
  SpeedLimit: "The arm turned too fast.",
  BusVoltage: "The supply voltage is out of range.",
  LoopOverrun: "The control loop was late. Close other programs on this computer.",
  BadCommand: "The controller returned an invalid torque.",
  ArmTimeout: "The motor drive did not start in time.",
  EncoderFrozen: "The motor encoder is stuck on one value. Check the magnet and the cable.",
  OperatorStop: "You pressed stop.",
  OperatorLost: "This screen was closed or hidden, so the motor stopped.",
  RestCheckMissing: "Let the arm hang down, still, for one second. This checks the encoder zero. " +
    "If it already hangs still, the zero has moved. Find out why before you go on.",
  ForeignSender: "Another program is sending commands to the drive. Close it.",
};

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

let info = null;
let status = null;
let lastMessage = -Infinity;
const history = { t: [], angle: [], speed: [], torque: [] };

/** Angle error from upright, in degrees between -180 and 180. */
function fromUpright(angle) {
  const turn = 2 * Math.PI;
  const error = angle - Math.PI;
  return (error - turn * Math.round(error / turn)) * DEGREES;
}

/** Angles from upright for a line. An arm that sways around hanging stays on one side. */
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
  if (info.angle_max - info.angle_min < 2 * Math.PI) {
    $("window").setAttribute("d", `M0 0 L${arc(135, info.angle_min, info.angle_max)} Z`);
  }
}

function drawDial() {
  const angle = history.angle.at(-1);
  $("arm").setAttribute("transform", `rotate(${-angle * DEGREES})`);

  const recent = history.angle.slice(-25);
  $("trail").setAttribute("d", `M${recent.map((a) => point(110, a).join(" ")).join(" L")}`);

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

/** One measure over the last seconds. Limits are dashed; the pointer reads off a value. */
class Chart {
  constructor(id, key, color, range, limit, convert = (values) => values) {
    Object.assign(this, { key, color, range, limit, convert, pointer: null });
    this.canvas = $(id);
    this.canvas.addEventListener("pointermove", (e) => (this.pointer = e.offsetX));
    this.canvas.addEventListener("pointerleave", () => (this.pointer = null));
  }

  draw() {
    const { canvas } = this;
    this.values = this.convert(history[this.key]);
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

    g.strokeStyle = css(this.color);
    g.lineWidth = 2;
    g.lineJoin = "round";
    g.beginPath();
    let previous = null;
    history.t.forEach((t, i) => {
      const value = this.values[i];
      // Going past the edge of the scale is not a jump of the arm, so the line is broken there.
      const jump = previous !== null && Math.abs(value - previous) > this.range;
      if (previous === null || jump) g.moveTo(x(t), y(value));
      else g.lineTo(x(t), y(value));
      previous = value;
    });
    g.stroke();

    if (this.pointer !== null && history.t.length > 0) {
      const time = end - ((right - this.pointer) / (right - left)) * SECONDS_SHOWN;
      let nearest = history.t.findIndex((t) => t >= time);
      if (nearest < 0) nearest = history.t.length - 1;
      const at = x(history.t[nearest]);
      const value = this.values[nearest];
      g.strokeStyle = css("--quiet");
      g.lineWidth = 1;
      g.beginPath();
      g.moveTo(at, top);
      g.lineTo(at, bottom);
      g.stroke();
      const text = `${value.toFixed(2)}, ${(end - history.t[nearest]).toFixed(1)} s ago`;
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

const ACTIONS = { start: "Start motor", clear: "Clear fault" };

/** What the main button does in the current state, or null if there is nothing to do. */
function nextAction() {
  if (!status) return null;
  if (status.mode === "fault") return "clear";
  if (status.mode !== "disarmed") return null;
  if (status.faults.length === 0) return "start";
  return status.faults.includes("DriveError") || status.faults.includes("ForeignSender")
    ? "clear" : null;
}

function describe() {
  if (!status) return ["No connection", "The motor stops by itself when this program ends."];
  switch (status.mode) {
    case "disarmed":
      if (status.faults.length > 0) return ["Not ready", "Before the motor can start:"];
      return ["Ready", info.real
        ? "Clear the arm's full circle and keep the stop button within reach."
        : "The motor is off and the arm swings freely."];
    case "arming":
      return ["Starting", "Waiting for the motor drive."];
    case "active": {
      const upright = Math.abs(fromUpright(history.angle.at(-1))) < 3;
      return upright
        ? ["Balancing", "The controller holds the arm upright."]
        : ["Moving", "The controller brings the arm upright."];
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
  const reasons = (status?.faults ?? []).map((name) => FAULTS[name] ?? name);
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
  setText($("action"), ACTIONS[action ?? "start"]);
  const running = ["active", "arming", "recovering"].includes(status?.mode);
  $("controller").disabled = !status || running;
  if (status && document.activeElement !== $("controller")) {
    $("controller").value = info.controllers[status.controller];
  }
}

function showReadings() {
  setText($("angle"), `${fromUpright(history.angle.at(-1)).toFixed(1)}°`);
  setText($("speed"), `${history.speed.at(-1).toFixed(1)} rad/s`);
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
    if (action) send(action === "clear" ? "reset" : "arm");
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
  charts = [
    new Chart("chart-angle", "angle", "--arm", ANGLE_SCALE, null, angleLine),
    new Chart("chart-speed", "speed", "--arm", 1.25 * info.speed_limit, info.speed_limit),
    new Chart("chart-torque", "torque", "--drive", 1.5 * info.torque_limit, info.torque_limit),
  ];

  const stream = new EventSource("/api/stream");
  stream.onmessage = (event) => receive(JSON.parse(event.data));
  setInterval(() => {
    if (!document.hidden) send("alive");
  }, ALIVE_EVERY_MS);
}

requestAnimationFrame(frame);
start();
