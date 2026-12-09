"use strict";

const element = (id) => document.getElementById(id);
const plot = { left: 54, right: 14, top: 12, bottom: 34 };
const palette = { blue: "#75c5ff", amber: "#ffc877", grid: "#2a3949", text: "#abbccc" };
const counts = new Intl.NumberFormat();
let episode;
let playbackTimes;
let hasCamera;
let playbackIndex = 0;
let playing = false;
let animation;
let playStart;
let lastPaint;

const seconds = (value) => value.toFixed(2) + " s";
const readable = (value, precision = 3) => value == null ? "—" : value.toFixed(precision);

function latestSampleAt(time, times = playbackTimes) {
  let low = 0;
  let high = times.length;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if (times[middle] <= time) low = middle + 1;
    else high = middle;
  }
  return low - 1;
}

function armSeries() {
  const suffix = "_" + element("signal").value + "_" + element("joint").value;
  return [episode.state["leader" + suffix], episode.state["follower" + suffix]];
}

function extent(series) {
  let lower = Infinity;
  let upper = -Infinity;
  for (const values of series) {
    for (const value of values) {
      if (value == null) continue;
      lower = Math.min(lower, value);
      upper = Math.max(upper, value);
    }
  }
  return [lower, upper];
}

function draw(canvas, series, times, units, limits) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (width <= plot.left + plot.right || height <= plot.top + plot.bottom) return;
  const pixelRatio = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * pixelRatio);
  canvas.height = Math.round(height * pixelRatio);
  const ctx = canvas.getContext("2d");
  ctx.scale(pixelRatio, pixelRatio);
  const graphWidth = width - plot.left - plot.right;
  const graphHeight = height - plot.top - plot.bottom;

  let [lower, upper] = extent(series);
  if (limits) {
    [lower, upper] = limits;
  } else if (!Number.isFinite(lower)) {
    [lower, upper] = [-1, 1];
  } else {
    const padding = Math.max((upper - lower) * 0.08, 0.005);
    lower -= padding;
    upper += padding;
  }
  const x = (time) => plot.left + time / episode.duration * graphWidth;
  const y = (value) => plot.top + (upper - value) / (upper - lower) * graphHeight;
  ctx.font = "11px system-ui";
  ctx.fillStyle = palette.text;
  ctx.strokeStyle = palette.grid;
  ctx.textBaseline = "middle";

  const precision = Math.max(2, Math.min(4, Math.ceil(-Math.log10((upper - lower) / 4))));
  for (let tick = 0; tick <= 4; tick++) {
    const value = lower + (upper - lower) * tick / 4;
    const row = y(value);
    ctx.beginPath();
    ctx.moveTo(plot.left, row);
    ctx.lineTo(width - plot.right, row);
    ctx.stroke();
    ctx.textAlign = "right";
    ctx.fillText(value.toFixed(precision), plot.left - 6, row);
  }
  ctx.textAlign = "center";
  for (let tick = 0; tick <= 4; tick++) {
    const time = episode.duration * tick / 4;
    ctx.fillText(time.toFixed(1), x(time), height - 22);
  }
  ctx.fillText("Time (s)", plot.left + graphWidth / 2, height - 7);
  ctx.save();
  ctx.translate(8, plot.top + graphHeight / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText(units, 0, 0);
  ctx.restore();

  ctx.save();
  ctx.beginPath();
  ctx.rect(plot.left, plot.top, graphWidth, graphHeight);
  ctx.clip();
  series.forEach((values, line) => {
    ctx.beginPath();
    ctx.strokeStyle = line === 0 ? palette.blue : palette.amber;
    ctx.lineWidth = 1.6;
    ctx.setLineDash(line === 0 ? [] : [5, 3]);
    let previous;
    values.forEach((value, index) => {
      if (value == null) {
        previous = undefined;
        return;
      }
      const col = x(times[line][index]);
      if (previous === undefined) ctx.moveTo(col, y(value));
      else {
        if (limits && line === 1) ctx.lineTo(col, y(previous));
        ctx.lineTo(col, y(value));
      }
      previous = value;
    });
    ctx.stroke();
  });
  ctx.restore();
}

function markTime() {
  for (const id of ["arms", "gripper"]) {
    const canvas = element(id);
    const width = canvas.clientWidth - plot.left - plot.right;
    const left = plot.left + playbackTimes[playbackIndex] / episode.duration * width;
    canvas.nextElementSibling.style.left = left + "px";
  }
}

function showReadings() {
  const match = hasCamera ? episode.matches[playbackIndex] : null;
  const stamp = playbackTimes[playbackIndex];
  const leaderRow = latestSampleAt(stamp, episode.armTime.leader);
  const followerRow = hasCamera ? (match?.[0] ?? -1) : latestSampleAt(stamp, episode.armTime.follower);
  if (hasCamera) {
    element("alignment").textContent = match
      ? "Follower state age " + match[1].toFixed(2) + " ms" : "No matched follower sample";
  }
  const [leader, follower] = armSeries();
  const units = element("signal").value === "jp" ? " rad" : " rad/s";
  element("armValues").textContent = "Leader " + readable(leader[leaderRow]) + units +
    "  ·  Follower " + readable(follower[followerRow]) + units;

  const state = episode.state;
  const command = { "-1": "Open", "0": "Idle", "1": "Close" }[state.gripper_command[followerRow]] || "—";
  const position = state.gripper_feedback_valid[followerRow]
    ? readable(state.gripper_position[followerRow], 2)
    : "Unavailable";
  const fault = state.gripper_feedback_valid[followerRow] ? state.gripper_fault[followerRow] : null;
  element("gripperValues").textContent = command + "  ·  Position " + position +
    (fault != null && fault >= 0 ? "  ·  Fault " + fault : "");
}

function showSample(index) {
  playbackIndex = Math.max(0, Math.min(index, playbackTimes.length - 1));
  if (hasCamera) {
    element("imageStatus").textContent = "";
    element("camera").src = "/frame/" + playbackIndex + ".jpg";
  }
  element("timeline").value = playbackIndex;
  element("previous").disabled = playbackIndex === 0;
  element("next").disabled = playbackIndex === playbackTimes.length - 1;
  element("sampleNumber").textContent = (hasCamera ? "Frame " : "Sample ") + counts.format(playbackIndex + 1) +
    " of " + counts.format(playbackTimes.length);
  element("timecode").textContent = seconds(playbackTimes[playbackIndex]) + " / " + seconds(episode.duration);
  markTime();
  showReadings();
}

function pause() {
  playing = false;
  cancelAnimationFrame(animation);
  element("play").textContent = "Play";
}

function tick(now) {
  const target = playStart.time + (now - playStart.wall) / 1000;
  if (target >= playbackTimes[playbackTimes.length - 1]) {
    showSample(playbackTimes.length - 1);
    pause();
    return;
  }
  if (now - lastPaint >= 65) {
    const sample = latestSampleAt(target);
    if (sample !== playbackIndex) showSample(sample);
    lastPaint = now;
  }
  animation = requestAnimationFrame(tick);
}

function chooseSample(index) {
  pause();
  showSample(index);
}

function redraw() {
  const times = episode.armTime;
  draw(element("arms"), armSeries(), [times.leader, times.follower],
    element("signal").value === "jp" ? "rad" : "rad/s");
  const state = episode.state;
  draw(element("gripper"), [
    state.gripper_position.map((value, index) => state.gripper_feedback_valid[index] ? value : null),
    state.gripper_command,
  ], [times.follower, times.follower], "Value", [-1, 1]);
  markTime();
  showReadings();
}

async function start() {
  const response = await fetch("/episode.json");
  if (!response.ok) throw new Error("Could not load episode data");
  episode = await response.json();
  hasCamera = episode.frameTime.length > 0;
  playbackTimes = hasCamera ? episode.frameTime
    : episode.armTime.follower.length ? episode.armTime.follower : episode.armTime.leader;

  let largestMotion = -Infinity;
  const motionArm = episode.armTime.leader.length ? "leader" : "follower";
  for (let joint = 1; joint <= 7; joint++) {
    const [low, high] = extent([episode.state[motionArm + "_jp_" + joint]]);
    if (high - low > largestMotion) {
      largestMotion = high - low;
      element("joint").value = joint;
    }
  }
  element("task").textContent = episode.task;
  element("episodeName").textContent = episode.name;
  element("duration").textContent = seconds(episode.duration);
  element("leaderSamples").textContent = counts.format(episode.armTime.leader.length);
  element("followerSamples").textContent = counts.format(episode.armTime.follower.length);
  if (hasCamera) {
    element("matches").textContent = counts.format(episode.matchedCount) +
      " / " + counts.format(episode.frameTime.length);
    element("skew").textContent = episode.maxSkew == null ? "—" : episode.maxSkew.toFixed(2) + " ms";
  } else {
    element("frameStats").hidden = true;
    element("skewStats").hidden = true;
    element("cameraScreen").hidden = true;
    element("viewer").classList.add("state-only");
    element("previous").setAttribute("aria-label", "Previous state sample");
    element("next").setAttribute("aria-label", "Next state sample");
    element("timeline").setAttribute("aria-label", "State sample");
  }
  element("stats").hidden = false;
  element("viewer").hidden = false;
  element("status").hidden = true;

  const timeline = element("timeline");
  timeline.max = playbackTimes.length - 1;
  timeline.addEventListener("input", () => chooseSample(Number(timeline.value)));
  element("camera").addEventListener("error", () => {
    element("imageStatus").textContent = "Frame image unavailable";
  });
  element("previous").addEventListener("click", () => chooseSample(playbackIndex - 1));
  element("next").addEventListener("click", () => chooseSample(playbackIndex + 1));
  element("play").addEventListener("click", () => {
    if (playing) {
      pause();
      return;
    }
    if (playbackIndex === playbackTimes.length - 1) showSample(0);
    playStart = { wall: performance.now(), time: playbackTimes[playbackIndex] };
    lastPaint = 0;
    playing = true;
    element("play").textContent = "Pause";
    animation = requestAnimationFrame(tick);
  });
  for (const id of ["joint", "signal"]) element(id).addEventListener("change", redraw);
  for (const id of ["arms", "gripper"]) {
    element(id).addEventListener("click", (event) => {
      const canvas = element(id);
      const fraction = (event.clientX - canvas.getBoundingClientRect().left - plot.left) /
        (canvas.clientWidth - plot.left - plot.right);
      const sample = latestSampleAt(fraction * episode.duration);
      if (sample >= 0) chooseSample(sample);
    });
  }
  new ResizeObserver(redraw).observe(element("arms"));
  showSample(0);
  redraw();
}

start().catch((error) => {
  element("viewer").hidden = true;
  element("status").hidden = false;
  element("status").textContent = error.message;
});
