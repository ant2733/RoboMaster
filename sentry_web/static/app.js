"use strict";
const $ = selector => document.querySelector(selector);
const axes = {yaw_offset: "Yaw", pitch_offset: "Pitch"};
const keys = Object.keys(axes);
const controls = {};
let state, step = "0.1", fireVal = null, dirty = false, conflict = false, pending = false;
let online = true, timer, toastTimer, jobId, loading, presetKey, modalAction;
const running = () => pending || state?.job?.status === "running";
const hasFire = () => state?.disk?.auto_fire === "true" || state?.disk?.auto_fire === "false";
const fireLabel = v => v === "true" ? "开启" : v === "false" ? "关闭" : "—";
const axisValues = () => Object.fromEntries(keys.map(k => [k, controls[k].input.value.trim()]));
const values = () => hasFire() && fireVal !== null ? {...axisValues(), auto_fire: fireVal} : axisValues();
const jobKey = "sentry.currentJob";
try { jobId = sessionStorage.getItem(jobKey); } catch {}
function rememberJob(id) {
  jobId = id;
  try { if (id) sessionStorage.setItem(jobKey, id); else sessionStorage.removeItem(jobKey); } catch {}
}

function toast(text) {
  const el = $("#toast");
  el.textContent = text;
  el.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.hidden = true, 3500);
}

// Fixed-point integers avoid drifting when stepping through zero.
function valid(v) {
  return v.length <= 40 && /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(v);
}
const unit = 10n ** 40n;
function scaled(v) {
  const [whole, fraction = ""] = v.replace(/^[+-]/, "").split(".");
  const n = BigInt(whole || 0) * unit + BigInt(fraction.padEnd(40, "0"));
  return v[0] === "-" ? -n : n;
}
function display(n) {
  const abs = n < 0n ? -n : n;
  const fraction = String(abs % unit).padStart(40, "0").replace(/0+$/, "");
  return (n < 0n ? "-" : "") + String(abs / unit) + (fraction ? "." + fraction : "");
}
function same(a, b) {
  return valid(a) && valid(b) && scaled(a) === scaled(b);
}
function check(k, v) {
  if (!valid(v)) return "请输入十进制角度";
  const [low, high] = state.limits[k];
  if (scaled(v) < scaled(low) || scaled(v) > scaled(high)) return "范围为 " + low + "° 至 " + high + "°";
  return "";
}

async function api(path, data) {
  const opts = {cache: "no-store", credentials: "omit"};
  if (data) {
    opts.method = "POST";
    opts.headers = {"Content-Type": "application/json"};
    opts.body = JSON.stringify(data);
  }
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 8000);
  try {
    const response = await fetch("/api/" + path, {...opts, signal: controller.signal});
    const result = await response.json();
    if (!response.ok) {
      throw Object.assign(new Error(result.error), {status: response.status});
    }
    return result;
  } catch (error) {
    if (error.status) throw error;
    throw new Error("连接中断，请检查局域网和面板。");
  } finally {
    clearTimeout(timeout);
  }
}

function buildAxes() {
  for (const k of keys) {
    const title = k === "yaw_offset" ? "水平偏移" : "俯仰偏移";
    const el = $("#axisTemplate").content.firstElementChild.cloneNode(true);
    el.classList.add(axes[k].toLowerCase());
    const label = el.querySelector("label"), input = el.querySelector("input");
    label.textContent = title;
    label.htmlFor = input.id = k;
    el.querySelector("small").textContent = axes[k];
    for (let i = 0; i < 41; i++) el.querySelector(".ticks").append(document.createElement("i"));
    for (let i = 0; i < 5; i++) el.querySelector(".labels").append(document.createElement("span"));
    controls[k] = {el, input};
    $("#axes").append(el);
    input.addEventListener("input", () => {
      input.value = input.value.replace(/[−－]/g, "-").replace(/[，,。]/g, ".");
      edit();
    });
    for (const btn of el.querySelectorAll("button")) {
      const op = btn.dataset.op;
      btn.setAttribute("aria-label", title + {minus: "减小", plus: "增大", sign: "切换正负号"}[op]);
      btn.onclick = () => {
        const v = input.value.trim();
        if (op === "sign") {
          input.value = v.startsWith("-") ? v.slice(1) : "-" + v.replace(/^\+/, "");
        } else if (valid(v)) {
          input.value = display(scaled(v) + (op === "plus" ? 1n : -1n) * scaled(step));
        } else return input.focus();
        edit();
      };
    }
  }
}

function fill(data, includeFire = true) {
  for (const k of keys) controls[k].input.value = data?.[k] || "";
  if (includeFire) {
    fireVal = data?.auto_fire === "true" || data?.auto_fire === "false" ? data.auto_fire : null;
  }
}
function edit() {
  const v = axisValues();
  const fireChanged = hasFire() && fireVal !== null && fireVal !== state.disk.auto_fire;
  dirty = keys.some(k => !state.disk || !same(v[k], state.disk[k])) || fireChanged;
  if (!dirty) conflict = false;
  renderForm();
}
function renderForm() {
  if (!state) return;
  const busy = running(), v = axisValues(), changes = [];
  let invalid = false;
  for (const k of keys) {
    const {el, input} = controls[k], disk = state.disk?.[k], current = v[k];
    const error = check(k, current), changed = disk && !same(current, disk);
    if (error) invalid = true;
    input.disabled = busy;
    input.classList.toggle("long", current.length > 5);
    input.setAttribute("aria-invalid", String(Boolean(error && dirty)));
    el.querySelector(".error").textContent = dirty ? error : "";
    el.querySelector(".current b").textContent = disk ? disk + "°" : "—";
    el.classList.toggle("changed", !!changed);
    for (const btn of el.querySelectorAll("button")) btn.disabled = busy;
    el.querySelectorAll(".labels span").forEach((node, i) => {
      const label = valid(current) ? display(scaled(current) + BigInt((i-2)*10) * scaled(step)) : "";
      node.textContent = label.length <= 7 ? label : "";
    });
    if (changed) changes.push(axes[k] + " " + disk + "° → " + current + "°");
  }
  const fireSec = $("#fireSection");
  fireSec.hidden = !hasFire();
  if (hasFire()) {
    if (fireVal === null) fireVal = state.disk.auto_fire;
    const diskFire = state.disk.auto_fire;
    const fireChanged = fireVal !== diskFire;
    fireSec.classList.toggle("changed", fireChanged);
    fireSec.classList.toggle("armed", fireVal === "true");
    $("#fireDisk").textContent = fireLabel(diskFire);
    $("#fireDisk").dataset.state = diskFire;
    for (const btn of fireSec.querySelectorAll("[data-fire]")) {
      btn.disabled = busy;
      btn.setAttribute("aria-pressed", String(btn.dataset.fire === fireVal));
    }
    if (fireChanged) changes.push("自动开火 " + fireLabel(diskFire) + " → " + fireLabel(fireVal));
  }
  $("#reset").disabled = busy || (!dirty && !conflict);
  $("#create").disabled = busy || invalid || !online;
  $("#save").disabled = busy || !online || !state.disk || !!state.reason || invalid || !changes.length;
  $("#save span").textContent = busy ? (state.job?.status === "running" ? state.job.stage : "提交中…") :
    conflict ? "核对变更" : "保存并重启";
  const summary = $("#summary");
  summary.classList.toggle("edited", !!changes.length && !invalid);
  summary.textContent = !online ? "连接已断开，等待重新连接" : busy ? "正在切换，请等待操作完成" :
    invalid && dirty ? "请检查两轴输入" : conflict ? "配置或进程已变化，请核对最新磁盘值" :
    changes.length ? changes.join("　") + (state.reason ? " · 暂无法重启" : "") :
    state.reason ? "暂无法重启，请检查程序状态" : "当前配置与磁盘一致";
  for (const btn of document.querySelectorAll("#presets button")) {
    btn.disabled = busy || (btn.dataset.op === "update" && invalid) ||
      (!online && btn.dataset.op !== "load");
  }
}

function drawPresets() {
  const key = JSON.stringify([state.presets, state.disk]);
  if (presetKey === key) return;
  presetKey = key;
  const list = $("#presets");
  list.replaceChildren();
  $("#empty").hidden = !!state.presets.length;
  $("#count").textContent = state.presets.length;
  for (const p of state.presets) {
    const row = $("#presetTemplate").content.firstElementChild.cloneNode(true);
    row.querySelector("strong").textContent = p.name;
    row.querySelector(".presetHead span").hidden = !state.disk || !keys.every(k => same(p[k], state.disk[k]));
    row.querySelectorAll("b").forEach((b, i) => b.textContent = p[keys[i]] + "°");
    row.querySelector('[data-op="load"]').onclick = () => {
      fill(p, false);
      edit();
      toast("已载入「" + p.name + "」，尚未写入配置");
      window.scrollTo({top: 0});
    };
    for (const op of ["update", "delete"]) {
      row.querySelector('[data-op="' + op + '"]').onclick = () => presetDialog(op, p);
    }
    list.append(row);
  }
}

function showDialog(title, message, action, nameField = false, danger = false) {
  modalAction = action;
  $("#dialogTitle").textContent = title;
  $("#question").textContent = message;
  $("#dialogError").textContent = "";
  $("#name").hidden = !nameField;
  $("#name").required = nameField;
  $("#name").value = "";
  $("#confirm").classList.toggle("danger", danger);
  $("#confirm").textContent = danger ? "删除" : "确认";
  $("#dialog").showModal();
  (nameField ? $("#name") : $("#cancel")).focus();
}
function presetDialog(op, p) {
  const data = op === "delete" ? {} : axisValues();
  const title = {create: "存为预设", update: "覆盖预设", delete: "删除预设"}[op];
  const question = (p ? "「" + p.name + "」\n" : "") +
    (op === "delete" ? "删除后无法恢复，磁盘配置不受影响。" :
      "Yaw " + data.yaw_offset + "°　 Pitch " + data.pitch_offset + "°");
  showDialog(title, question, async () => {
    const ref = p ? {name: p.name, version: p.version} : {name: $("#name").value.trim()};
    await api("presets/" + op, {...ref, ...data});
    toast(op === "delete" ? "预设已删除" : "预设已保存");
    await refresh(true);
  }, op === "create", op === "delete");
}
$("#cancel").onclick = () => $("#dialog").close();
$("#dialogForm").onsubmit = async e => {
  e.preventDefault();
  $("#confirm").disabled = true;
  try {
    await modalAction();
    $("#dialog").close();
  } catch (err) {
    $("#dialogError").textContent = err.message;
    if (err.status === 409) refresh(true);
  } finally {
    $("#confirm").disabled = false;
  }
};

function showStatus() {
  const busy = running(), job = state.job, pid = state.instance?.split("-")[0];
  $("#process").textContent = busy ? "切换中" : pid ? "运行中" : "未就绪";
  $("#process").className = "badge" + (busy ? " busy" : pid ? " live" : "");
  $("#pid").textContent = pid ? "PID " + pid : "";
  $("#reason").textContent = busy ? "" : state.reason;
  const result = $("#result");
  result.hidden = !job;
  if (job) {
    result.dataset.status = job.status;
    const date = new Date(job.created * 1000).toLocaleString("zh-CN", {hour12: false});
    result.textContent = date + "\n" + (job.message || job.stage + "…") +
      (job.backup ? "\n备份 " + job.backup : "");
  }
}
function network(ok) {
  online = ok;
  $("#network").textContent = ok ? "局域网" : "连接中断";
  $(".network").classList.toggle("offline", !ok);
}
async function sync() {
  clearTimeout(timer);
  try {
    const next = await api("state");
    if (jobId && next.job?.id !== jobId) {
      try { next.job = await api("jobs/" + jobId); }
      catch (e) { if (e.status !== 404) throw e; rememberJob(null); }
    }
    const mine = jobId && jobId === next.job?.id;
    if (mine && next.job.status !== "running") {
      if (next.job.status !== "error") dirty = conflict = false;
      rememberJob(null);
      toast(next.job.message);
    }
    const editing = keys.includes(document.activeElement?.id);
    const updated = state && (state.revision !== next.revision || state.instance !== next.instance);
    if (dirty && !mine && updated) conflict = true;
    state = next;
    if (!dirty && (!editing || updated)) fill(state.disk);
    network(true);
    $("#loading").hidden = true;
    $("#dashboard").hidden = false;
    $("#path").title = state.path;
    $("#path").textContent = state.path;
    showStatus();
    drawPresets();
    renderForm();
  } catch (err) {
    network(false);
    if (!state) $("#loading").textContent = err.message + " 正在自动重试…";
    renderForm();
  } finally {
    timer = setTimeout(refresh, running() ? 600 : 4000);
  }
}
async function refresh(force = false) {
  if (loading) {
    await loading;
    if (!force) return;
  }
  loading = sync().finally(() => loading = null);
  return loading;
}
async function save() {
  if ($("#save").disabled) return;
  const id = Array.from(crypto.getRandomValues(new Uint8Array(16)), x => x.toString(16).padStart(2, "0")).join("");
  const request = {...values(), id, revision: state.revision, instance: state.instance};
  pending = true;
  renderForm();
  clearTimeout(timer);
  try {
    if (loading) await loading;
    rememberJob(id);
    state.job = await api("save", request);
    showStatus();
  } catch (err) {
    if (err.status) rememberJob(null);
    if (err.status === 409) conflict = true;
    toast(err.message);
  } finally {
    pending = false;
    await refresh(true);
  }
}
$("#refreshBtn").onclick = async () => {
  await refresh(true);
  if (online) toast("已刷新磁盘值与程序状态");
};
$("#save").onclick = () => {
  if (!conflict) return save();
  const revision = state.revision, instance = state.instance, v = values();
  const lines = keys.map(k => axes[k] + " " + state.disk[k] + "° → " + v[k] + "°");
  if (hasFire()) lines.push("自动开火 " + fireLabel(state.disk.auto_fire) + " → " + fireLabel(v.auto_fire));
  showDialog("以当前草稿保存并重启？", lines.join("\n"), async () => {
    if (revision !== state.revision || instance !== state.instance) throw new Error("状态再次变化，请重新核对。");
    await save();
  });
};
$("#create").onclick = () => presetDialog("create");
$("#reset").onclick = () => { fill(state.disk); dirty = conflict = false; renderForm(); };
for (const btn of document.querySelectorAll("[data-step]")) btn.onclick = () => {
  step = btn.dataset.step;
  for (const el of document.querySelectorAll("[data-step]")) el.setAttribute("aria-pressed", String(el === btn));
  renderForm();
};
for (const btn of document.querySelectorAll("[data-fire]")) btn.onclick = () => {
  fireVal = btn.dataset.fire;
  edit();
};
buildAxes();
refresh();
