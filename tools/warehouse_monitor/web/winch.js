"use strict";
(() => {
  const el = name => document.getElementById("winch-" + name);
  const token = () => crypto.randomUUID().replaceAll("-", "");
  const tell = text => { el("msg").textContent = text; };
  const send = el("send");
  let status, press, hold = false, timer, seq = 0, busy = false, activeSession;
  async function post(action, id, session, duty = 0) {
    const reply = await fetch("/api/winch/" + action, {
      method:"POST", headers:{"Content-Type":"application/json"}, keepalive: action === "zero",
      body:JSON.stringify({id, session, seq:++seq, duty})
    });
    const data = await reply.json();
    if (!reply.ok || !data.accepted) throw Error(data.error || "未确认");
  }
  function release() {
    const id = press;
    hold = false;
    press = null;
    clearTimeout(timer);
    send.disabled = true;
    if (id) post("zero",id,activeSession).catch(e => tell(e.message));
  }
  async function mode(action) {
    if (busy || !status?.manualAllowed) return;
    if (action === "auto" && !confirm("确认恢复板端自动收线？")) return;
    if (press) release();
    busy = true;
    const id = token();
    activeSession = status.session;
    if (action === "off") press = id;
    try {
      await post(action,id,activeSession);
      tell("已请求 " + action.toUpperCase() + "，请核对板端反馈");
    } catch(e) { release(); tell(e.message); }
    finally { busy = false; }
  }
  async function repeat(id) {
    if (!hold || id !== press) return;
    try {
      if (!el("input").checkValidity()) throw Error("DUTY 需为 0～500 的整数");
      await post("hold",id,activeSession,el("input").valueAsNumber);
      if (hold && press === id) timer = setTimeout(() => repeat(id), 120);
    } catch(e) { if (id === press) { release(); tell(e.message); } }
  }
  send.onpointerdown = e => {
    if (!e.isPrimary || e.button || !press || hold || send.disabled) return;
    send.setPointerCapture(e.pointerId);
    hold = true;
    repeat(press);
  };
  for (const name of ["pointerup","pointercancel","lostpointercapture"]) send.addEventListener(name,release);
  for (const name of ["blur","pagehide"]) addEventListener(name,release);
  document.addEventListener("visibilitychange", () => { if (document.hidden) release(); });
  el("take").onclick = () => mode("off");
  el("restore").onclick = () => mode("auto");
  el("zero").onclick = () => press ? release() : mode("off");
  el("form").onsubmit = e => e.preventDefault();
  for (const name of ["input","slider"]) el(name).oninput = () => {
    const value = el(name).value;
    el(name === "input" ? "slider" : "input").value = value;
    el("request").textContent = value;
  };
  el("input").oninput();
  window.consoleWinch = {start(){}, release, telemetry(value, stack) {
    status = stack;
    const v = stack?.online && value?.mode ? value : null;
    const can = !!(v && stack?.manualAllowed && !stack.active);
    if (press && (!can || activeSession !== stack?.session)) release();
    const title = v ? (v.enabled ? "AUTO · " : "") + v.mode : "无反馈";
    el("badge").textContent = document.querySelector("#c-winch span").textContent = title;
    el("owner").textContent = can ? "板端 · 地面空闲" : "只读监看";
    el("last-duty").textContent = v?.lastSentDuty === -1 ? "写出失败" : v?.lastSentDuty ?? "—";
    el("last-time").textContent = Number.isFinite(v?.distanceM) ? v.distanceM.toFixed(3)+" m" : "—";
    for (const k of ["take","zero","restore","slider","input"]) el(k).disabled = !can;
    send.disabled = !can || !press || (!hold && (v.mode !== "OFF" || v.lastSentDuty !== 0));
  }};
})();
