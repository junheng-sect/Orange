'use strict';

(() => {
  const el = id => document.getElementById('winch-' + id);
  const panel = el('panel');
  const http = ['http:', 'https:'].includes(location.protocol);
  const integrated = !!document.getElementById('winch-drawer');
  const page = integrated ? '空地控制台' : '小车控制台';
  let started = false, automatic = false, boardDuty;
  const presets = [[0,'零力矩'],[10,'放线'],[100,'默认'],[220,'收线'],[300,'强收']];
  const slider = el('slider'), input = el('input'), send = el('send');
  let state = {}, session = '', held = null, seq = 0, change = false, feedback = '';
  let serial = 0, painted = 0, timer, hb;
  const duty = () => /^\d+$/.test(input.value) && input.valueAsNumber <= 500 ? input.valueAsNumber : null;

  function render() {
    const manual = state.control === 'manual';
    const mine = manual && Boolean(session);
    el('owner').textContent = state.remote_manual ? '手动 · 其他电脑已接管' : ({board:'板端 · 本机未接管', unknown:'接管未确认',
      manual:state.owner_page ? '手动 · ' + state.owner_page : '手动 · 等待页面接管'})[state.control] || '待核对';
    el('request').textContent = manual ? String(state.requested_duty ?? 0) : '—';
    el('last-duty').textContent = state.last_sent_duty ?? '—';
    el('last-time').textContent = state.last_send_time ? new Date(state.last_send_time * 1000).toLocaleTimeString() : '—';
    el('rtt').textContent = state.rtt_ms ?? '—';
    el('endpoint').textContent = state.configured ? state.host + ':' + state.port : '—';
    const badge = !http ? '未启用' : state.online === true ? '在线' : state.online === false ? '离线' : '待探测';
    el('badge').textContent = badge;
    const chip = document.getElementById('c-winch');
    el('badge').dataset.level = chip.dataset.level = state.online ? 'ok' : state.online === false ? 'bad' : 'muted';
    chip.lastElementChild.textContent = badge + (state.online && state.rtt_ms != null ? ' · ' + state.rtt_ms + ' ms' : '');
    if (integrated) {
      const mode = state.remote_manual ? '其他端手动' : state.control === 'unknown' ? '待核对' :
        manual ? (mine ? '本页手动' : '本机手动') : automatic ? '自动' : badge;
      const last = manual ? state.last_sent_duty : automatic && !state.remote_manual ? boardDuty : null;
      const pending = state.zero_pending ? ' · 回零未确认' : state.online === false && mode !== badge ? ' · 离线' : '';
      chip.lastElementChild.textContent = mode + (last == null ? '' : ' · ' + last) + pending;
      chip.title = '最近写出 DUTY，无设备执行回执';
      if (state.zero_pending) chip.dataset.level = 'bad';
    }
    el('take').hidden = mine;
    el('restore').hidden = !mine;
    el('take').disabled = !http || !state.configured || change || Boolean(state.remote_manual || (state.owner_page && manual));
    el('restore').disabled = !mine || change || Boolean(held);
    const locked = !mine || change || state.zero_pending;
    slider.disabled = input.disabled = locked || Boolean(held);
    send.disabled = locked || duty() === null;
    el('zero').disabled = !mine || change;
    el('probe').disabled = !http || change;
    for (const b of el('presets').children) {
      b.disabled = slider.disabled;
      b.setAttribute('aria-pressed', String(Number(b.dataset.duty) === duty()));
    }
    el('msg').textContent = !http ? '请通过 car-web 或 serve.sh 打开控制台。' :
      [state.zero_pending ? '回零未确认，正在重试' : '', feedback || state.control_error || state.error].filter(Boolean).join(' · ');
  }

  async function request(action, body, options = {}) {
    const stamp = ++serial;
    const response = await fetch('/api/winch/' + action, body === null ? {cache:'no-store'} :
      {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body), ...options});
    const data = await response.json();
    if (stamp >= painted && typeof data.configured === 'boolean') {
      state = data;
      painted = stamp;
    }
    if (!response.ok) throw Error(data.control_error || data.error || '绞盘请求失败');
    return data;
  }

  async function poll(force=false) {
    clearTimeout(timer);
    if (!started || !http || document.hidden) return;
    try {
      if (session && !force) {
        const current = session;
        const data = await request('presence', {session:current});
        if (session === current && data.control !== 'manual') session = '';
      } else await request('status' + (force ? '?probe=1' : '?owner=1'), null);
    } catch (e) {
      feedback = e.message;
      if (session && (!state.owner_page || state.control !== 'manual' || e.message.includes('没有手动控制权'))) session = '';
    } finally {
      render();
      clearTimeout(timer);
      if (!document.hidden) timer = setTimeout(() => poll(), 2000);
    }
  }

  function stopHold(leaving=false) {
    const was = held;
    held = null;
    clearInterval(hb);
    if (!session || (!was && !leaving)) return;
    const body = {session, seq:++seq};
    if (leaving) session = '';
    render();
    request(leaving ? 'leave' : 'release', body, {keepalive:true})
      .catch(e => { feedback = e.message; }).finally(render);
  }

  async function begin() {
    if (send.disabled || held || !session) return;
    if (duty() === 0) { held = {}; stopHold(); return; }
    const press = held = {value:duty()};
    const current = session;
    feedback = '';
    render();
    try {
      const reply = await request('press', {session:current, seq:++seq});
      if (held !== press || session !== current) return;
      const packet = () => ({session:current, seq:++seq, press:reply.press});
      await request('duty', {...packet(), duty:press.value});
      if (held !== press || session !== current) return;
      let pending = false;
      hb = setInterval(async () => {
        if (pending || held !== press) return;
        try {
          pending = true;
          await request('renew', packet());
        } catch (e) {
          if (held === press) { feedback = e.message; stopHold(); }
        } finally { pending = false; render(); }
      }, 200);
    } catch (e) {
      if (held === press) { feedback = e.message; stopHold(); }
    } finally { render(); }
  }

  for (const [val, desc] of presets) {
    const b = document.createElement('button'), label = document.createElement('small');
    b.type = 'button'; b.dataset.duty = val; label.textContent = desc; b.append(val, label);
    b.onclick = () => { slider.value = input.value = String(val); render(); };
    el('presets').append(b);
  }
  el('take').onclick = async () => {
    change = true; feedback = '正在确认板端让权'; render();
    try {
      const reply = await request('take', {page});
      session = reply.session; seq = 0; feedback = '';
      if (document.hidden) stopHold(true);
    } catch (e) { feedback = e.message; }
    finally { change = false; render(); }
  };
  el('restore').onclick = async () => {
    change = true; feedback = '正在回零并归还板端控制权'; render();
    try {
      await request('restore', {session, seq:++seq});
      session = ''; feedback = '控制权已归还板端';
    } catch (e) {
      feedback = e.message;
      if (state.control !== 'manual') session = '';
    } finally { change = false; render(); }
  };
  el('zero').onclick = () => {
    if (!held) held = {};
    stopHold();
  };
  el('form').onsubmit = e => e.preventDefault();
  slider.oninput = () => { input.value = slider.value; render(); };
  input.oninput = () => { if (duty() !== null) slider.value = input.value; render(); };
  send.onpointerdown = e => {
    if (e.button !== 0 || !e.isPrimary || held) return;
    e.preventDefault(); send.setPointerCapture(e.pointerId); void begin();
  };
  for (const evt of ['pointerup','pointercancel','lostpointercapture']) send.addEventListener(evt, () => stopHold());
  send.onkeydown = e => {
    if ([' ', 'Enter'].includes(e.key)) { e.preventDefault(); if (!e.repeat) void begin(); }
  };
  send.onkeyup = e => { if ([' ', 'Enter'].includes(e.key)) { e.preventDefault(); stopHold(); } };
  send.onblur = () => stopHold();
  window.addEventListener('blur', () => stopHold());
  window.addEventListener('pagehide', () => stopHold(true));
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) { clearTimeout(timer); stopHold(true); }
    else void poll();
  });
  el('probe').onclick = () => { feedback = ''; void poll(true); };
  render();
  function start() {
    if (started || !http || !panel) return;
    started = true;
    void poll();
  }
  if (integrated) {
    window.consoleWinch = {
      start, release: () => stopHold(),
      telemetry(enabled, duty) {
        if (automatic === enabled && boardDuty === duty) return;
        automatic = enabled;
        boardDuty = duty;
        render();
      },
    };
  } else start();
})();
