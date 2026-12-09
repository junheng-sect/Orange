'use strict';

(() => {
  const el = id => document.getElementById('winch-' + id);
  const panel = el('panel');
  const http = ['http:', 'https:'].includes(location.protocol);
  const page = location.pathname === '/tether' ? '系留联合页' : '小车控制台';
  const presets = [[0,'零力矩'],[10,'放线'],[100,'默认'],[220,'收线'],[300,'强收']];
  const slider = el('slider'), input = el('input'), send = el('send');
  let state = {}, session = '', seq = 0, change = false, feedback = '';
  let serial = 0, painted = 0, timer;
  const duty = () => /^\d+$/.test(input.value) && input.valueAsNumber <= 500 ? input.valueAsNumber : null;

  function render() {
    const manual = state.control === 'manual' || state.control === 'local';
    const local = state.control === 'local';
    const mine = manual && Boolean(session);
    const owner = el('owner');
    owner.textContent = ({board:'板端 · 本机未接管', unknown:'接管未确认',
      manual:state.owner_page ? '手动 · ' + state.owner_page : '手动 · 等待页面接管',
      local:state.owner_page ? '离线直连 · ' + state.owner_page : '离线直连 · 等待页面接管'})[state.control] || '待核对';
    owner.dataset.level = local ? 'warn' : '';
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
    const busyOther = Boolean(state.owner_page && manual);
    el('take').hidden = mine;
    el('take').disabled = !http || !state.configured || change || busyOther;
    const takeOffline = el('take-offline');
    if (takeOffline) {
      takeOffline.hidden = mine || !state.board_offline;
      takeOffline.disabled = !http || !state.configured || change || busyOther;
    }
    el('restore').hidden = !mine;
    el('restore').textContent = local ? '退出直连' : '归还板端';
    el('restore').disabled = !mine || change;
    const locked = !mine || change || state.zero_pending;
    slider.disabled = input.disabled = locked;
    send.disabled = locked || duty() === null;
    el('zero').disabled = !mine || change;
    el('probe').disabled = !http || change;
    for (const b of el('presets').children) {
      const value = Number(b.dataset.duty);
      b.disabled = !mine || change || (value > 0 && state.zero_pending);
      b.setAttribute('aria-pressed', String(mine && value === state.requested_duty));
    }
    const hint = el('hint');
    if (hint) {
      hint.textContent = local
        ? '离线直连未通知板端，请确认板端未运行自动绞盘；点「回零」停止，点「退出直连」或关闭页面自动回零。'
        : '联机接管会中止自动飞行。点击档位或「下发 DUTY」持续保持输出，点「回零」停止；关闭页面自动回零，设备无执行回执。';
    }
    el('msg').textContent = !http ? '请通过 car-web 或 serve.sh 打开控制台。' :
      [state.zero_pending ? '回零未确认，正在重试' : '', feedback || state.control_error || state.error].filter(Boolean).join(' · ');
  }

  function schedulePoll() {
    clearTimeout(timer);
    if (!http || (document.hidden && !session)) return;
    timer = setTimeout(() => poll(), document.hidden ? 5000 : 2000);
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
    if (!http || (document.hidden && !session)) return;
    try {
      if (session && !force) {
        const current = session;
        const data = await request('presence', {session:current});
        if (session === current && data.control !== 'manual' && data.control !== 'local') session = '';
      } else await request('status' + (force ? '?probe=1' : ''), null);
    } catch (e) {
      feedback = e.message;
      if (session && (!state.owner_page || (state.control !== 'manual' && state.control !== 'local') || e.message.includes('没有手动控制权'))) session = '';
    } finally {
      render();
      schedulePoll();
    }
  }

  async function sendZero() {
    if (!session || change) return;
    const current = session;
    feedback = '';
    try {
      await request('release', {session:current, seq:++seq});
    } catch (e) {
      feedback = e.message;
      if (session === current && (!state.owner_page || (state.control !== 'manual' && state.control !== 'local'))) session = '';
    } finally { render(); }
  }

  async function sendDuty(value) {
    if (!session || change || value === null) return;
    if (value === 0) { await sendZero(); return; }
    if (state.zero_pending) return;
    const current = session;
    feedback = '';
    try {
      await request('duty', {session:current, seq:++seq, duty:value});
    } catch (e) {
      feedback = e.message;
      if (session === current && (!state.owner_page || (state.control !== 'manual' && state.control !== 'local'))) session = '';
    } finally { render(); }
  }

  function leavePage() {
    if (!session) return;
    const current = session;
    session = '';
    clearTimeout(timer);
    request('leave', {session:current, seq:++seq}, {keepalive:true}).catch(() => {});
  }

  async function takeControl(offline=false) {
    change = true;
    feedback = offline ? '正在建立离线直连并回零' : '正在确认板端让权';
    render();
    try {
      const reply = await request('take', offline ? {page, offline:true} : {page});
      session = reply.session; seq = 0; feedback = '';
      schedulePoll();
    } catch (e) { feedback = e.message; }
    finally { change = false; render(); }
  }

  for (const [val, desc] of presets) {
    const b = document.createElement('button'), label = document.createElement('small');
    b.type = 'button'; b.dataset.duty = val; label.textContent = desc; b.append(val, label);
    b.onclick = () => {
      slider.value = input.value = String(val);
      render();
      void sendDuty(val);
    };
    el('presets').append(b);
  }
  el('take').onclick = () => void takeControl(false);
  if (el('take-offline')) el('take-offline').onclick = () => void takeControl(true);
  el('restore').onclick = async () => {
    const wasLocal = state.control === 'local';
    change = true;
    feedback = wasLocal ? '正在回零并退出离线直连' : '正在回零并归还板端控制权';
    render();
    try {
      await request('restore', {session, seq:++seq});
      session = '';
      feedback = wasLocal ? '已回零并退出离线直连' : '控制权已归还板端';
    } catch (e) {
      feedback = e.message;
      if (state.control !== 'manual' && state.control !== 'local') session = '';
    } finally { change = false; render(); }
  };
  el('zero').onclick = () => void sendZero();
  el('form').onsubmit = e => {
    e.preventDefault();
    void sendDuty(duty());
  };
  slider.oninput = () => { input.value = slider.value; render(); };
  input.oninput = () => { if (duty() !== null) slider.value = input.value; render(); };
  window.addEventListener('pagehide', leavePage);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) schedulePoll();
    else void poll();
  });
  el('probe').onclick = () => { feedback = ''; void poll(true); };
  render();
  if (http && panel) void poll();
})();
