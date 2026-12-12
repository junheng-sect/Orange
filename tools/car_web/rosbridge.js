'use strict';
(() => {
// 一轮里都没连上就全部关掉重来：本机代理会接管不在本网段的地址，握手可能一直挂着不失败。
const WS_TRY_MS = 5000;
// ---------- rosbridge 客户端 ----------
class Rosbridge {
  constructor(urls, onState) {
    this.urls = urls;
    this.onState = onState;
    this.ws = null;
    this.subs = new Map();     // topic → {type, cb, throttle}
    this.pending = new Map();  // id → {resolve, reject, timer}
    this.advs = new Map();     // topic → type
    this.seq = 0;
  }

  // 所有候选地址同时连，第一个打开的留下，其余关掉。
  connect() {
    this.onState('connecting');
    const tries = this.urls.map((url) => new WebSocket(url));
    let won = false, left = tries.length;
    const timer = setTimeout(() => tries.forEach((ws) => ws.close()), WS_TRY_MS);
    for (const ws of tries) {
      ws.onopen = () => {
        if (won) return ws.close();
        won = true;
        clearTimeout(timer);
        for (const other of tries) if (other !== ws) other.close();
        this.attach(ws);
      };
      ws.onclose = () => {
        if (won || --left > 0) return;
        clearTimeout(timer);
        this.onState('closed');
        setTimeout(() => this.connect(), 2000);
      };
    }
  }

  attach(ws) {
    this.ws = ws;
    this.onState('open', new URL(ws.url).hostname);
    for (const [topic, type] of this.advs) this.send({ op: 'advertise', topic, type });
    for (const [topic, s] of this.subs) this.sendSub(topic, s);
    ws.onclose = () => {
      this.ws = null;
      this.onState('closed');
      for (const p of this.pending.values()) {
        clearTimeout(p.timer);
        p.reject(new Error('连接断开'));
      }
      this.pending.clear();
      setTimeout(() => this.connect(), 2000);
    };
    ws.onmessage = (ev) => this.onMessage(parseJson(ev.data));
  }

  isOpen() {
    return this.ws !== null && this.ws.readyState === WebSocket.OPEN;
  }

  onMessage(m) {
    if (m.op === 'publish') {
      const s = this.subs.get(m.topic);
      if (s) s.cb(m.msg);
    } else if (m.op === 'service_response') {
      const p = this.pending.get(m.id);
      if (!p) return;
      this.pending.delete(m.id);
      clearTimeout(p.timer);
      if (m.result === false) p.reject(new Error(String(m.values)));
      else p.resolve(m.values);
    }
  }

  send(obj) {
    if (this.isOpen()) this.ws.send(JSON.stringify(obj));
  }

  sendSub(topic, s) {
    this.send({ op: 'subscribe', id: 'sub:' + topic, topic, type: s.type,
                throttle_rate: s.throttle, queue_length: 1 });
  }

  // 每个话题只订一次：rosbridge 对同一客户端同一话题只推一份消息。
  subscribe(topic, type, cb, throttle = 0) {
    const s = { type, cb, throttle };
    this.subs.set(topic, s);
    this.sendSub(topic, s);
  }

  unsubscribe(topic) {
    if (!this.subs.delete(topic)) return;
    this.send({ op: 'unsubscribe', id: 'sub:' + topic, topic });
  }

  // 连上就先 advertise：车端新建的发布者要过一会儿才连上订阅者，用到时才 advertise 会丢第一条。
  advertise(topic, type) {
    this.advs.set(topic, type);
    this.send({ op: 'advertise', topic, type });
  }

  // 返回是否真的发出去了。
  publish(topic, msg) {
    if (!this.isOpen()) return false;
    this.send({ op: 'publish', topic, msg });
    return true;
  }

  call(service, args = {}, timeoutMs = 5000) {
    return new Promise((resolve, reject) => {
      if (!this.isOpen()) return reject(new Error('未连接'));
      const id = 'call:' + (++this.seq);
      const timer = setTimeout(() => {
        this.pending.delete(id);
        reject(new Error(service + ' 超时'));
      }, timeoutMs);
      this.pending.set(id, { resolve, reject, timer });
      this.send({ op: 'call_service', id, service, args });
    });
  }
}

// rosbridge 0.11 用 Python json 序列化，激光里的 inf/nan 会变成 JSON 不认的 Infinity/NaN。
function parseJson(text) {
  try {
    return JSON.parse(text);
  } catch (e) {
    return JSON.parse(text.replace(/-?\bInfinity\b|\bNaN\b/g, 'null'));
  }
}

window.CarRosbridge = Rosbridge;
})();
