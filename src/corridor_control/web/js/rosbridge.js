// 极简 rosbridge 客户端（T-0007）
// 只实现本项目需要的四个操作：call_service / subscribe / publish / unsubscribe，
// 不依赖外部 CDN，可在离线环境直接加载。
(function (global) {
  'use strict';

  class RosBridge {
    constructor(port) {
      this.port = port || 9090;
      this.socket = null;
      this.seq = 0;
      this.pending = new Map();   // id -> {resolve, reject, timer}
      this.handlers = new Map();  // topic -> callback
      this.onStatus = null;       // function(status, info)
      this.reconnectTimer = null;
    }

    url() {
      const proto = global.location.protocol === 'https:' ? 'wss://' : 'ws://';
      const host = global.location.hostname || 'localhost';
      return proto + host + ':' + this.port;
    }

    connect() {
      const url = this.url();
      if (this.onStatus) this.onStatus('connecting', url);
      this.socket = new WebSocket(url);

      this.socket.onopen = () => {
        if (this.onStatus) this.onStatus('connected', url);
      };

      this.socket.onclose = () => {
        if (this.onStatus) this.onStatus('disconnected', url);
        this.handlers.forEach((cb, topic) => { this.handlers.delete(topic); });
        if (this.reconnectTimer) clearTimeout(this.reconnectTimer);
        this.reconnectTimer = setTimeout(() => this.connect(), 2000);
      };

      this.socket.onerror = () => {
        if (this.onStatus) this.onStatus('error', url);
      };

      this.socket.onmessage = (ev) => {
        let msg;
        try { msg = JSON.parse(ev.data); } catch (e) { return; }
        this._dispatch(msg);
      };
    }

    get ready() {
      return this.socket && this.socket.readyState === 1;
    }

    _send(obj) {
      if (!this.ready) throw new Error('rosbridge 未连接');
      this.socket.send(JSON.stringify(obj));
    }

    _dispatch(msg) {
      if (msg.op === 'service_response') {
        const p = this.pending.get(msg.id);
        if (!p) return;
        this.pending.delete(msg.id);
        clearTimeout(p.timer);
        const values = msg.values || {};
        if (msg.result === false) {
          p.reject(new Error(values.message || '服务调用失败'));
        } else {
          p.resolve(values);
        }
        return;
      }
      if (msg.op === 'publish' && msg.topic) {
        const cb = this.handlers.get(msg.topic);
        if (cb) cb(msg.msg);
      }
    }

    callService(service, type, args) {
      const id = 'call_service:' + service + ':' + (++this.seq);
      return new Promise((resolve, reject) => {
        const timer = setTimeout(() => {
          if (this.pending.has(id)) {
            this.pending.delete(id);
            reject(new Error('服务调用超时'));
          }
        }, 5000);
        this.pending.set(id, { resolve, reject, timer });
        try {
          this._send({ op: 'call_service', id, service, type, args: args || {} });
        } catch (e) {
          this.pending.delete(id);
          clearTimeout(timer);
          reject(e);
        }
      });
    }

    subscribe(topic, type, cb, extra) {
      const id = 'subscribe:' + topic + ':' + (++this.seq);
      this.handlers.set(topic, cb);
      try {
        this._send(Object.assign({ op: 'subscribe', id, topic, type }, extra || {}));
      } catch (e) {
        this.handlers.delete(topic);
        throw e;
      }
      return () => {
        this.handlers.delete(topic);
        try { this._send({ op: 'unsubscribe', id, topic }); } catch (e) { /* 已断开 */ }
      };
    }

    publish(topic, type, msg) {
      this._send({ op: 'publish', topic, type, msg });
    }
  }

  global.RosBridge = RosBridge;
})(window);
