/* MAG160 公共脚本：WebSocket 连接 / 指令发送 / 状态应用 / 告警条 / 日志面板 */
const MAG = {};

MAG.state = { ws:null, ok:false, relay:null, motor:0, wifi:false, key:false, ai:false };
MAG._h = {};
MAG.on = (evt, fn) => { (MAG._h[evt] = MAG._h[evt] || []).push(fn); };
MAG.emit = (evt, o) => { (MAG._h[evt] || []).forEach(f => { try { f(o); } catch (e) { console.error(e); } }); };

MAG.el = id => document.getElementById(id);

MAG.send = obj => {
  if (!MAG.state.ws || MAG.state.ws.readyState !== 1) {
    MAG.log('E', '未连接设备，指令没有发出去');
    return false;
  }
  MAG.state.ws.send(JSON.stringify(obj) + '\n');
  return true;
};

MAG.cmd = name => { if (MAG.send({ cmd: name })) MAG.log('I', '→ ' + name); };

MAG.connect = () => {
  if (location.protocol !== 'http:' && location.protocol !== 'https:') {
    MAG.log('W', '本页不是从设备打开的，无法自动连接');
    return;
  }
  const url = (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws';
  MAG.log('I', '连接 ' + url);
  let ws;
  try { ws = new WebSocket(url); } catch (e) { MAG.log('E', '连接失败 ' + e); return; }
  MAG.state.ws = ws;
  ws.onopen = () => {
    MAG.state.ok = true;
    MAG.setConn(true);
    MAG.send({ cmd: 'status' });
  };
  ws.onmessage = e => {
    let o;
    try { o = JSON.parse(e.data); } catch (err) { return; }
    if (o.evt === 'frame') { MAG.emit('frame', o); return; }
    if (o.evt === 'status') { MAG.applyStatus(o); }
    if (o.evt === 'log') { MAG.log(o.level || 'I', o.msg || ''); }
    MAG.emit(o.evt, o);
  };
  ws.onclose = () => {
    MAG.state.ok = false;
    MAG.setConn(false);
    MAG.log('W', '连接断开，3 秒后重试');
    setTimeout(MAG.connect, 3000);
  };
  ws.onerror = () => MAG.log('E', 'WebSocket 错误（地址不对或设备未启动）');
};

MAG.setConn = ok => {
  const d = MAG.el('connDot'), t = MAG.el('connText');
  if (d) d.classList.toggle('on', ok);
  if (t) t.textContent = ok ? '已连接' : '未连接';
};

/* 统一应用 status 事件 */
MAG.applyStatus = o => {
  MAG.state.relay = !!o.relay;
  MAG.state.motor = o.motor || 0;
  MAG.state.wifi = !!o.wifi;
  MAG.state.key = !!o.key;
  MAG.state.ai = !!o.ai;

  MAG.set('st-tmax', o.tmax !== undefined ? (o.tmax / 100).toFixed(1) + ' ℃' : null);
  MAG.set('st-tmin', o.tmin !== undefined ? (o.tmin / 100).toFixed(1) + ' ℃' : null);
  MAG.set('st-fps', o.fps !== undefined ? Number(o.fps).toFixed(1) + ' fps' : null);
  MAG.set('st-frames', o.frames);
  MAG.set('st-res', o.w !== undefined ? o.w + '×' + o.h + ' / ' + (o.dir * 90) + '°' : null);
  MAG.set('kv-fpa', o.fpa);
  MAG.set('kv-ssid', o.ssid || '（未配置）');
  MAG.set('kv-ip', o.ip);

  paintRelay();
  paintMotor();
  MAG.updateBanner();
};

MAG.set = (id, v) => { const e = MAG.el(id); if (e && v !== null && v !== undefined) e.textContent = v; };

function paintRelay() {
  const v = MAG.el('st-relay');
  if (!v) return;
  if (MAG.state.relay === null) { v.textContent = '未知'; v.className = 'v'; return; }
  v.textContent = MAG.state.relay ? '已吸合' : '已断开';
  v.className = 'v ' + (MAG.state.relay ? 'ok' : 'warn');
  const b = MAG.el('relayState');
  if (b) {
    b.textContent = MAG.state.relay ? '当前：吸合（PB5 低电平）' : '当前：断开（PB5 高电平）';
    b.className = 'v ' + (MAG.state.relay ? 'ok' : '');
  }
}
MAG.paintRelay = paintRelay;

const MOTOR_NAME = ['停止', '前进', '后退', '左转', '右转'];
function paintMotor() {
  const v = MAG.el('motorState');
  if (!v) return;
  v.textContent = '当前：' + (MOTOR_NAME[MAG.state.motor] || '停止');
  v.className = 'v ' + (MAG.state.motor ? 'warn' : '');
  const s = MAG.el('st-motor');
  if (s) { s.textContent = MOTOR_NAME[MAG.state.motor] || '停止'; s.className = 'v ' + (MAG.state.motor ? 'warn' : ''); }
}
MAG.paintMotor = paintMotor;

/* ---------- 主页面顶部告警条 ---------- */
MAG.updateBanner = () => {
  const b = MAG.el('banner');
  if (!b) return;

  const missing = [];
  if (!MAG.state.wifi) missing.push('未连接网络（WiFi 没连上）');
  if (!MAG.state.key) missing.push('未配置 AI 的 API 密钥');

  if (missing.length === 0) {
    b.classList.remove('on');
    b.innerHTML = '';
    return;
  }
  b.classList.add('on');
  b.innerHTML =
    '<div class="t">⚠ 对话功能与语音控制功能不可用</div>' +
    '<div class="s">原因：<b>' + missing.join('，') + '</b><br>' +
    '请到 <b>配置</b> 页填写 WiFi 与 AI 密钥，保存后本提示会自动消失</div>' +
    '<a class="link" href="/config">去配置 →</a>';
};

/* ---------- 日志面板 ---------- */
MAG.logs = [];
MAG.logPaused = false;
MAG.log = (level, msg) => {
  const rec = { t: new Date(), level: level || 'I', msg: String(msg) };
  MAG.logs.push(rec);
  if (MAG.logs.length > 800) MAG.logs.shift();
  const c = MAG.el('logCount');
  if (c) c.textContent = MAG.logs.length + ' 行';
  MAG.emit('log', rec);
  if (MAG.logPaused) return;
  const box = MAG.el('logBox');
  if (box && MAG.passFilter(rec)) MAG.appendLog(rec);
};

MAG.passFilter = r => {
  const lv = MAG.el('logLevel'), kw = MAG.el('logFilter');
  if (lv && lv.value !== 'all' && r.level !== lv.value) return false;
  if (kw && kw.value.trim() && r.msg.indexOf(kw.value.trim()) < 0) return false;
  return true;
};

MAG.appendLog = r => {
  const box = MAG.el('logBox');
  if (!box) return;
  const d = document.createElement('div');
  d.className = 'l-' + r.level;
  d.innerHTML = '<span class="t">[' + r.t.toLocaleTimeString('zh-CN', { hour12: false }) + ']</span> ' +
    r.msg.replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
  box.appendChild(d);
  while (box.children.length > 500) box.firstChild.remove();
  box.scrollTop = box.scrollHeight;
};

MAG.rerenderLogs = () => {
  const box = MAG.el('logBox');
  if (!box) return;
  box.innerHTML = '';
  MAG.logs.filter(MAG.passFilter).forEach(MAG.appendLog);
};

MAG.autoStart = () => { MAG.connect(); };
