/* 정비소 로봇 관제 — 작업자용 웹 화면 (태블릿 여러 대)
 * 보는 것: /control/status (SystemStatus) — 모든 화면이 같은 상태를 받아 자동으로 맞춰진다
 * 하는 것: 관제 서비스만 호출 (rosbridge 화이트리스트로 로봇 직접 명령은 막혀 있음)
 * ?demo=1 → ROS 없이 가짜 데이터로 화면 확인
 */
'use strict';

const DEMO = new URLSearchParams(location.search).has('demo');
const ROBOT_STATE = [
  ['충전 대기', '#1e8a4c'], ['이동', '#1f5fbf'], ['인식', '#5b3aa6'], ['집기', '#1f5fbf'], ['놓기', '#1f5fbf'],
  ['대기', '#b7791f'], ['막힘', '#b7791f'], ['실패', '#c8362f'], ['비상정지', '#c8362f'],
  ['양보 중', '#b7791f'], ['연결 없음', '#5b6b82'], ['작업자 확인 필요', '#b7791f']];
const TASK_STATE = [
  ['접수', '#5b6b82', '#eef2f7'], ['진행 중', '#1a54a8', '#e6effc'], ['정비 중', '#8a5a00', '#fff0c2'],
  ['완료', '#1e6b3f', '#e4f5ea'], ['실패', '#a3312a', '#fde8e6'], ['로봇 배정 대기', '#8a5a00', '#fff0c2'],
  ['취소', '#5b6b82', '#eef2f7']];
const PROG = ['접수', '운반', '정비 중', '회수 배정', '회수', '완료'];
const EQUIP_STATE = [['대기', '#1e8a4c'], ['동작 중', '#1f5fbf'], ['실패', '#c8362f'], ['연결 없음', '#5b6b82']];
const OP_LABEL = { raise: '올리기', lower: '내리기', enter: '입고', exit: '출고', confirm: '위치 확인' };
const BAY_STATE = [['공실', '#5b6b82'], ['만실 · 대기', '#1e8a4c'], ['만실 · 정비 중', '#8a5a00'], ['입출고 중', '#1f5fbf']];
const POS_LABEL = { lowered: '내려감', raised: '올라감', moving: '움직이는 중', unknown: '확인 필요',
  parking_1: '주차 1', parking_2: '주차 2', lift_1: '정비구역 1', lift_2: '정비구역 2' };

let cfg = null, ros = null, status = null;
const ui = { workplace: null, items: {}, summonRobot: null };
const cctvSubs = [];
let cctvFocusCanvas = null;
const seenAssist = new Set();
const $ = (id) => document.getElementById(id);
const hms = (d) => [d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, '0')).join(':');
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

function popup(msg) {                                // 거절된 장비 명령 (로봇이 동선에 있음 등) · 확인 눌러야 닫힘
  $('popMsg').textContent = msg;
  $('pop').classList.add('show');
}
function toast(msg) {
  const t = $('toast'); t.textContent = msg; t.classList.add('show');
  clearTimeout(toast._h); toast._h = setTimeout(() => t.classList.remove('show'), 3000);
}

// ── 서비스 호출 (관제만)
const SRV = {
  work: ['/work/request', 'repair_interfaces/srv/WorkRequest'],
  done: ['/work/done', 'repair_interfaces/srv/WorkDone'],
  cancel: ['/work/cancel', 'repair_interfaces/srv/TaskCancel'],
  summon: ['/robot/summon', 'repair_interfaces/srv/Summon'],
  stock: ['/inventory/adjust', 'repair_interfaces/srv/InventoryAdjust'],
  estop: ['/control/estop', 'std_srvs/srv/SetBool'],
  equip: ['/equipment/command', 'repair_interfaces/srv/EquipmentCommand'],
  ops: ['/ops/command', 'repair_interfaces/srv/OpsCommand'],
};
// 운영 명령 버튼 · need = capabilities 이름 (없으면 항상 가능) · 준비 안 된 기능은 status.capabilities 로 비활성 + 사유 표시 (하드코딩 없음)
const OPS_BTN = [
  ['대기', 'WAIT', [], ''], ['정리', 'CLEANUP', [], 'feature.cleanup'], ['복귀', 'RETURN_HOME', [], ''],
  ['범퍼 공급', 'REQUEST', ['front_bumper'], 'feature.cooperative_transport'],
  ['범퍼 폐기', 'CLEANUP', ['front_bumper'], 'feature.bumper_dispose'],
  ['워셔액 보충', 'ASSIST', ['WASHER_REFILL'], 'feature.assist'], ['엔진오일 보충', 'ASSIST', ['ENGINE_OIL_REFILL'], 'feature.assist'],
  ['정비 완료', 'DONE', [], '']];
const LEVEL_RANK = { info: 0, warn: 1, error: 2 };
const CTL_LABEL = { NAVIGATION: '주행', MANIPULATION: '팔 작업', COOPERATIVE: '협동', STOPPED: '정지', QUARANTINED: '격리' };
const evLog = { rows: [], seen: new Set() };       // status.events(최근 100개)를 화면에서 누적 (최대 1000)
function evAdd(list) {
  for (const e of list || []) {
    const k = `${e.stamp.toFixed(3)}|${e.level}|${e.robot_id}|${e.task_id}|${e.message}`;
    if (evLog.seen.has(k)) continue;
    evLog.seen.add(k); evLog.rows.push(e);
  }
  while (evLog.rows.length > 1000) { const e = evLog.rows.shift(); evLog.seen.delete(`${e.stamp.toFixed(3)}|${e.level}|${e.robot_id}|${e.task_id}|${e.message}`); }
}
function call(key, req) {
  if (DEMO) { toast(`[demo] ${key} ${JSON.stringify(req)}`); return; }
  if (!ros || !ros.isConnected) { toast('관제 연결 안 됨'); return; }
  const [name, type] = SRV[key];
  const connection = ros;
  const current = () => !cfg.timeline_demo || (ros === connection && connection.isConnected);
  new ROSLIB.Service({ ros: connection, name, serviceType: type }).callService(
    new ROSLIB.ServiceRequest(req),
    (res) => { if (current()) (res.accepted === false ? popup : toast)(res.message || (res.success ? '완료' : '응답')); },
    (err) => { if (current()) toast(`오류: ${err}`); });
}

// ── 시작
async function main() {
  try {
    const r = await fetch('config.json', { cache: 'no-store' });
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    cfg = await r.json();
  } catch (e) {
    // 데모가 아니면 가짜 품목 목록(DEMO_CFG)으로 작업을 받지 않는다 · web.launch.py 가 yaml 로 만든 config.json 필수
    if (!DEMO) { configMissing(e); return; }
    cfg = DEMO_CFG;
  }
  buildForms();
  buildCctv();
  const tick = () => { $('clock').textContent = hms(new Date()).slice(0, 5); };
  tick(); setInterval(tick, 1000);
  if (DEMO) { demoLoop(); return; }
  connect();
}

function configMissing(err) {
  $('conn').className = 'chip bad';
  $('conn').innerHTML = '<b>●</b> 설정 없음';
  $('estopBanner').style.display = 'block';
  $('estopBanner').textContent = `config.json 을 읽지 못했어요 (${err && err.message || err}) · ros2 launch repair_web web.launch.py 로 다시 켜 주세요`;
  toast('품목 설정을 읽지 못해 작업 요청을 막았어요');
}

function connect(reconnecting = false) {
  const url = `ws://${location.hostname || 'localhost'}:${cfg.ws_port || 9090}`;
  const connection = ros = new ROSLIB.Ros({ url });
  ros.on('connection', () => {
    if (cfg.timeline_demo && reconnecting) { location.reload(); return; }
    setConn(true);
    if ($('cctvView').classList.contains('show')) subscribeCctv();
  });
  ros.on('close', () => { setConn(false); unsubscribeCctv(); setTimeout(() => connect(true), 2000); });
  ros.on('error', () => setConn(false));
  new ROSLIB.Topic({ ros, name: '/control/status', messageType: 'repair_interfaces/msg/SystemStatus', throttle_rate: 300 })
    .subscribe((m) => {
      if (cfg.timeline_demo && (reconnecting || ros !== connection || !connection.isConnected)) return;
      status = m; render();
    });
}

function buildCctv() {
  const cameras = cfg.cctv?.cameras || [];
  $('cctvGrid').innerHTML = cameras.map((camera) => `
    <div class="cctvTile" data-cctv="${esc(camera.id)}" title="클릭하여 확대">
      <canvas aria-label="${esc(camera.label)}"></canvas>
      <span class="label">${esc(camera.label)}</span><span class="state">영상 대기</span>
    </div>`).join('');
  $('cctvToggle').onclick = () => {
    const open = !$('cctvView').classList.contains('show');
    $('cctvView').classList.toggle('show', open);
    $('cctvToggle').setAttribute('aria-expanded', String(open));
    if (open && ros?.isConnected) subscribeCctv(); else unsubscribeCctv();
  };
  $('cctvClose').onclick = () => {
    $('cctvView').classList.remove('show');
    $('cctvToggle').setAttribute('aria-expanded', 'false');
    unsubscribeCctv();
  };
  $('cctvGrid').onclick = (event) => {
    const tile = event.target.closest('.cctvTile');
    if (!tile) return;
    const src = tile.querySelector('canvas');
    const enlarged = document.createElement('canvas');
    enlarged.width = src.width || 640; enlarged.height = src.height || 360;
    if (src.width && src.height) enlarged.getContext('2d').drawImage(src, 0, 0);
    cctvFocusCanvas = enlarged;
    $('cctvFocus').replaceChildren(enlarged);
    $('cctvFocus').classList.add('show');
  };
  $('cctvFocus').onclick = () => { $('cctvFocus').classList.remove('show'); cctvFocusCanvas = null; };
  setInterval(() => {
    document.querySelectorAll('.cctvTile').forEach((tile) => {
      const last = Number(tile.dataset.lastFrame || 0), state = tile.querySelector('.state');
      state.textContent = last && Date.now() - last < 1500 ? '● 실시간' : (last ? '신호 끊김' : '영상 대기');
      state.style.color = last && Date.now() - last < 1500 ? '#72e2a0' : '#ffd36b';
    });
  }, 500);
}

function unsubscribeCctv() {
  while (cctvSubs.length) {
    const [topic, callback] = cctvSubs.pop();
    try { topic.unsubscribe(callback); } catch (_) { /* reconnect cleanup */ }
  }
}

function subscribeCctv() {
  unsubscribeCctv();
  const cameras = cfg.cctv?.cameras || [];
  document.querySelectorAll('.cctvTile').forEach((tile, i) => {
    const topicName = cameras[i]?.topic;
    if (!topicName) return;
    const topic = new ROSLIB.Topic({ ros, name: topicName, messageType: 'sensor_msgs/msg/Image',
      throttle_rate: 100, queue_size: 1 });
    const callback = (message) => drawCctvFrame(tile, message);
    topic.subscribe(callback);
    cctvSubs.push([topic, callback]);
  });
}

function drawCctvFrame(tile, message) {
  const canvas = tile.querySelector('canvas');
  const width = Number(message.width), height = Number(message.height);
  if (!width || !height || width > 1920 || height > 1080) return;
  if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
  let source;
  try {
    if (typeof message.data === 'string') {
      const binary = atob(message.data);
      source = new Uint8Array(binary.length);
      for (let i = 0; i < binary.length; i++) source[i] = binary.charCodeAt(i);
    } else source = Uint8Array.from(message.data || []);
  } catch (_) { return; }
  const encoding = String(message.encoding || '').toLowerCase();
  const channels = encoding === 'rgba8' ? 4 : 3;
  const step = Number(message.step) || width * channels;
  if (source.length < step * height) return;
  const image = canvas.getContext('2d').createImageData(width, height);
  const bgr = encoding === 'bgr8';
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const si = y * step + x * channels, di = (y * width + x) * 4;
      image.data[di] = source[si + (bgr ? 2 : 0)];
      image.data[di + 1] = source[si + 1];
      image.data[di + 2] = source[si + (bgr ? 0 : 2)];
      image.data[di + 3] = channels === 4 ? source[si + 3] : 255;
    }
  }
  canvas.getContext('2d').putImageData(image, 0, 0);
  if (cctvFocusCanvas) cctvFocusCanvas.getContext('2d').drawImage(canvas, 0, 0, cctvFocusCanvas.width, cctvFocusCanvas.height);
  tile.dataset.lastFrame = String(Date.now());
}

function setConn(ok) {
  $('conn').className = 'chip ' + (ok ? 'ok' : 'bad');
  $('conn').innerHTML = ok ? '<b>●</b> 관제 연결됨' : '<b>●</b> 연결 끊김 · 재시도 중';
}

// 그 품목을 지정 배정할 수 있는 로봇 (items.requires = robots.hardware · 관제 Allocator.matches 와 같은 규칙)
function robotsFor(item) {
  const need = item && item.requires;
  return Object.keys(cfg.robots).filter((r) => !need || cfg.robots[r].hardware === need);
}

const MULTI_PICK_ITEMS = new Set(['toolbox_A', 'toolbox_B']);
const RETAIL_SINGLE_ITEMS = new Set(['engine_oil', 'washer_fluid', 'bulb_box']);
const SUCTION_SINGLE_ITEMS = new Set(['stock_box_s', 'stock_box_l']);
const TOOLBOX_CLEANUP_REASON = '등록된 Pocket 공구상자 회수';

function itemSelectionGate(itemId, checkedSet) {
  if (!checkedSet.size || checkedSet.has(itemId)) return [true, ''];
  for (const id of checkedSet) {
    if (RETAIL_SINGLE_ITEMS.has(id)) return [false, '진열물품은 1회 1품목 단건 요청만 지원됩니다'];
  }
  if (RETAIL_SINGLE_ITEMS.has(itemId)) {
    return [false, '진열물품은 다른 품목과 한 작업에 혼합 요청할 수 없습니다 (별도 연속 요청)'];
  }
  if (SUCTION_SINGLE_ITEMS.has(itemId) && [...checkedSet].some((id) => SUCTION_SINGLE_ITEMS.has(id))) {
    return [false, '흡착 재고박스는 한 요청에 1개만 담을 수 있습니다 (다른 박스는 연속 요청 · 공구상자 동시 요청 가능)'];
  }
  const allowed = new Set([...MULTI_PICK_ITEMS, ...SUCTION_SINGLE_ITEMS]);
  if ([...checkedSet].every((id) => allowed.has(id)) && allowed.has(itemId)) {
    return [true, '공구상자 A·B 및 재고박스(최대 1개) 동시 작업 지원'];
  }
  return [false, '선택된 품목은 1회 1품목 단건 요청만 지원됩니다'];
}

function cleanupButtonState(caps, sessions, workplace) {
  const c = caps['feature.cleanup'];
  if (c && !c.enabled) return [false, '준비 안 됨 (feature.cleanup)'];
  if (c && c.reason === TOOLBOX_CLEANUP_REASON) {
    const sess = (sessions || []).find((x) => x.workplace === workplace);
    const handoffs = (sess && sess.handoffs) || [];
    if (!handoffs.length) return [false, '선택된 정비구역 세션에 회수할 공구상자(toolbox_A/B) 인계가 없습니다'];
    if (handoffs.some((h) => !MULTI_PICK_ITEMS.has(h))) return [false, '비공구상자 품목 폐기 정리는 미구현입니다 (공구상자 단독 인계 세션만 회수 지원)'];
    return [true, TOOLBOX_CLEANUP_REASON];
  }
  return [true, c?.reason || ''];
}

function applyItemGates(capsOverride = null) {
  const caps = capsOverride || Object.fromEntries(((status && status.capabilities) || []).map((c) => [c.name, c]));
  const rows = [...document.querySelectorAll('#itemList .item')];
  const capOff = new Map();
  for (const l of rows) {
    const id = l.dataset.item, c = cfg.locations.items[id] || {};
    const need = c.supply_skill === 'coop_transport' ? 'feature.cooperative_transport' : `skill.${c.supply_skill}`;
    const capability = caps[`supply.${id}`] || caps[need];
    const off = !!(capability && !capability.enabled);
    capOff.set(id, [off, off ? (capability.reason || `실행부 미준비: ${c.supply_skill}`) : (capability?.reason || '')]);
    const input = l.querySelector('input');
    if (off && input.checked) { input.checked = false; l.classList.remove('sel'); }
  }
  const checked = new Set(rows.filter((l) => l.querySelector('input').checked).map((l) => l.dataset.item));
  for (const l of rows) {
    const id = l.dataset.item, input = l.querySelector('input'), sel = l.querySelector('select');
    const [off, capWhy] = capOff.get(id);
    if (off) {
      input.disabled = true; if (sel) sel.disabled = true;
      l.style.opacity = 0.5; l.title = capWhy;
      continue;
    }
    const [ok, selWhy] = itemSelectionGate(id, checked);
    input.disabled = !ok; if (sel) sel.disabled = !ok;
    l.style.opacity = ok ? 1 : 0.48;
    l.title = selWhy || capWhy;
  }
}

// ── 고정 폼 (config 기반)
function buildForms() {
  const wps = Object.keys(cfg.locations.workplaces);
  ui.workplace = wps[0];
  $('wpSeg').innerHTML = wps.map((w) => `<button type="button" data-wp="${esc(w)}">${esc(wpLabel(w))}<span class="bay" data-bay="${esc(w)}"></span></button>`).join('');
  $('wpSeg').onclick = (e) => { const b = e.target.closest('button'); if (b) { ui.workplace = b.dataset.wp; markSeg(); if (status) renderOps(status); } };

  const robots = Object.keys(cfg.robots);
  const items = Object.entries(cfg.locations.items).filter(([, c]) => c.pick_from !== 'workplace' && !c.legacy && c.supply_skill !== 'coop_transport');   // 시험용(legacy) · 범퍼(운영 명령)는 목록 제외
  $('itemList').innerHTML = items.map(([id, c]) => `
    <label class="item" data-item="${esc(id)}">
      <input type="checkbox" value="${esc(id)}">
      <span class="n">${esc(c.name || id)}</span>
      <span class="s" data-stock="${esc(id)}">${esc(c.pick_from)}</span>
      <select aria-label="${esc(c.name || id)} 로봇" data-robot="${esc(id)}">
        <option value="">자동</option>${robotsFor(c).map((r) => `<option value="${esc(r)}">${esc(cfg.robots[r].label || r)}</option>`).join('')}
      </select>
    </label>`).join('');
  $('itemList').onchange = (e) => { const l = e.target.closest('.item'); if (l) l.classList.toggle('sel', l.querySelector('input').checked); applyItemGates(); };

  $('sumRobots').innerHTML = robots.map((r) => `<button type="button" data-r="${r}">${esc(cfg.robots[r].label || r)}</button>`).join('');
  $('sumRobots').onclick = (e) => { const b = e.target.closest('button'); if (b) { ui.summonRobot = b.dataset.r; markSeg(); } };
  $('sumLoc').innerHTML = Object.keys(cfg.locations.locations).map((l) => `<option value="${esc(l)}">${esc(l)}</option>`).join('');
  markSeg();

  $('btnRequest').onclick = () => {
    const checked = [...document.querySelectorAll('#itemList input:checked:not(:disabled)')].map((i) => i.value);
    if (!checked.length) { toast('품목을 선택하세요'); return; }
    call('work', {
      items: checked.map((item) => ({ item, count: 1 })),
      workplace: ui.workplace,
      robot_ids: checked.map((i) => document.querySelector(`select[data-robot="${i}"]`).value),
    });
    document.querySelectorAll('#itemList input:checked').forEach((i) => { i.checked = false; i.closest('.item').classList.remove('sel'); });
    applyItemGates();
  };
  $('btnSummon').onclick = () => {
    if (!ui.summonRobot) { toast('로봇을 선택하세요'); return; }
    call('summon', { robot_id: ui.summonRobot, location: $('sumLoc').value });
  };
  $('estop').onclick = () => {
    const on = !(status && status.estop);
    if (on || confirm('비상정지를 해제할까요?')) call('estop', { data: on });
  };
  $('taskList').onclick = (e) => {
    const b = e.target.closest('button[data-act]'); if (!b) return;
    if (b.dataset.act === 'cancel' && !confirm(`${b.dataset.id} 작업을 취소할까요?`)) return;
    call(b.dataset.act, { task_id: b.dataset.id });
  };
  buildEquip();
  $('cmdBtns').innerHTML = OPS_BTN.map(([t, cmd, items, need], i) => `<button type="button" data-i="${i}" title="${esc(need)}">${esc(t)}</button>`).join('');
  $('cmdBtns').onclick = (e) => {
    const b = e.target.closest('button[data-i]'); if (!b || b.disabled) return;
    const [t, cmd, items] = OPS_BTN[+b.dataset.i];
    if (cmd === 'DONE') { call('done', { task_id: ui.workplace }); return; }       // 작업장 ID → 세션 정비 완료
    if (cmd === 'RETURN_HOME' && !confirm(`${wpLabel(ui.workplace)} 대기 로봇을 복귀시킬까요?`)) return;
    call('ops', { command: cmd, workplace: ui.workplace, items, robot_ids: [], params: '' });
  };
  ['fLevel', 'fRobot', 'fCat', 'fPause'].forEach((id) => { $(id).onchange = () => renderEvents(); });
  $('fText').oninput = () => renderEvents();
  $('invTable').onclick = (e) => {
    const b = e.target.closest('button[data-item]'); if (b) call('stock', { item: b.dataset.item, delta: Number(b.dataset.d) });
  };
  drawMapBase();
}
// ── 장비 (equipment.yaml → 버튼 · 상태는 render 에서 채움)
function buildEquip() {
  const eq = cfg.equipment || {};
  $('equipList').innerHTML = Object.entries(eq).map(([id, c]) => {
    const ops = c.ops || {};
    const opt = (list) => list.map((t) => `<option value="${esc(t)}">${esc(POS_LABEL[t] || t)}</option>`).join('');
    const sel = '';                                  // 명령마다 equipment.yaml 의 ops[명령] 만 선택지로
    const btns = Object.keys(ops).map((op) => {
      const own = (ops[op] || []).length ? `<select data-eqt="${esc(id)}:${esc(op)}" aria-label="${esc(OP_LABEL[op] || op)} 대상">${opt(ops[op])}</select>` : '';
      return `<span class="pair">${own}<button type="button" data-eq="${esc(id)}" data-op="${esc(op)}" data-need="${(ops[op] || []).length ? 1 : 0}">${esc(OP_LABEL[op] || op)}</button></span>`;
    }).join('');
    return `<div class="eq" id="eq-${esc(id)}"><div class="t"><b>${esc(c.label || id)}</b><span class="badge" data-eqs="${esc(id)}">-</span><span class="r" data-eqp="${esc(id)}"></span></div>
      <div class="ops">${sel}${btns}<button type="button" class="stop" data-eq="${esc(id)}" data-op="stop" data-need="0">정지</button></div>
      <div class="msg" data-eqm="${esc(id)}"></div></div>`;
  }).join('') || '<div class="step">장비 설정 없음</div>';
  $('equipList').onclick = (e) => {
    const b = e.target.closest('button[data-eq]'); if (!b) return;
    const s = document.querySelector(`select[data-eqt="${b.dataset.eq}:${b.dataset.op}"]`);
    call('equip', { equipment_id: b.dataset.eq, operation: b.dataset.op, target: b.dataset.need === '1' && s ? s.value : '' });
  };
}
// 차량이 움직이는 동안 상단 경고 띠 (사람 · 로봇 모두 동선에서 비켜야 함)
function moveBanner(list) {
  const eq = cfg.equipment || {}, routes = cfg.routes || {}, zones = (cfg.locations || {}).zones || {};
  const zl = (ids) => (ids || []).map((z) => (zones[z] || {}).label || z).join(' · ');
  const out = [];
  for (const e of list || []) {
    if (e.state !== 1) continue;                                   // BUSY 만
    const c = eq[e.equipment_id] || {}, name = c.label || e.equipment_id;
    const [op, target] = (e.command || '').split(' ');
    if (c.kind === 'vehicle' && (op === 'enter' || op === 'exit')) {
      const lift = op === 'enter' ? target : e.position;
      const where = (eq[lift] || {}).label || lift;
      const area = zl((routes.vehicle || {})[lift]);
      out.push(`🚗 ${name} ${where} ${op === 'enter' ? '입고' : '출고'} 중 — ${area || '차량 동선'} 접근 금지`);
    }
  }
  return out;
}
function renderEquip(list) {
  for (const e of list || []) {
    const [txt, col] = EQUIP_STATE[e.state] || [e.state, '#5b6b82'];
    const badge = document.querySelector(`[data-eqs="${e.equipment_id}"]`); if (!badge) continue;
    badge.textContent = txt; badge.style.color = col; badge.style.background = `${col}1a`;
    document.querySelector(`[data-eqp="${e.equipment_id}"]`).textContent =
      (POS_LABEL[e.position] || e.position || '-');
    const detail = [e.command, e.state === 1 ? e.phase : e.message].filter(Boolean).join(' · ');
    document.querySelector(`[data-eqm="${e.equipment_id}"]`).textContent = detail;
    document.querySelectorAll(`#eq-${e.equipment_id} button:not(.stop)`).forEach((b) => { b.disabled = e.state === 1 || e.state === 3; b.style.opacity = b.disabled ? 0.45 : 1; });
  }
}
function renderBays(bays) {
  const need = !!((cfg.locations.scenario || {}).require_vehicle);
  for (const b of bays || []) {
    const el = document.querySelector(`[data-bay="${b.workplace}"]`); if (!el) continue;
    const [txt, col] = BAY_STATE[b.state] || [b.state, '#5b6b82'];
    const car = b.vehicle_id ? (((cfg.equipment || {})[b.vehicle_id] || {}).label || b.vehicle_id) : '';
    el.innerHTML = `<i style="color:${col}">${esc(car || txt)}</i>${b.lift_position && b.lift_position !== 'lowered' ? ` · 리프트 ${esc(POS_LABEL[b.lift_position] || b.lift_position)}` : ''}`;
    const btn = el.closest('button');
    btn.disabled = need && b.state !== 1 && b.state !== 2;
    btn.title = btn.disabled ? '차량이 들어와 있어야 작업 요청 가능' : '';
    btn.style.opacity = btn.disabled ? 0.45 : 1;
  }
}
function wpLabel(w) { const m = w.match(/(\d+)/); return m ? `정비구역 ${m[1]}` : w; }
function markSeg() {
  document.querySelectorAll('#wpSeg button').forEach((b) => b.classList.toggle('sel', b.dataset.wp === ui.workplace));
  document.querySelectorAll('#sumRobots button').forEach((b) => b.classList.toggle('sel', b.dataset.r === ui.summonRobot));
}

// ── 맵 (locations.yaml 좌표 → SVG)
let mapT = null;
function drawMapBase() {
  // cfg.map(web.launch 가 map_layout.build() 로 생성) 이 있으면 RMF lane · 구역까지, 없으면 장소만
  const M = cfg.map || { points: Object.fromEntries(Object.entries(cfg.locations.locations).map(([n, p]) => [n, [p.x, p.y]])), kind: {}, edges: [], zones: {}, zone_edges: {} };
  const P = Object.values(M.points), pad = 1.5;
  const [bx0, by0, bx1, by1] = M.bounds || [Math.min(...P.map((p) => p[0])), Math.min(...P.map((p) => p[1])), Math.max(...P.map((p) => p[0])), Math.max(...P.map((p) => p[1]))];
  const minX = bx0 - pad, maxX = bx1 + pad, minY = by0 - pad, maxY = by1 + pad;
  const W = 100, H = Math.max(40, W * (maxY - minY) / (maxX - minX));
  mapT = { minX, maxY, s: W / (maxX - minX), W, H };
  $('map').setAttribute('viewBox', `0 0 ${W} ${H.toFixed(1)}`);
  const parts = [];
  for (const [z, c] of Object.entries(M.zones || {})) {
    if (!c.rect) continue;
    const [ax, ay] = toMap(c.rect[0], c.rect[1]), [bx, by] = toMap(c.rect[2], c.rect[3]);
    parts.push(`<g class="zone" id="zone-${esc(z)}"><rect x="${Math.min(ax, bx)}" y="${Math.min(ay, by)}" width="${Math.abs(bx - ax)}" height="${Math.abs(by - ay)}" rx="0.8"/>`
      + `<text x="${Math.min(ax, bx) + 0.6}" y="${Math.min(ay, by) + 2.2}">${esc(c.label)}</text></g>`);
  }
  (M.edges || []).forEach(([a, b], k) => {
    const [x1, y1] = toMap(...M.points[a]), [x2, y2] = toMap(...M.points[b]);
    const one = (M.oneway || []).includes(k);                  // 일방통행 a → b
    parts.push(`<line class="lane${one ? ' one' : ''}" id="lane-${k}" x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}"/>`);
    if (one) parts.push(`<polyline class="lane one" points="${x1},${y1} ${(x1 + x2) / 2},${(y1 + y2) / 2} ${x2},${y2}" fill="none" marker-mid="url(#arw)" stroke-opacity="0"/>`);
  });
  const waits = new Set(Object.values(cfg.locations.locations).map((p) => p.wait).filter(Boolean));
  Object.values(cfg.locations.workplaces || {}).forEach((w) => (w.park || []).forEach((p) => waits.add(p)));
  for (const [name, [px, py]] of Object.entries(M.points)) {
    const [x, y] = toMap(px, py), kind = M.kind[name] || (name.startsWith('charge') ? 'charge' : name.includes('tray') ? 'tray' : 'place');
    if (kind === 'transit') continue;
    if (waits.has(name) || ['wait', 'park', 'stage'].includes(kind)) {
      parts.push(`<circle cx="${x}" cy="${y}" r="0.8" fill="#fff" stroke="#9fb0c8" stroke-dasharray="0.5 0.4" stroke-width="0.25"/>`);
      continue;
    }
    const col = { charge: ['#eef8f1', '#1e8a4c'], tray: ['#fffdf5', '#d29a00'], refuge: ['#fff1e0', '#d97706'] }[kind] || ['#e6edf7', '#1f5fbf'];
    parts.push(`<circle id="loc-${esc(name)}" cx="${x}" cy="${y}" r="1.3" fill="${col[0]}" stroke="${col[1]}" stroke-width="0.35"/>`);
    parts.push(`<text class="pl" x="${x}" y="${y + 3}" text-anchor="middle">${esc(name)}</text>`);
  }
  const defs = '<defs><marker id="arw" viewBox="0 0 6 6" refX="3" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto"><path d="M0,0 L6,3 L0,6 z" fill="#7a8ca3"/></marker></defs>';
  $('map').innerHTML = `${defs}<g id="base">${parts.join('')}</g><g id="robots"></g>`;
}
function toMap(x, y) { return [+((x - mapT.minX) * mapT.s).toFixed(2), +((mapT.maxY - y) * mapT.s).toFixed(2)]; }

// ── 상태 그리기
function render() {
  const s = status; if (!s) return;
  const robots = s.robots || [], tasks = s.tasks || [], inv = s.inventory || [];
  const active = tasks.filter((t) => t.state < 3 || t.state === 5);
  $('cRobots').innerHTML = `가동 로봇 <b>${robots.filter((r) => ![7, 8, 10].includes(r.state)).length}</b> / ${robots.length}`;
  $('cTasks').innerHTML = `진행 작업 <b>${active.length}</b>`;
  const low = inv.filter((i) => i.count <= i.min_count);
  $('cStock').hidden = !low.length; $('cStock').textContent = `재고 경고 ${low.length}`;
  renderOps(s);
  $('estop').classList.toggle('on', !!s.estop); $('estop').textContent = s.estop ? '비상정지 해제' : '비상정지';
  $('estopBanner').style.display = s.estop ? 'block' : 'none';
  const moving = moveBanner(s.equipment);
  $('moveBanner').innerHTML = moving.map((t) => `<div>${esc(t)}</div>`).join('');
  $('moveBanner').style.display = moving.length ? 'block' : 'none';

  // 로봇
  $('robotList').innerHTML = robots.map((r) => {
    const [txt, col] = ROBOT_STATE[r.state] || [r.state, '#5b6b82'];
    const label = (cfg.robots[r.robot_id] || {}).label || r.robot_id;
    const hardware = cfg.robots[r.robot_id]?.hardware;
    const bat = Math.round(r.battery), batCol = bat < 40 ? '#d9822b' : '#1e8a4c';
    const where = r.task_id ? `${r.task_id} · ${r.location}` : r.location;
    return `<div class="robot"><div class="av" style="background:${col}">${esc(label)}</div><div class="b">
      <div class="t"><b>${esc(hardware ? `${r.robot_id} · ${hardware}` : r.robot_id)}</b><span class="badge" style="color:${col};background:${col}1a">${txt}</span></div>
      <div class="d">${esc(where)}${bat < 40 && !r.task_id ? ' · 자동 배정 제외' : ''}</div>
      ${r.control ? `<div class="d ctl"><span class="pill ${r.control === 'NAVIGATION' ? '' : 'on'}">${esc(CTL_LABEL[r.control] || r.control)}</span>${r.role ? ` <span class="pill">${esc(r.role)}</span>` : ''}</div>` : ''}
      <div style="display:flex;align-items:center;gap:8px"><div class="bar"><i style="width:${bat}%;background:${batCol}"></i></div><b style="font-size:12px">${bat}%</b></div>
    </div></div>`;
  }).join('');
  const free = new Set(robots.filter((r) => !r.task_id && [0, 5, 7].includes(r.state)).map((r) => r.robot_id));
  document.querySelectorAll('#sumRobots button').forEach((b) => { b.disabled = !free.has(b.dataset.r); b.style.opacity = b.disabled ? 0.4 : 1; });

  // 맵 위 로봇
  $('robots').innerHTML = robots.map((r) => {
    const [x, y] = toMap(r.x, r.y), col = (ROBOT_STATE[r.state] || [])[1] || '#5b6b82';
    const label = (cfg.robots[r.robot_id] || {}).label || r.robot_id;
    return `<g><circle cx="${x}" cy="${y}" r="2.4" fill="${col}" stroke="#fff" stroke-width="0.5"/>
      <text x="${x}" y="${y + 0.9}" text-anchor="middle" font-size="2.4" font-weight="900" fill="#fff">${esc(label)}</text></g>`;
  }).join('');
  const occ = new Map((s.locations || []).filter((l) => l.robot_id).map((l) => [l.name, l.robot_id]));
  document.querySelectorAll('#base [id^="loc-"]').forEach((el) => el.setAttribute('stroke-width', occ.has(el.id.slice(4)) ? '0.8' : '0.35'));
  const locked = new Set((s.zone_locks || []).map((z) => String(z).split('=')[0]));
  const closed = new Set([...locked].flatMap((z) => ((cfg.map || {}).zone_edges || {})[z] || []));
  document.querySelectorAll('#base .lane').forEach((el) => el.classList.toggle('closed', closed.has(+el.id.slice(5))));
  document.querySelectorAll('#base .zone').forEach((el) => el.classList.toggle('locked', locked.has(el.id.slice(5))));

  // 작업
  tasks.forEach((t) => { if (t.state === 2) seenAssist.add(t.task_id); });
  $('taskSummary').textContent = `성공 ${s.tasks_success ?? 0} · 실패 ${s.tasks_failed ?? 0}`;
  const recoveryByTask = new Map();
  for (const entry of s.operator_recoveries || []) {
    const entries = recoveryByTask.get(entry.task_id) || [];
    entries.push(entry);
    recoveryByTask.set(entry.task_id, entries);
  }
  const taskRows = [...tasks].reverse();
  taskRows.sort((a, b) => Number(recoveryByTask.has(b.task_id)) - Number(recoveryByTask.has(a.task_id)));
  $('taskList').innerHTML = taskRows.slice(0, Math.max(8, recoveryByTask.size)).map((t) => {
    const [txt, fg, bg] = TASK_STATE[t.state] || [t.state, '#5b6b82', '#eef2f7'];
    const items = (t.items || []).map((i) => (cfg.locations.items[i.item] || {}).name || i.item).join(', ');
    const p = progIndex(t);
    const btns = (t.state === 2 ? `<button class="dark" data-act="done" data-id="${esc(t.task_id)}" type="button">정비 완료 → 회수</button>` : '')
      + (t.state < 3 || t.state === 5 ? `<button class="ghost" data-act="cancel" data-id="${esc(t.task_id)}" type="button">취소</button>` : '');
    const recovery = (recoveryByTask.get(t.task_id) || []).map((entry) =>
      `<div class="step"><b>작업자 확인이 필요합니다</b> · ${esc(entry.robot_id)} · ${esc(entry.stage)} · ${esc(entry.reason)}</div>`
    ).join('');
    return `<div class="task ${t.state === 2 ? 'assist' : ''} ${t.state >= 3 && t.state !== 5 ? 'done' : ''}">
      <div class="top"><b style="font-size:15px;color:var(--ink)">${esc(t.task_id)}</b>
        <span class="badge" style="color:${fg};background:${bg}">${txt}</span>
        <span>${esc(wpLabel(t.workplace))} · ${esc(items)}</span><span class="r">${btns}</span></div>
      <div class="prog">${PROG.map((_, i) => `<div class="${i < p ? 'on' : i === p ? 'cur' : ''}"></div>`).join('')}</div>
      <div class="progl">${PROG.map((n, i) => `<span style="${i === p ? 'color:#1a54a8;font-weight:700' : ''}">${n}</span>`).join('')}</div>
      <div class="step">${esc(t.step)} · 로봇 ${esc((t.robots || []).join(', ') || '-')}</div>${recovery}</div>`;
  }).join('') || '<div class="step">아직 작업이 없어요</div>';

  // 재고
  $('invTable').innerHTML = '<span class="h">품목</span><span class="h">위치</span><span class="h">수량</span><span class="h"></span>'
    + inv.map((i) => {
      const lowc = i.count <= i.min_count ? 'color:#c8362f' : '';
      return `<b>${esc((cfg.locations.items[i.item] || {}).name || i.item)}</b><span>${esc(i.location)}</span>
        <b style="${lowc}">${i.count}</b><span class="pm"><button type="button" aria-label="${esc(i.item)} 출고" data-item="${esc(i.item)}" data-d="-1">−</button><button type="button" aria-label="${esc(i.item)} 입고" data-item="${esc(i.item)}" data-d="1">+</button></span>`;
    }).join('');
  inv.forEach((i) => { const el = document.querySelector(`[data-stock="${i.item}"]`); if (el) el.textContent = `재고 ${i.count}`; });

  renderEquip(s.equipment);
  renderBays(s.bays);

  // 통계 · 알림
  $('stats').innerHTML = `<div><b>${s.tasks_done ?? 0}</b>끝난 작업</div><div><b>${Math.round((s.success_rate || 0) * 100)}%</b>성공률</div>`
    + `<div><b>${s.tasks_failed ?? 0}</b>실패</div><div><b>${Math.round(s.avg_task_sec || 0)}s</b>평균 소요</div>`;
  renderEvents();
}
// 로그: 최근 많은 이벤트 · 수준/로봇/구분 필터 · 일시정지(스크롤 위치 유지)
function renderEvents() {
  if (!status) return;
  evAdd(status.events);
  if ($('fPause').checked) return;
  const evs = evLog.rows;
  const fill = (id, label, vals) => {
    const sel = $(id), cur = sel.value, ex = new Set([...sel.options].map((o) => o.value));
    vals.filter((v) => v && !ex.has(v)).forEach((v) => sel.add(new Option(v, v)));
    sel.value = cur;
  };
  fill('fRobot', '', [...new Set(evs.map((e) => e.robot_id))].sort());
  fill('fCat', '', [...new Set(evs.map((e) => e.category))].sort());
  const lv = $('fLevel').value, rb = $('fRobot').value, ct = $('fCat').value, q = $('fText').value.trim().toLowerCase();
  const rows = [...evs].reverse().filter((e) => (!lv || (LEVEL_RANK[e.level] ?? 0) >= LEVEL_RANK[lv])
    && (!rb || e.robot_id === rb) && (!ct || e.category === ct)
    && (!q || e.message.toLowerCase().includes(q) || (e.task_id || '').toLowerCase().includes(q)));
  $('evCount').textContent = `${rows.length} / ${evs.length}건`;
  $('events').innerHTML = rows.map((e) => {
    const tm = hms(new Date(e.stamp * 1000));
    const tag = [e.robot_id, e.task_id].filter(Boolean).join(' ');
    return `<div class="${esc(e.level)}"><span class="tm">${tm}</span> ${e.category ? `<span class="cat">[${esc(e.category)}]</span> ` : ''}${esc(tag)} ${esc(e.message)}</div>`;
  }).join('');
}
// 운영 명령 활성 · 세션 · 대기열 · 제어권 · 협동 · 대피 · 구역 잠금 · 기능 준비
function renderOps(s) {
  const caps = Object.fromEntries((s.capabilities || []).map((c) => [c.name, c]));
  const unsupported = [];
  document.querySelectorAll('#cmdBtns button').forEach((b) => {
    const need = OPS_BTN[+b.dataset.i][3];
    if (need === 'feature.cleanup') {
      const [ok, why] = cleanupButtonState(caps, s.sessions, ui.workplace);
      b.disabled = !ok; b.title = why;
    } else {
      const c = need && caps[need];
      b.disabled = !!(c && !c.enabled); b.title = b.disabled ? `준비 안 됨 (${need})` : (c?.reason || '');
    }
    if (b.disabled) unsupported.push(OPS_BTN[+b.dataset.i][0]);
  });
  $('cmdWp').textContent = wpLabel(ui.workplace);
  $('cmdHint').textContent = unsupported.length ? `비활성 명령: ${[...new Set(unsupported)].join(', ')}` : '모든 기능 사용 가능';
  applyItemGates(caps);
  const sess = (s.sessions || []).map((x) => `<div class="sess"><div class="t"><b>${esc(wpLabel(x.workplace))}</b>`
    + `<span class="badge" style="color:#1f5fbf;background:#1f5fbf1a">${esc(x.state)}</span>${x.maintenance_done ? '<span class="badge" style="color:#1e8a4c;background:#1e8a4c1a">정비 완료</span>' : ''}</div>`
    + `<div class="d">로봇 ${esc((x.robots || []).join(', ') || '-')}${(x.handoffs || []).length ? ` · 인계 ${esc(x.handoffs.map((h) => (cfg.locations.items[h] || {}).name || h).join(', '))}` : ''}</div></div>`);
  const que = (s.queue || []).map((q) => `<div class="sess q"><div class="t"><b>대기 ${esc(q.task_id)}</b><span class="badge" style="color:#b7791f;background:#b7791f1a">${esc(q.command)} · ${esc(wpLabel(q.workplace))}</span></div><div class="d">${esc(q.reason)}</div></div>`);
  $('sessions').innerHTML = [...sess, ...que].join('') || '<div class="off">세션 · 대기열 없음</div>';
  const pills = (list, cls) => (list || []).length ? list.map((x) => `<span class="pill ${cls}">${esc(x)}</span>`).join(' ') : '<span class="off">없음</span>';
  const prov = (s.locations || []).filter((l) => l.provisional).map((l) => l.name);
  const bad = Object.values(caps).filter((c) => !c.enabled).map((c) => c.name);
  $('opsState').innerHTML = [
    ['협동', pills(s.coop_pairs, 'on')], ['대피', pills(s.evacuations, 'warn')], ['구역 잠금', pills(s.zone_locks, 'on')],
    ['미준비 기능', pills(bad, '')], ['임시 좌표', prov.length ? `<span class="off">${esc(prov.join(', '))}</span>` : '<span class="off">없음</span>'],
  ].map(([k, v]) => `<div class="row"><b>${k}</b><div>${v}</div></div>`).join('');
}
function progIndex(t) {
  switch (t.state) {
    case 0: return 0;
    case 1: return seenAssist.has(t.task_id) ? 4 : 1;
    case 2: return 2;
    case 5: return 3;
    case 3: return 6;
    default: return seenAssist.has(t.task_id) ? 4 : 1;
  }
}

// ── 데모 (ROS 없이 화면 확인용)
const DEMO_CFG = {
  cctv: { cameras: [
    { id: 'CCTV_01', label: '좌측 상단 · 재고창고 / 범퍼' },
    { id: 'CCTV_02', label: '좌측 하단 · 충전소 / 정비구역 1' },
    { id: 'CCTV_03', label: '우측 하단 · 판매선반 / 공구정리대 / 정비구역 2' },
    { id: 'CCTV_04', label: '우측 상단 · 폐기물저장소' },
  ] },
  ws_port: 9090,
  robots: { robot1: { label: 'A', home: 'charge_A', hardware: 'gripper' }, robot2: { label: 'B', home: 'charge_B', hardware: 'gripper' }, robot3: { label: 'C', home: 'charge_C', hardware: 'suction' } },
  locations: {
    locations: {
      stock: { x: -8, y: 4, yaw: 0, wait: 'stock_wait' }, stock_wait: { x: -6, y: 1.5, yaw: 0 },
      tool_rack: { x: -8, y: -4, yaw: 0, wait: 'tool_rack_wait' }, tool_rack_wait: { x: -6, y: -1.5, yaw: 0 },
      waste: { x: 8, y: -6, yaw: 0, wait: 'waste_wait' }, waste_wait: { x: 6, y: -3.5, yaw: 0 },
      lift_1_tray: { x: 1, y: 3, yaw: 0, wait: 'lift_1_wait' }, lift_1_wait: { x: 1, y: 0.8, yaw: 0 },
      lift_2_tray: { x: 6, y: 3, yaw: 0, wait: 'lift_2_wait' }, lift_2_wait: { x: 6, y: 0.8, yaw: 0 },
      charge_A: { x: -2, y: -6, yaw: 0 }, charge_B: { x: 0, y: -6, yaw: 0 }, charge_C: { x: 2, y: -6, yaw: 0 }, charge_D: { x: 4, y: -6, yaw: 0 },
    },
    workplaces: { lift_1: { tray: 'lift_1_tray', lift: 'lift_1' }, lift_2: { tray: 'lift_2_tray', lift: 'lift_2' } },
    scenario: { after_deliver: 'stay', require_vehicle: false },
    zones: { vehicle_entrance: { label: '차량 출입구' }, vehicle_route_lift1: { label: '정비구역 1 차량 경로' }, vehicle_route_lift2: { label: '정비구역 2 차량 경로' }, lane_lift_1: { label: '정비구역 1 진입로' }, lane_lift_2: { label: '정비구역 2 진입로' } },
    items: {
      toolbox_A: { name: '공구상자 A', pick_from: 'tool_rack', requires: 'gripper', supply_skill: 'rack_pick' },
      toolbox_B: { name: '공구상자 B', pick_from: 'tool_rack', requires: 'gripper', supply_skill: 'rack_pick' },
      bulb_box: { name: '전구박스', pick_from: 'retail_shelf', requires: 'gripper', supply_skill: 'shelf_search_pick' },
      engine_oil: { name: '엔진오일통', pick_from: 'retail_shelf', requires: 'gripper', supply_skill: 'shelf_search_pick' },
      washer_fluid: { name: '워셔액통', pick_from: 'retail_shelf', requires: 'gripper', supply_skill: 'shelf_search_pick' },
      stock_box_s: { name: '재고박스 소', pick_from: 'stock', requires: 'suction', supply_skill: 'stock_pick' },
      stock_box_l: { name: '재고박스 대', pick_from: 'stock', requires: 'suction', supply_skill: 'stock_pick' },
      front_bumper: { name: '앞 범퍼', pick_from: 'bumper_stock', requires: 'gripper', supply_skill: 'coop_transport' },
    },
  },
  equipment: {
    lift_1: { label: '리프트 1', kind: 'lift', ops: { raise: [], lower: [] } },
    lift_2: { label: '리프트 2', kind: 'lift', ops: { raise: [], lower: [] } },
    car_1: { label: '차량 1', kind: 'vehicle', ops: { enter: ['lift_1', 'lift_2'], exit: ['parking_1', 'parking_2'] } },
    car_2: { label: '차량 2', kind: 'vehicle', ops: { enter: ['lift_1', 'lift_2'], exit: ['parking_1', 'parking_2'] } },
  },
  routes: { vehicle: { lift_1: ['vehicle_entrance', 'vehicle_route_lift1', 'lane_lift_1'], lift_2: ['vehicle_entrance', 'vehicle_route_lift2', 'lane_lift_2'] } },
};
// 데모 지도: 실제는 web.launch 가 map_layout.build() 로 config.json 에 넣는다
DEMO_CFG.map = (() => {
  const L = DEMO_CFG.locations.locations, points = Object.fromEntries(Object.entries(L).map(([n, p]) => [n, [p.x, p.y]]));
  Object.assign(points, { t_w: [-6, 0], t_c: [0, 0], t_e: [6, 0], refuge_east: [9, 0] });
  const kind = { t_w: 'transit', t_c: 'transit', t_e: 'transit', refuge_east: 'refuge' };
  const edges = [['t_w', 't_c'], ['t_c', 't_e'], ['t_e', 'refuge_east'], ['t_w', 'stock_wait'], ['stock_wait', 'stock'], ['t_w', 'tool_rack_wait'],
    ['tool_rack_wait', 'tool_rack'], ['t_c', 'lift_1_wait'], ['lift_1_wait', 'lift_1_tray'], ['t_e', 'lift_2_wait'], ['lift_2_wait', 'lift_2_tray'],
    ['t_e', 'waste_wait'], ['waste_wait', 'waste'], ['t_c', 'charge_B'], ['charge_A', 'charge_B'], ['charge_B', 'charge_C'], ['charge_C', 'charge_D']];
  return { points, kind, edges, zones: { lane_lift_2: { label: '정비구역 2 진입로', rect: [4.5, 1.2, 7.5, 4.5] }, lane_lift_1: { label: '정비구역 1 진입로', rect: [-0.5, 1.2, 2.5, 4.5] } },
    zone_edges: { lane_lift_2: [9, 10], lane_lift_1: [7, 8] }, bounds: [-8, -6, 9, 4] };
})();
function demoLoop() {
  setConn(true);
  const now = Date.now() / 1000;
  status = {
    estop: false,
    robots: [
      { robot_id: 'robot1', state: 1, battery: 82, x: -5.5, y: 2.6, location: 'stock_wait', task_id: 'T012', control: 'NAVIGATION', role: 'carrier' },
      { robot_id: 'robot2', state: 3, battery: 64, x: -8, y: -4, location: 'tool_rack', task_id: 'T013', control: 'MANIPULATION', role: 'carrier' },
      { robot_id: 'robot3', state: 0, battery: 37, x: 2, y: -6, location: 'charge_C', task_id: '', control: 'NAVIGATION', role: '' }],
    tasks: [
      { task_id: 'T011', state: 3, workplace: 'lift_1', items: [{ item: 'toolbox_A' }], robots: ['robot1'], step: '완료' },
      { task_id: 'T012', state: 1, workplace: 'lift_1', items: [{ item: 'engine_oil' }], robots: ['robot1'], step: '판매대 탐색 위치로 이동' },
      { task_id: 'T013', state: 1, workplace: 'lift_2', items: [{ item: 'toolbox_B' }], robots: ['robot2'], step: 'rack_pick · 공구상자 B 집기' },
      { task_id: 'T010', state: 2, workplace: 'lift_2', items: [{ item: 'washer_fluid' }], robots: ['robot1'], step: '작업자 정비 중 (로봇 작업장 대기)' }],
    locations: [{ name: 'tool_rack', robot_id: 'robot2' }, { name: 'retail_shelf', robot_id: '', provisional: true }, { name: 'bumper_stock', robot_id: '', provisional: true }],
    inventory: [
      { item: 'toolbox_A', location: 'tool_rack', count: 1, min_count: 1 }, { item: 'toolbox_B', location: 'tool_rack', count: 2, min_count: 1 },
      { item: 'bulb_box', location: 'retail_shelf', count: 20, min_count: 3 }, { item: 'engine_oil', location: 'retail_shelf', count: 19, min_count: 3 },
      { item: 'washer_fluid', location: 'retail_shelf', count: 19, min_count: 3 }, { item: 'stock_box_s', location: 'stock', count: 20, min_count: 3 },
      { item: 'stock_box_l', location: 'stock', count: 2, min_count: 3 }, { item: 'front_bumper', location: 'bumper_stock', count: 3, min_count: 1 }],
    events: [
      { stamp: now - 70, level: 'info', robot_id: '', task_id: 'T012', category: 'task', message: '작업 접수 · engine_oil → robot1' },
      { stamp: now - 60, level: 'info', robot_id: 'robot1', task_id: 'T012', category: 'rmf', message: 'RMF 요청 발행 · retail_shelf_search_start' },
      { stamp: now - 50, level: 'warn', robot_id: 'robot2', task_id: 'T013', category: 'rmf', message: '교통 대기 · robot1 통과 후 진행' },
      { stamp: now - 40, level: 'info', robot_id: 'robot2', task_id: 'T013', category: 'control', message: '제어권 NAVIGATION → MANIPULATION' },
      { stamp: now - 30, level: 'warn', robot_id: 'robot3', task_id: '', category: 'inventory', message: '배터리 37% · 자동 배정 기준(40%) 미만' },
      { stamp: now - 20, level: 'error', robot_id: '', task_id: '', category: 'zone', message: 'lane closure ACK 시간 초과 · 차량 입고 보류' }],
    tasks_done: 11, tasks_success: 10, tasks_failed: 1, success_rate: 0.91, avg_task_sec: 212,
    equipment: [
      { equipment_id: 'lift_1', state: 0, position: 'raised', command: '', phase: '', message: '' },
      { equipment_id: 'lift_2', state: 0, position: 'lowered', command: '', phase: '', message: '' },
      { equipment_id: 'car_1', state: 0, position: 'lift_1', command: 'enter lift_1', phase: '', message: '' },
      { equipment_id: 'car_2', state: 1, position: 'parking_1', command: 'enter lift_2', phase: 'RUNNING', message: '' }],
    bays: [
      { workplace: 'lift_1', state: 2, lift_id: 'lift_1', lift_position: 'raised', vehicle_id: 'car_1', task_id: 'T012' },
      { workplace: 'lift_2', state: 3, lift_id: 'lift_2', lift_position: 'lowered', vehicle_id: 'car_2', task_id: '' }],
    sessions: [{ workplace: 'lift_1', state: 'ACTIVE', maintenance_done: false, robots: ['robot1'], handoffs: ['toolbox_A'] }],
    queue: [{ task_id: 'T014', command: 'REQUEST', workplace: 'lift_2', reason: 'suction 로봇 배터리 부족 → 충전 후 배정' }],
    capabilities: [{ name: 'feature.assist', enabled: false }, { name: 'feature.bumper_dispose', enabled: false }, { name: 'feature.cleanup', enabled: true }],
    zone_locks: ['vehicle_entrance=car_2', 'lane_lift_2=car_2'], evacuations: ['robot1: lift_2_wait → refuge_east (T012)'], coop_pairs: [],
  };
  render();
}

main();
