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
  ['양보 중', '#b7791f'], ['연결 없음', '#5b6b82']];
const TASK_STATE = [
  ['접수', '#5b6b82', '#eef2f7'], ['진행 중', '#1a54a8', '#e6effc'], ['정비 중', '#8a5a00', '#fff0c2'],
  ['완료', '#1e6b3f', '#e4f5ea'], ['실패', '#a3312a', '#fde8e6'], ['로봇 배정 대기', '#8a5a00', '#fff0c2'],
  ['취소', '#5b6b82', '#eef2f7']];
const PROG = ['접수', '운반', '정비 중', '회수 배정', '회수', '완료'];
const EQUIP_STATE = [['대기', '#1e8a4c'], ['동작 중', '#1f5fbf'], ['실패', '#c8362f'], ['연결 없음', '#5b6b82']];
const OP_LABEL = { raise: '올리기', lower: '내리기', goto: '부르기', pick: '꺼내기', place: '내려놓기', home: '복귀', enter: '입고', exit: '출고' };
const BAY_STATE = [['공실', '#5b6b82'], ['만실 · 대기', '#1e8a4c'], ['만실 · 정비 중', '#8a5a00'], ['입출고 중', '#1f5fbf']];
const POS_LABEL = { lowered: '내려감', raised: '올라감', moving: '움직이는 중', unknown: '확인 필요',
  tire_rack: '타이어 랙', handoff: '전달 구역', forklift_home: '지게차 대기',
  parking_1: '주차 1', parking_2: '주차 2', lift_1: '정비구역 1', lift_2: '정비구역 2' };

let cfg = null, ros = null, status = null;
const ui = { workplace: null, items: {}, summonRobot: null };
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
  work: ['/work/request_idempotent', 'repair_interfaces/srv/IdempotentWorkRequest'],
  done: ['/work/done', 'repair_interfaces/srv/WorkDone'],
  cancel: ['/work/cancel', 'repair_interfaces/srv/TaskCancel'],
  summon: ['/robot/summon', 'repair_interfaces/srv/Summon'],
  stock: ['/inventory/adjust', 'repair_interfaces/srv/InventoryAdjust'],
  estop: ['/control/estop', 'std_srvs/srv/SetBool'],
  equip: ['/equipment/command', 'repair_interfaces/srv/EquipmentCommand'],
};
function call(key, req) {
  if (DEMO) { toast(`[demo] ${key} ${JSON.stringify(req)}`); return; }
  if (!ros || !ros.isConnected) { toast('관제 연결 안 됨'); return; }
  let pendingKey;
  if (key === 'work') {
    pendingKey = 'repair.pending_work:' + JSON.stringify(req);
    try {
      const requestId = localStorage.getItem(pendingKey) ||
        Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, '0')).join('');
      localStorage.setItem(pendingKey, requestId);
      req = { ...req, request_id: requestId };
    } catch (error) {
      toast('작업 요청 키를 저장할 수 없음');
      return;
    }
  }
  const [name, type] = SRV[key];
  new ROSLIB.Service({ ros, name, serviceType: type }).callService(
    new ROSLIB.ServiceRequest(req),
    (res) => {
      if (pendingKey) {
        try {
          if (localStorage.getItem(pendingKey) === req.request_id) localStorage.removeItem(pendingKey);
        } catch (error) {
          toast('작업 응답 키 정리 실패');
          return;
        }
      }
      (key === 'equip' && res.accepted === false ? popup : toast)(res.message || (res.success ? '완료' : '응답'));
    },
    (err) => toast(`오류: ${err}`));
}

// ── 시작
async function main() {
  try { cfg = await (await fetch('config.json', { cache: 'no-store' })).json(); }
  catch (e) { cfg = DEMO_CFG; }
  buildForms();
  const tick = () => { $('clock').textContent = hms(new Date()).slice(0, 5); };
  tick(); setInterval(tick, 1000);
  if (DEMO) { demoLoop(); return; }
  connect();
}

function connect() {
  const url = `ws://${location.hostname || 'localhost'}:${cfg.ws_port || 9090}`;
  ros = new ROSLIB.Ros({ url });
  ros.on('connection', () => setConn(true));
  ros.on('close', () => { setConn(false); setTimeout(connect, 2000); });
  ros.on('error', () => setConn(false));
  new ROSLIB.Topic({ ros, name: '/control/status', messageType: 'repair_interfaces/msg/SystemStatus', throttle_rate: 300 })
    .subscribe((m) => { status = m; render(); });
}
function setConn(ok) {
  $('conn').className = 'chip ' + (ok ? 'ok' : 'bad');
  $('conn').innerHTML = ok ? '<b>●</b> 관제 연결됨' : '<b>●</b> 연결 끊김 · 재시도 중';
}

// ── 고정 폼 (config 기반)
function buildForms() {
  const wps = Object.keys(cfg.locations.workplaces);
  ui.workplace = wps[0];
  $('wpSeg').innerHTML = wps.map((w) => `<button type="button" data-wp="${esc(w)}">${esc(wpLabel(w))}<span class="bay" data-bay="${esc(w)}"></span></button>`).join('');
  $('wpSeg').onclick = (e) => { const b = e.target.closest('button'); if (b) { ui.workplace = b.dataset.wp; markSeg(); } };

  const robots = Object.keys(cfg.robots);
  const items = Object.entries(cfg.locations.items).filter(([, c]) => c.pick_from !== 'workplace');
  $('itemList').innerHTML = items.map(([id, c]) => `
    <label class="item" data-item="${esc(id)}">
      <input type="checkbox" value="${esc(id)}">
      <span class="n">${esc(c.name || id)}</span>
      <span class="s" data-stock="${esc(id)}">${esc(c.pick_from)}</span>
      <select aria-label="${esc(c.name || id)} 로봇" data-robot="${esc(id)}">
        <option value="">자동</option>${robots.map((r) => `<option value="${r}">${esc(cfg.robots[r].label || r)}</option>`).join('')}
      </select>
    </label>`).join('');
  $('itemList').onchange = (e) => { const l = e.target.closest('.item'); if (l) l.classList.toggle('sel', l.querySelector('input').checked); };

  $('sumRobots').innerHTML = robots.map((r) => `<button type="button" data-r="${r}">${esc(cfg.robots[r].label || r)}</button>`).join('');
  $('sumRobots').onclick = (e) => { const b = e.target.closest('button'); if (b) { ui.summonRobot = b.dataset.r; markSeg(); } };
  $('sumLoc').innerHTML = Object.keys(cfg.locations.locations).map((l) => `<option value="${esc(l)}">${esc(l)}</option>`).join('');
  markSeg();

  $('btnRequest').onclick = () => {
    const checked = [...document.querySelectorAll('#itemList input:checked')].map((i) => i.value);
    if (!checked.length) { toast('품목을 선택하세요'); return; }
    call('work', {
      items: checked.map((item) => ({ item, count: 1 })),
      workplace: ui.workplace,
      robot_ids: checked.map((i) => document.querySelector(`select[data-robot="${i}"]`).value),
    });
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
      return `${own}<button type="button" data-eq="${esc(id)}" data-op="${esc(op)}" data-need="${(ops[op] || []).length ? 1 : 0}">${esc(OP_LABEL[op] || op)}</button>`;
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
// 차량 · 지게차가 움직이는 동안 상단 경고 띠 (사람 · 로봇 모두 동선에서 비켜야 함)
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
    } else if (c.kind === 'forklift') {
      const what = OP_LABEL[op] || op || '이동';
      out.push(`🚜 ${name} ${what}${target ? `(${target})` : ''} 중 — ${zl(routes.forklift) || '지게차 구역'} 접근 금지`);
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
      (POS_LABEL[e.position] || e.position || '-') + (e.holding ? ' · 적재' : '');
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
  const L = cfg.locations.locations;
  const xs = Object.values(L).map((p) => p.x), ys = Object.values(L).map((p) => p.y);
  const pad = 1.5, minX = Math.min(...xs) - pad, maxX = Math.max(...xs) + pad, minY = Math.min(...ys) - pad, maxY = Math.max(...ys) + pad;
  const W = 100, H = Math.max(40, W * (maxY - minY) / (maxX - minX));
  mapT = { minX, maxY, s: W / (maxX - minX), W, H };
  $('map').setAttribute('viewBox', `0 0 ${W} ${H.toFixed(1)}`);
  const waits = new Set(Object.values(L).map((p) => p.wait).filter(Boolean));
  Object.values(cfg.locations.workplaces || {}).forEach((w) => (w.park || []).forEach((p) => waits.add(p)));   // 작업장 옆 대기 칸도 점선 원
  const parts = [];
  for (const [name, p] of Object.entries(L)) {
    const [x, y] = toMap(p.x, p.y);
    if (waits.has(name)) {
      parts.push(`<circle cx="${x}" cy="${y}" r="1.1" fill="none" stroke="#9fb0c8" stroke-dasharray="0.6 0.5" stroke-width="0.3"/>`);
      continue;
    }
    const kind = name.startsWith('charge') ? ['#eef8f1', '#b6dcc5', '#1e6b3f'] : name.includes('tray') ? ['#fffdf5', '#f2b705', '#13284a'] : ['#e6edf7', '#c4d3e8', '#13284a'];
    parts.push(`<rect id="loc-${esc(name)}" x="${x - 5}" y="${y - 3}" width="10" height="6" rx="1" fill="${kind[0]}" stroke="${kind[1]}" stroke-width="0.4" ${name.includes('tray') ? 'stroke-dasharray="1 0.6"' : ''}/>`);
    parts.push(`<text x="${x}" y="${y - 3.6}" text-anchor="middle" font-size="2.1" font-weight="700" fill="${kind[2]}">${esc(name)}</text>`);
  }
  $('map').innerHTML = `<g id="base">${parts.join('')}</g><g id="robots"></g>`;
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
  $('estop').classList.toggle('on', !!s.estop); $('estop').textContent = s.estop ? '비상정지 해제' : '비상정지';
  $('estopBanner').style.display = s.estop ? 'block' : 'none';
  const moving = moveBanner(s.equipment);
  $('moveBanner').innerHTML = moving.map((t) => `<div>${esc(t)}</div>`).join('');
  $('moveBanner').style.display = moving.length ? 'block' : 'none';

  // 로봇
  $('robotList').innerHTML = robots.map((r) => {
    const [txt, col] = ROBOT_STATE[r.state] || [r.state, '#5b6b82'];
    const label = (cfg.robots[r.robot_id] || {}).label || r.robot_id;
    const bat = Math.round(r.battery), batCol = bat < 40 ? '#d9822b' : '#1e8a4c';
    const where = r.task_id ? `${r.task_id} · ${r.location}` : r.location;
    return `<div class="robot"><div class="av" style="background:${col}">${esc(label)}</div><div class="b">
      <div class="t"><b>${esc(r.robot_id)}</b><span class="badge" style="color:${col};background:${col}1a">${txt}</span></div>
      <div class="d">${esc(where)}${bat < 40 && !r.task_id ? ' · 자동 배정 제외' : ''}</div>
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
  document.querySelectorAll('#base rect').forEach((rc) => rc.setAttribute('stroke-width', occ.has(rc.id.slice(4)) ? '0.9' : '0.4'));

  // 작업
  tasks.forEach((t) => { if (t.state === 2) seenAssist.add(t.task_id); });
  $('taskSummary').textContent = `성공 ${s.tasks_success ?? 0} · 실패 ${s.tasks_failed ?? 0}`;
  $('taskList').innerHTML = [...tasks].reverse().slice(0, 8).map((t) => {
    const [txt, fg, bg] = TASK_STATE[t.state] || [t.state, '#5b6b82', '#eef2f7'];
    const items = (t.items || []).map((i) => (cfg.locations.items[i.item] || {}).name || i.item).join(', ');
    const p = progIndex(t);
    const btns = (t.state === 2 ? `<button class="dark" data-act="done" data-id="${esc(t.task_id)}" type="button">정비 완료 → 회수</button>` : '')
      + (t.state < 3 || t.state === 5 ? `<button class="ghost" data-act="cancel" data-id="${esc(t.task_id)}" type="button">취소</button>` : '');
    return `<div class="task ${t.state === 2 ? 'assist' : ''} ${t.state >= 3 && t.state !== 5 ? 'done' : ''}">
      <div class="top"><b style="font-size:15px;color:var(--ink)">${esc(t.task_id)}</b>
        <span class="badge" style="color:${fg};background:${bg}">${txt}</span>
        <span>${esc(wpLabel(t.workplace))} · ${esc(items)}</span><span class="r">${btns}</span></div>
      <div class="prog">${PROG.map((_, i) => `<div class="${i < p ? 'on' : i === p ? 'cur' : ''}"></div>`).join('')}</div>
      <div class="progl">${PROG.map((n, i) => `<span style="${i === p ? 'color:#1a54a8;font-weight:700' : ''}">${n}</span>`).join('')}</div>
      <div class="step">${esc(t.step)} · 로봇 ${esc((t.robots || []).join(', ') || '-')}</div></div>`;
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
  $('events').innerHTML = [...(s.events || [])].reverse().map((e) => {
    const tm = hms(new Date(e.stamp * 1000));
    const tag = [e.robot_id, e.task_id].filter(Boolean).join(' ');
    return `<div class="${e.level}"><span class="tm">${tm}</span> ${esc(tag)} ${esc(e.message)}</div>`;
  }).join('');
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
  ws_port: 9090,
  robots: { robot1: { label: 'A', home: 'charge_A' }, robot2: { label: 'B', home: 'charge_B' }, robot3: { label: 'C', home: 'charge_C' }, robot4: { label: 'D', home: 'charge_D' } },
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
    zones: { vehicle_entrance: { label: '차량 출입구' }, lane_lift_1: { label: '정비구역 1 진입로' }, lane_lift_2: { label: '정비구역 2 진입로' }, forklift_area: { label: '지게차 구역' } },
    items: { part_A: { name: '부품A', pick_from: 'stock' }, driver: { name: '드라이버', pick_from: 'tool_rack' }, waste: { name: '폐부품', pick_from: 'workplace' } },
  },
  equipment: {
    lift_1: { label: '리프트 1', kind: 'lift', ops: { raise: [], lower: [] } },
    lift_2: { label: '리프트 2', kind: 'lift', ops: { raise: [], lower: [] } },
    forklift: { label: '지게차', kind: 'forklift', ops: { goto: ['tire_rack', 'handoff', 'forklift_home'], pick: ['tire_rack', 'handoff'], place: ['tire_rack', 'handoff'], home: [] } },
    car_1: { label: '차량 1', kind: 'vehicle', ops: { enter: ['lift_1', 'lift_2'], exit: ['parking_1', 'parking_2'] } },
    car_2: { label: '차량 2', kind: 'vehicle', ops: { enter: ['lift_1', 'lift_2'], exit: ['parking_1', 'parking_2'] } },
  },
  routes: { vehicle: { lift_1: ['vehicle_entrance', 'lane_lift_1'], lift_2: ['vehicle_entrance', 'lane_lift_2'] }, forklift: ['forklift_area'] },
};
function demoLoop() {
  setConn(true);
  const now = Date.now() / 1000;
  status = {
    estop: false,
    robots: [
      { robot_id: 'robot1', state: 1, battery: 92, x: -5.5, y: 2.6, location: 'stock', task_id: 'T003' },
      { robot_id: 'robot2', state: 2, battery: 81, x: -8, y: -4, location: 'tool_rack', task_id: 'T003' },
      { robot_id: 'robot3', state: 5, battery: 64, x: 1, y: 0.8, location: 'lift_1_wait', task_id: 'T004' },
      { robot_id: 'robot4', state: 0, battery: 35, x: 4, y: -6, location: 'charge_D', task_id: '' }],
    tasks: [
      { task_id: 'T001', state: 3, workplace: 'lift_1', items: [{ item: 'part_A' }, { item: 'driver' }], robots: ['robot1', 'robot2', 'robot3'], step: '완료' },
      { task_id: 'T002', state: 2, workplace: 'lift_2', items: [{ item: 'part_A' }], robots: ['robot3'], step: '작업자 정비 중 (로봇 복귀)' },
      { task_id: 'T003', state: 1, workplace: 'lift_1', items: [{ item: 'part_A' }, { item: 'driver' }], robots: ['robot1', 'robot2'], step: 'A: stock(으)로 이동' },
      { task_id: 'T004', state: 1, workplace: 'lift_1', items: [{ item: 'driver' }], robots: ['robot3'], step: 'C: lift_1_tray 사용 중 → 대기' }],
    locations: [{ name: 'stock', robot_id: 'robot1' }, { name: 'tool_rack', robot_id: 'robot2' }, { name: 'lift_1_tray', robot_id: 'robot2' }],
    inventory: [{ item: 'driver', location: 'tool_rack', count: 1, min_count: 1 }, { item: 'part_A', location: 'stock', count: 4, min_count: 2 }],
    events: [
      { stamp: now - 120, level: 'info', robot_id: '', task_id: 'T003', message: 'T003 접수 · part_A→robot1, driver→robot2' },
      { stamp: now - 60, level: 'warn', robot_id: 'robot2', task_id: 'T003', message: 'driver 재시도 1/2' },
      { stamp: now - 20, level: 'info', robot_id: 'robot3', task_id: 'T004', message: 'lift_1_tray 사용 중 (robot2) → 대기' }],
    tasks_done: 6, tasks_success: 5, tasks_failed: 1, success_rate: 0.83, avg_task_sec: 252,
    equipment: [
      { equipment_id: 'lift_1', state: 1, position: 'moving', holding: false, command: 'raise', phase: 'raise', message: '' },
      { equipment_id: 'lift_2', state: 0, position: 'lowered', holding: false, command: '', phase: '', message: '' },
      { equipment_id: 'forklift', state: 0, position: 'handoff', holding: true, command: 'goto handoff', phase: '', message: '' },
      { equipment_id: 'car_1', state: 0, position: 'lift_1', holding: false, command: 'enter lift_1', phase: '', message: '' },
      { equipment_id: 'car_2', state: 1, position: 'parking_1', holding: false, command: 'enter lift_2', phase: 'RUNNING', message: '' }],
    bays: [
      { workplace: 'lift_1', state: 2, lift_id: 'lift_1', lift_position: 'moving', vehicle_id: 'car_1', task_id: 'T003' },
      { workplace: 'lift_2', state: 3, lift_id: 'lift_2', lift_position: 'lowered', vehicle_id: 'car_2', task_id: '' }],
  };
  render();
}

main();
