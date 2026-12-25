'use strict';
const $ = id => document.getElementById(id);
if (location.hash.length > 1) {
  sessionStorage.setItem('d1-key', location.hash.slice(1));
  history.replaceState(null, '', location.pathname);
}
const key = sessionStorage.getItem('d1-key') || '';
// Entering a new fragment on an already open dashboard does not reload the page.
window.addEventListener('hashchange', () => {
  if (location.hash.length > 1) location.reload();
});
const canvas = $('scene'), ctx = canvas.getContext('2d');
let cloud = new Float32Array(), version = -1, data, busy = false, online = false;
let yaw = -.38, pitch = .87, scale = 42, center = [0, 0], autoFit = true, dirty = false;
const colors = ['#4847b8','#2063eb','#008aca','#039cb8','#129569','#a39412','#df8611'];
const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const pressed = id => $(id).getAttribute('aria-pressed') === 'true';

function repaint() {
  if (!dirty) requestAnimationFrame(draw);
  dirty = true;
}
function draw() {
  dirty = false;
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = Math.min(2, devicePixelRatio);
  canvas.width = w * dpr;
  canvas.height = h * dpr;
  ctx.scale(dpr, dpr);
  const cs = Math.cos(yaw), sn = Math.sin(yaw), tilt = Math.sin(pitch), up = Math.cos(pitch);
  function project(x, y, z = 0) {
    x -= center[0];
    y -= center[1];
    return [w/2 + (cs*x - sn*y)*scale, h/2 - ((sn*x + cs*y)*tilt + z*up)*scale];
  }
  function line(a, b) {
    ctx.beginPath();
    ctx.moveTo(...a);
    ctx.lineTo(...b);
    ctx.stroke();
  }
  const unit = Math.pow(2, Math.round(Math.log2(56/scale)));
  $('scale').style.width = (unit*scale) + 'px';
  $('scale').textContent = unit < 1 ? unit*100+' cm' : unit+' m';
  if (pressed('grid')) {
    const span = Math.ceil((w+h)/(scale*unit*tilt));
    for (let i = -span; i <= span; i++) {
      const x = (Math.round(center[0]/unit)+i)*unit, y = (Math.round(center[1]/unit)+i)*unit;
      ctx.strokeStyle = x%(5*unit) === 0 ? '#94aaca82' : '#b8c9df63';
      line(project(x, center[1]-span*unit), project(x, center[1]+span*unit));
      ctx.strokeStyle = y%(5*unit) === 0 ? '#94aaca82' : '#b8c9df63';
      line(project(center[0]-span*unit, y), project(center[0]+span*unit, y));
    }
  }
  const size = clamp(scale*.049, 1.35, 4);
  for (let i = 0; i < cloud.length; i += 3) {
    const z = cloud[i+2], [x,y] = project(cloud[i], cloud[i+1], z);
    if (x < 0 || y < 0 || x > w || y > h) continue;
    ctx.fillStyle = colors[clamp(Math.floor((z+1)*2), 0, colors.length-1)];
    ctx.fillRect(x, y, size, size);
  }
  const path = preview()?.path || [];
  if (path.length) {
    ctx.beginPath();
    for (const p of path) ctx.lineTo(...project(...p));
    ctx.lineJoin = 'round';
    ctx.strokeStyle = '#ffffffcc';
    ctx.lineWidth = 5;
    ctx.stroke();
    ctx.strokeStyle = '#ef6633';
    ctx.lineWidth = 2.5;
    ctx.stroke();
    const [x,y] = project(...path.at(-1)), a = preview().heading + yaw;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-Math.atan2(Math.sin(a)*tilt, Math.cos(a)));
    ctx.beginPath(); ctx.moveTo(13,0); ctx.lineTo(-8,-8); ctx.lineTo(-4,0); ctx.lineTo(-8,8); ctx.closePath();
    ctx.fillStyle = '#ef6633'; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.stroke(); ctx.restore();
  } else if (!cloud.length) {
    const radius = Math.min(w, h, 520) * .28;
    ctx.save();
    ctx.translate(w/2,h/2);
    ctx.scale(1,tilt);
    ctx.rotate(-yaw);
    ctx.strokeStyle = '#2063eb55';
    for (let r=1; r<=3; r++) {
      ctx.beginPath(); ctx.arc(0,0,radius*r/3,0,2*Math.PI); ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(0,0);
    ctx.arc(0,0,radius,-1.75,-.8);
    ctx.fillStyle = '#2063eb19';
    ctx.fill();
    ctx.strokeStyle = '#2063eb99';
    line([0,0],[radius*Math.cos(-.8),radius*Math.sin(-.8)]);
    ctx.restore();
    ctx.fillStyle = '#2063eb';
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(w/2,h/2,5,0,2*Math.PI); ctx.fill(); ctx.stroke();
  }
  // Project the indicator with the same rotation as the point cloud.
  const length = h < 400 ? 23 : 31;
  ctx.translate(length+25, h-length-44);
  ctx.font = 'bold 11px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 2;
  for (const [axis, dx, dy, color] of [
    ['X',cs,-sn*tilt,'#d74f45'],['Y',-sn,-cs*tilt,'#099967'],['Z',0,-up,'#2063eb']
  ]) {
    if (Math.hypot(dx,dy) < .18) continue;
    ctx.strokeStyle = ctx.fillStyle = color;
    line([0,0],[dx*length,dy*length]);
    ctx.fillText(axis,dx*(length+9),dy*(length+9));
  }
}
function fit() {
  autoFit = true;
  const cs = Math.cos(yaw), sn = Math.sin(yaw), tilt = Math.sin(pitch), up = Math.cos(pitch);
  // Fit the projected extent, including long corridors on either side of the robot.
  let left=Infinity, right=-Infinity, bottom=Infinity, top=-Infinity;
  function include(x,y,z) {
    const u = cs*x - sn*y, v = (sn*x + cs*y)*tilt + z*up;
    left=Math.min(left,u);
    right=Math.max(right,u);
    bottom=Math.min(bottom,v);
    top=Math.max(top,v);
  }
  for (let i=0; i<cloud.length; i+=3) include(cloud[i],cloud[i+1],cloud[i+2]);
  for (const p of preview()?.path || []) include(...p);
  if (Number.isFinite(left)) {
    const u = (left+right)/2, v = (bottom+top)/(2*tilt);
    center = [cs*u + sn*v, cs*v - sn*u];
    scale = clamp(Math.min((canvas.clientWidth-48)/Math.max(1,right-left),
                           (canvas.clientHeight-110)/Math.max(1,top-bottom)), .2, 300);
  } else {
    center = [0,0];
    scale = 42;
  }
  repaint();
}
$('focus').onclick = fit;
$('top').onclick = () => {yaw=0; pitch=Math.PI/2; setMode(true);};
$('orbit').onclick = () => {yaw=-.38; pitch=.87; setMode(false);};
function setMode(top) {
  $('top').setAttribute('aria-pressed', top);
  $('orbit').setAttribute('aria-pressed', !top);
  if (data) renderMapping(data.map);
  if (autoFit) fit();
  else repaint();
}
$('grid').onclick = () => {
  $('grid').setAttribute('aria-pressed', !pressed('grid'));
  repaint();
};
$('expand').onclick = () => {
  $('expand').setAttribute('aria-pressed', $('viewport').classList.toggle('full'));
  autoFit = true;
};
document.addEventListener('keydown', e => {
  if (e.key === 'Escape' && pressed('expand')) $('expand').click();
});
function zoom(factor) {
  autoFit = false;
  scale = clamp(scale*factor, .2, 300);
  repaint();
}
$('zoomIn').onclick = () => zoom(1.25);
$('zoomOut').onclick = () => zoom(.8);
const fingers = new Map();
function pinch() {
  const [a,b] = fingers.values();
  return Math.max(1, Math.hypot(a[0]-b[0], a[1]-b[1]));
}
canvas.onpointerdown = e => {
  canvas.setPointerCapture(e.pointerId);
  fingers.set(e.pointerId, [e.clientX,e.clientY]);
};
canvas.onlostpointercapture = e => fingers.delete(e.pointerId);
canvas.onpointermove = e => {
  if (!fingers.has(e.pointerId)) return;
  const [x,y] = fingers.get(e.pointerId), dx=e.clientX-x, dy=e.clientY-y;
  const previous = fingers.size > 1 ? pinch() : 0;
  fingers.set(e.pointerId,[e.clientX,e.clientY]);
  if (previous) return zoom(pinch()/previous);
  autoFit = false;
  if (pressed('top') || e.shiftKey) {
    const vertical = dy/Math.sin(pitch);
    center[0] += (Math.sin(yaw)*vertical - Math.cos(yaw)*dx)/scale;
    center[1] += (Math.cos(yaw)*vertical + Math.sin(yaw)*dx)/scale;
  } else {
    yaw += dx*.01;
    pitch = clamp(pitch+dy*.01,.2,Math.PI/2);
  }
  repaint();
};
canvas.onwheel = e => {
  e.preventDefault();
  zoom(Math.exp(-e.deltaY*.0015));
};
new ResizeObserver(() => autoFit ? fit() : repaint()).observe(canvas);

async function api(path, payload) {
  const controller = new AbortController();
  const options = {headers:{Authorization:'Bearer '+key}, signal:controller.signal};
  if (payload) {
    options.method = 'POST';
    options.headers['Content-Type'] = 'application/json';
    options.body = JSON.stringify(payload);
  }
  const timer=setTimeout(()=>controller.abort(),8500);
  let response;
  try { response = await fetch('/'+path, options); }
  finally { clearTimeout(timer); }
  if (response.status === 401) throw Error('请打开包含 # 和有效访问凭证的完整链接');
  if (!response.ok) throw Error((await response.json()).error || '请求失败');
  return path.startsWith('cloud/') ? new Float32Array(await response.arrayBuffer()) : response.json();
}
const clock = seconds => String(Math.floor(seconds/60)).padStart(2,'0')+':'+String(seconds%60).padStart(2,'0');
function button(id, label, stop, disabled) {
  const b = $(id);
  b.classList.toggle('stop', stop);
  b.querySelector('span').textContent = label;
  b.disabled = disabled || busy || !online;
}
const algorithms = {kiss_slam:'KISS-SLAM', fast_lio:'FAST-LIO', compare:'双算法对比'};
const states = {
  idle:'待开始', starting:'等待首帧', cancelling:'正在取消', running:'建图中', saving:'保存中',
  saved:'地图已保存', error:'建图异常', save_error:'保存失败', partial:'部分已保存', cancelled:'已取消'
};
let view = 'kiss_slam', kissLidar;
const choice = id => $(id).querySelector(':checked')?.value;
const preview = () => data?.map.outputs[view];
function select(id, value) {
  for (const input of $(id).elements) input.checked = input.value === value;
}
$('algorithm').onchange = () => {
  select('lidar', choice('algorithm') === 'kiss_slam' ? kissLidar : 'front');
  render();
};
$('lidar').onchange = () => {kissLidar = choice('lidar');};
for (const b of $('previewChoice').querySelectorAll('button')) {
  b.onclick = () => {
    if (view === b.dataset.view) return;
    view = b.dataset.view;
    cloud = new Float32Array();
    version = -1;
    // Preserve manual zoom and pan when switching between the two maps.
    if (autoFit) fit();
    render();
    refresh();
  };
}
function renderMapping(map) {
  const running = ['running','save_error'].includes(map.phase);
  const starting = map.phase === 'starting';
  const pending = ['cancelling','saving'].includes(map.phase);
  const locked = running || starting || pending;
  const names = {front:'前置雷达', dual:'前后双雷达'};
  const outputs = Object.entries(map.outputs);
  // Mirror a running session on every phone, preserving unsubmitted choices otherwise.
  if (locked || !choice('algorithm')) {
    select('algorithm', map.algorithm);
    select('lidar', map.lidar);
    if (!kissLidar || map.algorithm === 'kiss_slam') kissLidar = map.lidar;
  }
  $('algorithm').disabled = locked || busy || !online;
  for (const option of $('algorithm').elements) {
    option.disabled = option.value !== 'kiss_slam' && !map.fast_available;
  }
  const mode = choice('algorithm'), frontOnly = mode !== 'kiss_slam';
  $('lidar').disabled = locked || busy || !online || frontOnly;
  $('frontDetail').textContent = frontOnly ? '前置 AIRY 与内置 IMU' : '仅使用前置 AIRY';
  $('algorithmNote').textContent = !map.fast_available ? '板端未安装所选版本的 FAST-LIO，当前可使用 KISS-SLAM。' :
    frontOnly && map.fast_variant === 'TRON2' ?
    'TRON2 使用前置雷达，保存定位图和 PCT 源点云。请静止等待 IMU 初始化。' :
    mode === 'compare' ? '两套算法共用前置雷达，分别保存地图和轨迹。请静止等待 IMU 初始化。' :
    mode === 'fast_lio' ? '使用前置雷达与内置 IMU，初始化时请保持静止。' : '';
  $('algorithmNote').hidden = !$('algorithmNote').textContent;
  $('previewChoice').hidden = outputs.length < 2 || map.phase === 'idle';
  for (const b of $('previewChoice').querySelectorAll('button')) {
    b.setAttribute('aria-pressed', b.dataset.view === view);
  }
  const selected = preview();
  $('source').textContent = selected && map.phase !== 'idle' ? algorithms[view]+' · '+names[map.lidar] : '';
  const waiting = outputs.some(([,out]) => out.phase === 'starting');
  const failed = outputs.some(([,out]) => out.phase === 'error');
  $('mapState').className = failed ? 'error' : waiting ? 'wait' : {
    starting:'wait', cancelling:'wait', running:'live', saving:'wait',
    saved:'live', error:'error', save_error:'error', partial:'error'
  }[map.phase] || '';
  $('mapState').textContent = running && waiting ? '部分就绪' :
    running && failed ? '部分异常' : states[map.phase];
  $('points').textContent = selected?.count ? selected.count.toLocaleString() : '—';
  $('length').textContent = selected?.path.length ? selected.distance.toFixed(2)+' m' : '—';
  const notes = [];
  if (outputs.length > 1 && map.phase !== 'idle') {
    for (const [name,out] of outputs) {
      const frames = out.saved_samples == null ? '收到 '+out.samples : '已写入 '+out.saved_samples;
      notes.push(algorithms[name]+' · '+states[out.phase]+' · '+frames+' 帧里程计');
    }
  }
  if (failed) notes.push('建图进程异常，请检查板端日志。');
  for (const [name,out] of outputs) {
    if (out.tron2 && out.phase === 'saved') {
      notes.push('定位图 · '+out.saved_maps['map.pcd'].toLocaleString()+' 点 · PCT 源点云 · '+
                 out.saved_maps['map.pct-source.pcd'].toLocaleString()+' 点');
    } else if (out.tron2 && out.map_scans) {
      notes.push('TRON2 预览 · '+out.map_scans+' 帧 · 保存时使用全部配准帧');
    } else if (out.map_scans) {
      notes.push('FAST-LIO 地图 · '+out.map_scans+' 帧 · '+out.map_points.toLocaleString()+' 点');
    }
    if (out.trajectory_incomplete) notes.push(algorithms[name]+' 轨迹文件异常，请检查存储空间。');
  }
  if (map.phase === 'save_error') notes.push('请检查存储空间后重试。已保存的地图不会重复写入。');
  if (outputs.some(([,out]) => out.phase === 'saved')) notes.push('maps/'+map.directory);
  $('mapNote').hidden = !notes.length;
  $('mapNote').textContent = notes.join('\n');
  const gesture = pressed('top') ? '拖动平移' : '拖动旋转';
  const zoomHint = matchMedia('(pointer: coarse)').matches ? '双指缩放' : '滚轮缩放';
  $('hint').textContent = cloud.length ? gesture+' · '+zoomHint :
    selected?.phase === 'starting' ? (view === 'fast_lio' ? '等待前置雷达与 IMU 初始化' :
      map.lidar === 'dual' ? '等待前后雷达配对' : '等待前置雷达点云') : '等待地图点云';
  const label = {
    starting:'取消等待', cancelling:'正在取消…', running: waiting || failed ? '停止并保存就绪地图' :
      outputs.length > 1 ? '停止并保存两张地图' : '停止并保存地图',
    saving:'正在保存…', save_error:'重新保存并停止'
  }[map.phase] || (mode === 'compare' ? '开始双算法建图' : '开始建图');
  button('mapping', label, running || starting, pending || !choice('lidar') || (!map.fast_available && frontOnly));
}
function render() {
  $('link').classList.toggle('live',online);
  $('link').classList.toggle('error',!online);
  $('link').textContent = online ? '设备在线' : '连接中断';
  if (!data) return;
  renderMapping(data.map);
  const m = data.motor, active = m.phase === 'recording';
  $('axes').textContent = m.axes+' / 16';
  $('echo').textContent = m.hz[0]+' Hz';
  $('state').textContent = m.hz[1]+' Hz';
  $('free').textContent = '可用 '+m.free_gib+' GiB';
  const waiting = ['starting','checking'].includes(m.phase);
  button('motor',active ? '停止采集 '+clock(m.elapsed) : m.phase==='checking' ? '保存并检查中…' :
    m.phase==='starting' ? '正在准备录制…' : '采集电机数据', active, waiting);
  $('settings').disabled = waiting || active || !online;
  $('mark').hidden = !active;
  $('mark').disabled = !online || busy;
  $('review').hidden = !m.result;
  const end = m.reason==='disk_reserve' ? '空间不足，已停止' :
    ['recorder_exit','startup_timeout'].includes(m.reason) ? '录制提前结束' : '已保存';
  $('status').textContent = active ? '采集中 · '+(m.action || '未标记动作') :
    m.phase==='error' ? '检查失败，请保留原包并查看日志' : m.result ? end+' · '+m.result.duration_s.toFixed(1)+' 秒' :
    waiting ? '请等待录制状态更新' : '含双雷达 · 约 2.5 GiB/分钟';
  if (online && active && !m.hz[0]) $('status').textContent = '未收到目标回显，需核查';
  if (online && active && !m.hz[1]) $('status').textContent = '未收到关节反馈，需核查';
  repaint();
}
let noticeTimer, pollId=0;
function notify(text) {
  $('notice').textContent = text;
  $('notice').hidden = false;
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => $('notice').hidden=true, 5500);
}
async function refresh() {
  const id=++pollId;
  try {
    const next=await api('status');
    if (id!==pollId) return;
    online=true;
    if (data?.map.directory !== next.map.directory || !next.map.outputs[view]) {
      view = Object.keys(next.map.outputs)[0] || 'kiss_slam';
      cloud = new Float32Array();
      autoFit = true;
    }
    data=next;
    render();
    const current = preview();
    const revision = [data.map.directory, view, current?.version].join('/');
    if (revision !== version) {
      const points=current?.count ? await api('cloud/'+view) : new Float32Array();
      if (id!==pollId) return;
      cloud=points;
      version=revision;
      if (!cloud.length || autoFit) fit();
    }
  } catch (error) {
    if (id!==pollId) return;
    online=false;
    notify(error.message);
  } finally { render(); }
}
async function act(path, body={}) {
  if (busy || !online) return;
  busy=true;
  render();
  try {
    await api(path,body);
    if (path==='motor/start') $('form').reset();
  } catch (err) { notify(err.message); }
  finally { await refresh(); busy=false; render(); }
}
$('mapping').onclick = () => {
  const phase = data.map.phase;
  if (phase === 'starting') return act('map/cancel');
  if (phase === 'running' || phase === 'save_error') return act('map/finish');
  act('map/start', {algorithm:choice('algorithm'), lidar:choice('lidar')});
};
$('motor').onclick = () => {
  if (data.motor.phase==='recording') return act('motor/stop');
  const form = $('form');
  if (!form.checkValidity()) { $('setup').showModal(); form.reportValidity(); return; }
  const body=Object.fromEntries(new FormData(form));
  body.cmd_vel=form.elements.cmd_vel.checked;
  act('motor/start',body);
};
$('settings').onclick = () => $('setup').showModal();
$('mark').onclick = () => $('marks').showModal();
for (const action of ['静止','起步','直行','左转','右转','减速','停车','其他']) {
  const b=document.createElement('button');
  b.textContent=action;
  b.onclick = () => {
    $('marks').close();
    act('motor/mark',{action,quality_notes:$('annotation').value});
    $('annotation').value='';
  };
  $('labels').append(b);
}
$('review').onclick = () => {
  const m=data.motor, r=m.result, q=r.quality;
  const line = s => s.count+' 帧 · '+(s.hz ?? '—')+' Hz · 最大间隔 '+(s.max_gap_ms?.toFixed(1) ?? '—')+' ms';
  const mapping = r.mapping_at_start, counts = r.topic_counts;
  const slam = mapping ? [algorithms[mapping.algorithm]+' · maps/'+mapping.directory] : [];
  for (const name of ['kiss_slam','fast_lio']) {
    const samples = counts['/'+name+'/odometry'];
    if (samples || mapping?.algorithm === name || mapping?.algorithm === 'compare') {
      slam.push(algorithms[name]+' 里程计  '+(samples || 0)+' 帧');
    }
  }
  const outcome={no_feedback:'无反馈，需排查',feedback_only:'仅反馈，不能拟合目标响应',
    partial:'轴或字段不完整',review_motion:'需结合运动片段复核目标与反馈'}[q.usable_for];
  $('summary').textContent = [
    m.trial, '合包 · '+r.duration_s.toFixed(2)+' 秒', ...slam,
    '目标  '+line(r.echo_stats), '反馈  '+line(r.state_stats),
    q.axes_match_16?'16 轴名称匹配':'关节名称或数量异常',
    '共同覆盖  '+(q.overlap_s ? q.overlap_s.map(x=>x.toFixed(2)).join(' – ')+' 秒' : '无'),
    '缺失话题  '+(r.missing_topics.join('、') || '无'),
    '时钟同步未校验 · '+outcome, ...r.segments.map(s=>s.action+'  '+s.start_s.toFixed(1)+' – '+s.end_s.toFixed(1)+' 秒')
  ].join('\n');
  $('report').showModal();
};
document.querySelectorAll('[data-close]').forEach(b => b.onclick=()=>b.closest('dialog').close());
async function poll() {
  if (!busy && !document.hidden) await refresh();
  setTimeout(poll,1000);
}
poll();
