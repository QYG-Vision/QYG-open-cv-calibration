#pragma once

namespace qd {

// 标定工作台前端页面 (内嵌单页应用)
// 由 calibrationWorkbench 在启动时通过 WebViewer::setCustomPage() 注入

static const char* WORKBENCH_PAGE = R"html(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>哨兵标定工作台</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#1e1e2e;color:#cdd6f4;font-family:system-ui,-apple-system,sans-serif;
     display:flex;flex-direction:column;height:100vh;overflow:hidden}
header{background:#181825;padding:10px 20px;display:flex;align-items:center;
       justify-content:space-between;border-bottom:1px solid #313244;min-height:48px}
header h1{font-size:16px;font-weight:600}
header .dot{width:10px;height:10px;border-radius:50%;background:#a6e3a1;
            display:inline-block;margin-right:8px}
header .dot.off{background:#f38ba8}
header .info{font-size:12px;color:#a6adc8;display:flex;gap:20px}
header .info span{color:#6c7086}header .info strong{color:#cdd6f4}

#app{display:flex;flex:1;overflow:hidden}

/* ---- left panel ---- */
#left{width:220px;min-width:180px;background:#181825;border-right:1px solid #313244;
      display:flex;flex-direction:column;overflow-y:auto}
#left h3{padding:12px 16px 6px;font-size:12px;color:#6c7086;text-transform:uppercase;
         letter-spacing:1px}
.task-card{background:#1e1e2e;margin:4px 12px;padding:10px 12px;border-radius:8px;
           cursor:pointer;border:2px solid transparent;transition:border .15s}
.task-card:hover{border-color:#45475a}
.task-card.active{border-color:#89b4fa}
.task-card .name{font-size:13px;font-weight:500}
.task-card .desc{font-size:11px;color:#6c7086;margin-top:2px}
.task-card .status{font-size:10px;margin-top:4px;display:inline-block;padding:2px 6px;
                  border-radius:10px}
.status-ready{background:#a6e3a1;color:#1e1e2e}
.status-running{background:#89b4fa;color:#1e1e2e}
.status-done{background:#f9e2af;color:#1e1e2e}
.status-err{background:#f38ba8;color:#1e1e2e}

#left .actions{padding:8px 12px;display:flex;flex-direction:column;gap:4px;position:sticky;
               bottom:0;background:#181825;margin-top:auto}
#left .actions button{width:100%;padding:8px;border:none;border-radius:6px;
    font-size:12px;font-weight:600;cursor:pointer}
.btn-start{background:#a6e3a1;color:#1e1e2e}
.btn-stop{background:#f38ba8;color:#1e1e2e}
.btn-recal{background:#f9e2af;color:#1e1e2e}
.btn-start:disabled,.btn-stop:disabled,.btn-recal:disabled{opacity:.4;cursor:not-allowed}

/* ---- center ---- */
#center{flex:1;display:flex;flex-direction:column;min-width:0;overflow:auto}
#guide{flex-shrink:0;padding:12px 16px;background:#242438;border-bottom:1px solid #45475a;
       font-size:13px;line-height:1.65;color:#cdd6f4}
#guide strong{font-size:14px;color:#89b4fa}
#guide p{margin-top:4px}
#guide .metrics{display:flex;flex-wrap:wrap;gap:6px 18px;margin-top:6px;font-variant-numeric:tabular-nums}
#guide .good{color:#a6e3a1}
#guide .attention{color:#f9e2af}
#guide .bad{color:#f38ba8}
#guide .steps{font-size:12px;color:#a6adc8;margin-bottom:4px}
#guide b{color:#cdd6f4}
#serial-feedback{padding:6px 12px;font-size:12px;line-height:1.6;
                 white-space:pre-line;font-variant-numeric:tabular-nums}
#serial-feedback.warning{color:#f38ba8;background:#352635}
#action-bar button[hidden]{display:none}
#video-area{flex:1;display:flex;flex-direction:column;align-items:center;
            justify-content:center;position:relative;background:#11111b;min-height:300px}
#video-area img{max-width:100%;max-height:100%;object-fit:contain}
#video-area .placeholder{color:#6c7086;font-size:14px}
.stream-overlay{position:absolute;top:16px;left:12px;font-size:13px;color:#a6e3a1;
                background:rgba(0,0,0,.6);padding:3px 8px;border-radius:4px}

#action-bar{position:sticky;bottom:0;display:flex;gap:6px;padding:8px 12px;background:#181825;border-top:1px solid #313244;
            flex-wrap:wrap;align-items:center}
#action-bar button{padding:6px 14px;border:none;border-radius:6px;
    font-size:12px;font-weight:600;cursor:pointer;background:#45475a;color:#cdd6f4}
#action-bar button:hover{background:#585b70}
#action-bar button:disabled{opacity:.4;cursor:not-allowed}
#action-bar button.primary{background:#89b4fa;color:#1e1e2e}
#action-bar button.warn{background:#f38ba8;color:#1e1e2e}
#action-bar .sep{width:1px;height:20px;background:#313244;margin:0 6px}
#action-bar .hint{font-size:11px;color:#6c7086;margin-left:auto}

/* ---- right panel ---- */
#right{width:320px;min-width:280px;background:#181825;border-left:1px solid #313244;
       display:flex;flex-direction:column;overflow-y:auto}
#right h3{padding:12px 16px 8px;font-size:12px;color:#6c7086;text-transform:uppercase;
          letter-spacing:1px}
#right label{font-size:11px;color:#a6adc8;display:block;margin:4px 16px 2px}
#right input,#right select{width:calc(100% - 32px);margin:0 16px 6px;padding:6px 8px;
    background:#313244;color:#cdd6f4;border:1px solid #45475a;border-radius:4px;font-size:12px}
#right input:focus,#right select:focus{outline:none;border-color:#89b4fa}
#right .mcu-toggle{display:flex;align-items:center;gap:6px;margin-bottom:6px;cursor:pointer}
#right #cfg-mcu{width:auto;margin:0;accent-color:#89b4fa}
#right #cfg-mcu-unit:disabled{opacity:.55}
#cfg-mcu-note{margin:0 16px 8px;color:#a6adc8;font-size:11px;line-height:1.5}
#cfg-mcu-note.invalid{color:#f38ba8}
#right .cfg-save{margin:8px 16px;padding:8px;background:#a6e3a1;color:#1e1e2e;border:none;
    border-radius:6px;font-weight:600;cursor:pointer;width:calc(100% - 32px)}
#right .cfg-save:disabled{opacity:.4}

#log-panel{flex:1;min-height:120px;background:#11111b;margin:4px 8px 8px;border-radius:6px;
           overflow-y:auto;padding:6px 10px;font-size:11px;font-family:monospace;max-height:200px}
#log-panel .line{color:#a6adc8;padding:1px 0;white-space:pre-wrap;word-break:break-all}
#log-panel .line.warn{color:#f9e2af}
#log-panel .line.err{color:#f38ba8}

.result-block{margin:4px 16px;padding:8px 10px;background:#1e1e2e;border-radius:6px;font-size:11px}
.result-block .label{color:#6c7086}
.result-block .value{color:#a6e3a1;font-weight:500}

/* ---- review modal ---- */
.modal-overlay{display:none;position:fixed;inset:0;background:rgba(0,0,0,.7);z-index:200;
               align-items:center;justify-content:center}
.modal-overlay.show{display:flex}
.modal{background:#1e1e2e;border:1px solid #45475a;border-radius:12px;padding:24px;
       max-width:600px;width:90%;max-height:80vh;overflow-y:auto}
.modal h2{font-size:16px;margin-bottom:12px;color:#f9e2af}
.modal .compare{display:flex;gap:16px;margin:12px 0}
.modal .compare>div{flex:1}
.modal .compare h4{font-size:12px;color:#6c7086;margin-bottom:4px}
.modal .compare pre{background:#11111b;padding:8px;border-radius:4px;font-size:10px;
    overflow-x:auto;color:#a6adc8;white-space:pre-wrap}
.modal .actions{display:flex;gap:8px;margin-top:16px;justify-content:flex-end}
.modal .actions button{padding:8px 20px;border:none;border-radius:6px;
    font-weight:600;cursor:pointer;font-size:13px}
.btn-accept{background:#a6e3a1;color:#1e1e2e}
.btn-reject{background:#f38ba8;color:#1e1e2e}

.toast{position:fixed;bottom:60px;left:50%;transform:translateX(-50%);z-index:300;
       background:#b4befe;color:#1e1e2e;padding:6px 18px;border-radius:20px;
       font-size:13px;font-weight:600;opacity:0;transition:opacity .2s;pointer-events:none}
.toast.show{opacity:1}
</style>
</head>
<body tabindex="0">

<header>
  <h1><span class="dot" id="dot"></span>哨兵标定工作台</h1>
  <div class="info">
    <span>设备</span><strong id="hdr-device">--</strong>
    <span>阶段</span><strong id="hdr-phase">空闲</strong>
    <span>串口</span><strong id="hdr-serial">--</strong>
    <span>运行</span><strong id="hdr-uptime">0s</strong>
  </div>
</header>

<div id="app">
<!-- left panel -->
<div id="left">
  <h3>任务列表</h3>
  <div id="task-list"></div>
  <div class="actions">
    <button class="btn-start" id="btn-start" onclick="startTask()">&#9654; 开始任务</button>
    <button class="btn-stop" id="btn-stop" onclick="stopTask()" disabled>&#9632; 停止任务</button>
    <button class="btn-recal" id="btn-recal" onclick="recalTask()" disabled>重新标定</button>
  </div>
</div>

<!-- center -->
<div id="center">
  <section id="guide" aria-live="polite">
    <strong>按顺序完成标定</strong>
    <p>内参标定与验证 → 手眼标定与验证 → 动态时间偏移标定 → 时间偏移补偿效果验证</p>
    <p>选择左侧任务查看操作步骤。如果已完成手眼标定，可直接选择动态时间偏移标定。</p>
  </section>
  <div id="video-area">
    <div class="placeholder" id="video-placeholder">等待视频流连接...</div>
    <img id="stream-img" src="" alt="video" style="display:none">
    <div class="stream-overlay" id="stream-hud" style="display:none"></div>
  </div>
  <div id="serial-feedback" hidden></div>
  <div id="action-bar">
    <button id="act-collect" onclick="sendAction('collect')" disabled>采集</button>
    <button id="act-auto" onclick="sendAction('toggle_auto_collect')" disabled>自动采集</button>
    <button id="act-skip" onclick="sendAction('skip')" disabled>跳过</button>
    <span class="sep"></span>
    <button class="primary" id="act-compute" onclick="sendAction('compute')" disabled>开始计算</button>
    <span class="sep"></span>
    <button id="act-reset" onclick="sendAction('reset')" disabled>重置统计</button>
    <button id="act-validate" class="primary" onclick="startValidation()" hidden>开始独立验证</button>
    <button id="act-write" class="primary" onclick="sendAction('accept_timeshift')" hidden>确认写回偏移</button>
    <button id="act-discard" onclick="stopTask()" hidden>放弃写回</button>
    <span class="hint" id="hint-text">选择一个任务开始</span>
  </div>
</div>

<!-- right panel -->
<div id="right">
  <h3>配置文件</h3>
  <label>设备类型</label>
  <select id="cfg-device" onchange="cfgChanged()">
    <option value="HIK">HIK</option><option value="UVC">UVC</option><option value="IMG">IMG</option>
  </select>
  <p>DFvision HC7-240-12.5 使用 7×7 对称圆，圆心距 25 mm，圆直径 12.5 mm。</p>
  <label>标定板类型</label>
  <select id="cfg-pattern" onchange="cfgChanged()">
    <option value="chessboard">棋盘格</option><option value="circles">对称圆</option><option value="acircles">非对称圆</option>
  </select>
  <label>圆心或内角点数 (行)</label><input id="cfg-rows" type="number" onchange="cfgChanged()">
  <label>圆心或内角点数 (列)</label><input id="cfg-cols" type="number" onchange="cfgChanged()">
  <label>圆心距或方格边长 (mm)</label><input id="cfg-square" type="number" step="0.1" onchange="cfgChanged()">
  <label>采集图像保存路径</label><input id="cfg-cam-save" onchange="cfgChanged()">
  <label>手眼数据保存路径</label><input id="cfg-he-save" onchange="cfgChanged()">

  <details style="margin:0 16px">
    <summary style="font-size:12px;color:#89b4fa;cursor:pointer">高级配置</summary>
    <p>哨兵反馈 · 45 字节 · 0xFE → 0x0D · 小 yaw</p>
    <label>串口设备</label><input id="cfg-serial-port" onchange="cfgChanged()">
    <label class="mcu-toggle"><input id="cfg-mcu" type="checkbox" onchange="cfgChanged()">使用 MCU 采样时间</label>
    <label for="cfg-mcu-unit">MCU 时间戳单位</label>
    <select id="cfg-mcu-unit" aria-describedby="cfg-mcu-note" onchange="cfgChanged()" disabled>
      <option value="us">微秒（µs）</option>
      <option value="ms">毫秒（ms）</option>
    </select>
    <p id="cfg-mcu-note"></p>
    <label>相机到 IMU 偏移 (秒)</label><input id="cfg-shift" type="number" step="any" min="-5" max="5" onchange="cfgChanged()">
    <label>串口波特率</label><input id="cfg-serial-baud" type="number" onchange="cfgChanged()">
    <label>HIK 曝光 (us)</label><input id="cfg-hik-exp" type="number" onchange="cfgChanged()">
    <label>HIK 增益</label><input id="cfg-hik-gain" type="number" step="0.1" onchange="cfgChanged()">
    <label>IMG 路径</label><input id="cfg-img-path" onchange="cfgChanged()">
    <label>自动采集间隔 (ms)</label><input id="cfg-ac-int" type="number" onchange="cfgChanged()">
    <label>自动采集距离阈值</label><input id="cfg-ac-dist" type="number" step="0.1" onchange="cfgChanged()">
    <label>清晰度阈值</label><input id="cfg-sharp" type="number" step="0.1" onchange="cfgChanged()">
    <label>充分样本数</label><input id="cfg-good" type="number" onchange="cfgChanged()">
  </details>

  <button class="cfg-save" id="cfg-save-btn" onclick="saveConfig()" disabled>保存配置</button>

  <h3>结果</h3>
  <div id="result-area">
    <div class="result-block"><span class="label">暂无结果</span></div>
  </div>

  <h3>日志</h3>
  <div id="log-panel"><div class="line">就绪</div></div>
</div>
</div>

<!-- review modal -->
<div class="modal-overlay" id="review-modal">
  <div class="modal">
    <h2>&#9888; 内参标定确认</h2>
    <p style="font-size:13px;color:#a6adc8">请检查重投影误差画面。确认写入后，config/calibration.yaml 将更新为新内参。</p>
    <div class="compare">
      <div><h4>新结果 (camera_calibration.yaml)</h4>
        <pre id="new-intrinsics">--</pre></div>
      <div><h4>当前配置 (config/calibration.yaml)</h4>
        <pre id="old-intrinsics">--</pre></div>
    </div>
    <p style="font-size:11px;color:#f38ba8;margin-top:8px">注意：未确认时，后续手眼流程仍使用旧内参</p>
    <div class="actions">
      <button class="btn-reject" onclick="reviewAction('reject_intrinsics')">放弃写回</button>
      <button class="btn-accept" onclick="reviewAction('accept_intrinsics')">确认写回</button>
    </div>
  </div>
</div>

<div class="toast" id="toast"></div>

<script>
// ---- state ----
let currentTask = null;
let session = {state:'idle',task_type:'',phase:'空闲',auto_collect:false};
let configDirty = false;
let knownStream = false;
let loadedConfig = null;
let reviewingOffset = false;

const taskDefs = [
  {id:'intrinsic_calibration', name:'内参标定', desc:'采集标定板图像,计算相机内参矩阵与畸变系数'},
  {id:'intrinsic_validation', name:'内参验证', desc:'实时显示重投影误差,验证当前内参精度'},
  {id:'intrinsic_recalibration', name:'重新内参标定', desc:'备份旧结果后重新执行内参标定'},
  {id:'handeye_calibration', name:'手眼标定', desc:'采集手眼数据,计算相机与云台间变换关系'},
  {id:'handeye_validation', name:'手眼验证', desc:'位置一致性验证,评估手眼标定结果质量'},
  {id:'handeye_recalibration', name:'重新手眼标定', desc:'备份旧结果后重新执行手眼标定'},
  {id:'timeshift_calibration', name:'动态时间偏移标定', desc:'连续摆动云台，估计相机与姿态的时间差'},
  {id:'timeshift_validation', name:'时间偏移补偿效果验证', desc:'换一段动作，对比补偿前后的角度误差'},
];

// ---- toast ----
let toastTimer = null;
function toast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg; t.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.remove('show'), 1200);
}

// ---- escape html ----
function esc(s) { return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/"/g,'&quot;'); }

// ---- init ----
function init() {
  renderTaskList();
  fetchConfig();
  fetchSession();
  setInterval(fetchSession, 500);
  document.body.focus();
}

function renderTaskList() {
  const el = document.getElementById('task-list');
  el.innerHTML = taskDefs.map(t =>
    '<div class="task-card" id="task-'+t.id+'" onclick="selectTask(\''+t.id+'\')">'+
    '<div class="name">'+esc(t.name)+'</div>'+
    '<div class="desc">'+esc(t.desc)+
      (/^(handeye|timeshift)/.test(t.id) ? ' <span title="需要串口">&#128268;</span>' : '')+
    '</div>'+
    '<span class="status status-ready">可启动</span></div>'
  ).join('');
}

function selectTask(id) {
  if (['running','computing','review_pending'].includes(session.state) && id !== session.task_type) {
    toast('请先完成或停止当前任务'); return;
  }
  currentTask = id;
  document.querySelectorAll('.task-card').forEach(c => c.classList.remove('active'));
  const card = document.getElementById('task-'+id);
  if (card) card.classList.add('active');

  const canStart = (session.state === 'idle' || session.state === 'succeeded' ||
                    session.state === 'failed' || session.state === 'stopped');
  document.getElementById('btn-start').disabled = !canStart;
  document.getElementById('btn-stop').disabled = (session.state === 'idle');
  document.getElementById('btn-recal').disabled = false;

  const isRecal = id.includes('recalibration');
  const isHandeye = id.startsWith('handeye');
  let hint = isRecal ? '重新标定将先备份旧结果' : '选择任务后点击开始';
  if (isHandeye) {
    if (session.serial_status === 'failed')
      hint = '⚠ 串口不可用，启动将失败';
    else
      hint = '启动任务时将自动打开串口';
  }
  document.getElementById('hint-text').textContent = hint;
  updateGuide();
}

function startValidation() {
  selectTask('timeshift_validation');
  startTask();
}

// 说明始终跟随所选任务。运行时只展示本轮数据，验证阶段不沿用标定帧。
function updateGuide() {
  const active = ['running','computing','review_pending'].includes(session.state);
  const id = active || !currentTask ? session.task_type : currentTask;
  if (!id || (!currentTask && session.state === 'idle')) return;
  const guide = document.getElementById('guide');
  const timed = id.startsWith('timeshift_');
  const validation = id === 'timeshift_validation';
  const same = id === session.task_type && !['idle','stopped'].includes(session.state);
  const t = session.timing || {};
  const candidate = t.candidate_ms != null;
  const review = same && timed && session.state === 'review_pending';
  const result = same && timed && t.shift_ms != null;
  const ready = same && (session.allowed_actions || []).includes('compute');
  const ms = n => Number(n).toFixed(2) + ' ms';
  const deg = n => Number(n).toFixed(3) + '°';
  const metric = (ok, label) => '<span class="'+(ok ? 'good' : 'attention')+'">'+label+'</span>';
  let html = '';
  if (same && session.feedback?.unit_mismatch) {
    html = '<strong class="bad">MCU 计数速率与所选单位不符，已暂停采集和计算</strong>'+
      '<p>请停止任务，核对电控与高级配置中的时间戳单位，保存后重新采集。工作台会保留原单位。</p>';
  } else if (!timed) {
    const tips = {
      intrinsic_calibration:'核对板型、点数和间距。让板覆盖画面中心、边缘与四角，改变远近和倾角。采集后点击「开始计算」，检查误差再确认写回。',
      intrinsic_validation:'将标定板移到画面各处，观察检测点与投影是否重合。边缘偏差明显时补采边缘图像，检查完点击「停止任务」。',
      handeye_calibration:'固定板和云台底座。左右、上下和斜向改变云台角度，每次停稳再点「采集」。确认样本数增加，覆盖不同俯仰角后点「开始计算」。',
      handeye_validation:'固定板和底座，改变云台角度并停稳。确认板的世界位置稳定，再点「停止任务」进入动态时间偏移标定。'
    };
    const key = id.replace('recalibration','calibration');
    html = '<strong>'+esc(taskDefs.find(x=>x.id===id)?.name || '')+'</strong><p>'+
      (id.includes('recalibration') ? '开始时会备份旧结果。' : '')+esc(tips[key] || '')+'</p>';
  } else {
    html = '<div class="steps">准备相机和固定板　→　动态标定　→　独立验证　→　确认写回</div>';
    if (result) {
      const title = !validation ? '候选偏移 '+ms(t.shift_ms)+'，尚未写入' :
        review ? '独立验证通过，可以写回 '+ms(t.shift_ms) : esc(session.phase);
      html += '<strong>'+title+'</strong><div class="metrics">'+
        '<span>零偏移 '+deg(t.zero_deg)+'</span>'+
        '<span>原配置（'+ms(t.current_ms)+'） '+deg(t.current_deg)+'</span>'+
        '<span>本次（'+ms(t.shift_ms)+'） '+deg(t.compensated_deg)+'</span></div>'+
        '<p>同一段画面中，固定板中心方向的角度均方根误差越小越好。共 '+session.sample_count+' 帧。</p>';
      if (!validation) {
        html += '<p class="attention">点击下方「开始独立验证」，换一种摆动节奏再采一段。验证时固定使用这个候选值。</p>';
      } else if (review) {
        html += '<p class="good">确认后仅更新当前标定配置的 Serial.timeshift_cam_imu（秒）。放弃写回会保留原值。</p>';
        html += '<p>ROS 的 timestamp_offset 需取相反数（秒），本次对应 '+
          (-t.shift_ms/1000).toFixed(6)+' s。请在主工程中核对。</p>';
      } else if (candidate) {
        html += '<p class="attention">未写入。误差需比原配置降低超过 5%，且不高于零偏移。检查板是否固定、画面是否清晰，重新验证或重新标定。</p>';
      } else if (t.current_ms === t.shift_ms) {
        html += '<p>'+ (t.shift_ms === 0 ? '当前偏移为零。先完成动态标定，再验证候选值。' :
          t.compensated_deg < t.zero_deg ? '当前配置比零偏移更稳定。' : '当前配置未改善，建议重新动态标定。')+'</p>';
      }
    } else if (same && session.state === 'running') {
      html += '<strong>'+(validation ? '验证 '+ms(t.candidate_ms ?? t.current_ms)+' · 换一种摆动节奏' :
        '自动采集中 · 建议往复摆动 6～10 秒')+'</strong>'+
        '<p>只动云台，板和底座不动。左右各约 5°，每秒左右摆动一趟，平滑换向，整块板始终留在画面里。</p>'+
        '<div class="metrics">'+metric(t.board_visible,t.board_visible?'板清晰':'未识别清晰整板')+
        metric(t.imu_ready,t.imu_ready?'姿态连续':'姿态缺样')+
        metric(session.sample_count>=30,'有效帧 '+session.sample_count+'/30')+
        metric(t.duration_s>=4,t.duration_s.toFixed(1)+'/4 秒')+
        metric(t.swing_deg>=6,'摆幅 '+t.swing_deg.toFixed(1)+'/6°')+
        metric(t.turns>=3,'换向 '+t.turns+'/3 次')+'</div>'+
        '<p class="'+(ready?'good':'attention')+'">'+(ready ?
          '采集已达标，请点击下方「'+(validation?'对比补偿效果':'计算时间偏移')+'」。' : esc(t.hint))+'</p>';
    } else if (same && session.state === 'computing') {
      html += '<strong>'+esc(session.phase)+'</strong>';
    } else {
      html += '<strong>'+(validation ? (candidate?'验证候选偏移 '+ms(t.candidate_ms):'单独验证当前配置') :
        '开始前 · 先确认内参和手眼外参已标定')+'</strong>'+
        '<p>① 固定标定板和云台底座，板放在画面中间，留出左右摆动的空间。使用实时相机，接好姿态串口。</p>'+
        '<p>② 点左侧「开始任务」，只摆动云台，连续往复 6～10 秒。全程自动采集，无需停稳按键。</p>'+
        '<p>③ '+(validation?'换一种节奏，采够后点「对比补偿效果」。单独验证只比较已有偏移与零偏移。':
          '采够后点「计算时间偏移」，再点「开始独立验证」。验证改善后由你确认写回。')+'</p>';
      if (loadedConfig?.device === 'HIK')
        html += '<p class="attention">请确认曝光与实车运行时一致。修改曝光后保存并重启工作台，待新设置生效再采集。</p>';
      if (loadedConfig?.device === 'HIK' && loadedConfig.HIK?.exposure_time > 5000)
        html += '<p class="attention">当前海康曝光较长。若摆动时拖影，请先补光并核对实车曝光。</p>';
      if (loadedConfig?.Serial && !loadedConfig.Serial.use_mcu_timestamp)
        html += '<p class="attention">当前按串口接收时间对齐。若电控提供采样时间，请在高级配置启用 MCU 采样时间。</p>';
    }
  }
  if (same && session.error_message) html += '<p class="bad">'+esc(session.error_message)+'</p>';
  guide.innerHTML = html;
  document.getElementById('act-validate').hidden = !(result && !validation && candidate);
  document.getElementById('act-write').hidden = !review;
  document.getElementById('act-discard').hidden = !review;
  document.getElementById('act-collect').hidden = timed;
  document.getElementById('act-skip').hidden = timed;
  document.getElementById('act-auto').hidden = timed || id !== 'intrinsic_calibration';
  document.getElementById('act-compute').hidden = timed && !active || review;
  document.getElementById('act-reset').hidden = timed && !active || review;
  document.getElementById('act-compute').textContent = !timed ? '开始计算' :
    validation ? '对比补偿效果' : '计算时间偏移';
  document.getElementById('act-reset').textContent = timed ? '清空重采' : '重置统计';
  document.getElementById('btn-recal').disabled = active || !['intrinsic_calibration','handeye_calibration'].includes(id);
  if (timed) document.getElementById('hint-text').textContent =
    active && !review ? '仅统计最近 12 秒的有效帧' : '偏移显示为毫秒，配置使用秒';
}

// ---- API calls ----
async function fetchSession() {
  try {
    const r = await fetch('/api/session');
    session = await r.json();
    updateUI();
  } catch(e) { document.getElementById('dot').className = 'dot off'; }
}

async function fetchConfig() {
  try {
    const r = await fetch('/api/config');
    const cfg = await r.json();
    populateConfig(cfg);
  } catch(e) {}
}

function populateConfig(cfg) {
  loadedConfig = cfg;
  setVal('cfg-device', cfg.device);
  setVal('cfg-pattern', cfg.pattern || 'circles');
  document.getElementById('cfg-rows').value = cfg.pattern_rows || 7;
  document.getElementById('cfg-cols').value = cfg.pattern_cols || 7;
  document.getElementById('cfg-square').value = cfg.square_size || 25;
  document.getElementById('cfg-cam-save').value = cfg.camera_calib_save_path || '';
  document.getElementById('cfg-he-save').value = cfg.handeye_calib_save_path || '';
  if (cfg.Serial) {
    document.getElementById('cfg-serial-port').value = cfg.Serial.port_name || '/dev/ttyVISION0';
    document.getElementById('cfg-mcu').checked = !!cfg.Serial.use_mcu_timestamp;
    const unit = document.getElementById('cfg-mcu-unit');
    unit.value = cfg.Serial.mcu_timestamp_unit === undefined ? 'ms' : cfg.Serial.mcu_timestamp_unit;
    if (!unit.value) unit.closest('details').open = true;
    updateMcuUnit();
    document.getElementById('cfg-shift').value = cfg.Serial.timeshift_cam_imu || 0;
    document.getElementById('cfg-serial-baud').value = cfg.Serial.baud_rate || 921600;
  }
  if (cfg.HIK) {
    document.getElementById('cfg-hik-exp').value = cfg.HIK.exposure_time || 2000;
    document.getElementById('cfg-hik-gain').value = cfg.HIK.gain ?? 16.9;
  }
  if (cfg.IMG) {
    document.getElementById('cfg-img-path').value = cfg.IMG.images_path || '';
  }
  document.getElementById('cfg-ac-int').value = cfg.auto_collect_interval_ms || 50;
  document.getElementById('cfg-ac-dist').value = cfg.auto_collect_param_distance || 0.2;
  document.getElementById('cfg-sharp').value = cfg.auto_collect_sharpness_threshold || 40;
  document.getElementById('cfg-good').value = cfg.auto_collect_goodenough_samples || 40;
  configDirty = false;
  document.getElementById('cfg-save-btn').disabled = true;
}

function setVal(id, val) {
  const el = document.getElementById(id);
  if (el) el.value = (val != null) ? val : '';
}

function updateMcuUnit() {
  const mcu = document.getElementById('cfg-mcu');
  const unit = document.getElementById('cfg-mcu-unit');
  const note = document.getElementById('cfg-mcu-note');
  unit.disabled = mcu.disabled || (!mcu.checked && !!unit.value);
  note.classList.toggle('invalid', !unit.value);
  note.textContent = !unit.value ? '配置中的单位无效，请重新选择并保存。' :
    mcu.checked ? '请与电控保持一致。保存后，下次启动任务时生效。' :
    '使用串口接收时间，保留上次选择的单位。';
}

function cfgChanged() {
  configDirty = true;
  updateMcuUnit();
  document.getElementById('cfg-save-btn').disabled = false;
}

async function saveConfig() {
  const unit = document.getElementById('cfg-mcu-unit').value;
  if (!unit) { toast('请选择 MCU 时间戳单位'); return; }
  const cfg = {
    device: document.getElementById('cfg-device').value,
    pattern: document.getElementById('cfg-pattern').value,
    pattern_rows: parseInt(document.getElementById('cfg-rows').value)||7,
    pattern_cols: parseInt(document.getElementById('cfg-cols').value)||7,
    square_size: parseFloat(document.getElementById('cfg-square').value)||25,
    camera_calib_save_path: document.getElementById('cfg-cam-save').value,
    handeye_calib_save_path: document.getElementById('cfg-he-save').value,
    Serial: {
      port_name: document.getElementById('cfg-serial-port').value,
      use_mcu_timestamp: document.getElementById('cfg-mcu').checked,
      mcu_timestamp_unit: unit,
      timeshift_cam_imu: Number(document.getElementById('cfg-shift').value),
      baud_rate: parseInt(document.getElementById('cfg-serial-baud').value)||921600
    },
    HIK: {
      exposure_time: parseInt(document.getElementById('cfg-hik-exp').value)||2000,
      gain: Number(document.getElementById('cfg-hik-gain').value)
    },
    IMG: {
      images_path: document.getElementById('cfg-img-path').value
    },
    auto_collect_interval_ms: parseInt(document.getElementById('cfg-ac-int').value)||50,
    auto_collect_param_distance: parseFloat(document.getElementById('cfg-ac-dist').value)||0.2,
    auto_collect_sharpness_threshold: parseFloat(document.getElementById('cfg-sharp').value)||40,
    auto_collect_goodenough_samples: parseInt(document.getElementById('cfg-good').value)||40
  };
  try {
    const r = await fetch('/api/config', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(cfg)
    });
    if (r.ok) {
      await fetchConfig();
      toast('配置已保存，修改相机设置后请重启工作台');
    } else toast(await r.text());
  } catch(e) { toast('保存失败: '+e.message); }
}

async function startTask() {
  if (!currentTask) { toast('请先选择任务'); return; }
  if (configDirty && /^(handeye|timeshift)_/.test(currentTask)) {
    toast('请先保存右侧配置再开始'); return;
  }
  try {
    const r = await fetch('/api/tasks/start', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({task_type: currentTask})
    });
    const txt = await r.text();
    if (r.ok) { toast('启动指令已提交'); fetchSession(); }
    else { toast('启动失败: '+txt); fetchSession(); }
  } catch(e) { toast('请求失败'); }
}

async function stopTask() {
  try {
    await fetch('/api/tasks/stop', {method: 'POST'});
    toast('已发送停止指令');
    fetchSession();
  } catch(e) {}
}

async function recalTask() {
  if (!currentTask) return;
  let recalId = currentTask;
  if (currentTask === 'intrinsic_calibration') recalId = 'intrinsic_recalibration';
  else if (currentTask === 'handeye_calibration') recalId = 'handeye_recalibration';
  currentTask = recalId;
  await startTask();
}

async function sendAction(action) {
  try {
    const r = await fetch('/api/tasks/action', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action: action})
    });
    const txt = await r.text();
    toast(txt || action);
    fetchSession();
  } catch(e) { toast('请求失败'); }
}

async function reviewAction(action) {
  try {
    const r = await fetch('/api/tasks/action', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action: action})
    });
    const txt = await r.text();
    toast(txt || 'OK');
    document.getElementById('review-modal').classList.remove('show');
    fetchSession();
  } catch(e) { toast('请求失败'); }
}

// ---- UI update ----
function updateUI() {
  const timingActive = session.task_type?.startsWith('timeshift_') &&
    ['running','computing','review_pending'].includes(session.state);
  if (timingActive) currentTask = session.task_type;
  document.querySelectorAll('#right input,#right select').forEach(el => el.disabled = !!timingActive);
  updateMcuUnit();
  document.getElementById('cfg-save-btn').disabled = !!timingActive || !configDirty;
  if (reviewingOffset && session.state === 'succeeded' && !configDirty) fetchConfig();
  reviewingOffset = timingActive && session.state === 'review_pending';
  const dot = document.getElementById('dot');
  dot.className = 'dot' + (session.state === 'idle' ? '' : '');

  document.getElementById('hdr-device').textContent = session.device_type || '--';
  document.getElementById('hdr-phase').textContent = session.phase || '空闲';
  document.getElementById('hdr-uptime').textContent = (session.uptime_s || 0) + 's';

  // serial status
  const serEl = document.getElementById('hdr-serial');
  const st = session.serial_status || 'closed';
  if (st === 'open') {
    serEl.textContent = '已连接';
    serEl.style.color = '#a6e3a1';
  } else if (st === 'failed') {
    serEl.textContent = '打开失败';
    serEl.style.color = '#f38ba8';
    serEl.title = session.serial_error_message || '';
  } else {
    serEl.textContent = '未启用';
    serEl.style.color = '#6c7086';
    serEl.title = '';
  }

  const panel = document.getElementById('serial-feedback');
  panel.hidden = st !== 'open';
  if (!panel.hidden) {
    serEl.title = '';
    const f = session.feedback;
    const warning = f?.unit_mismatch || (f?.use_mcu_timestamp && f.stale);
    panel.classList.toggle('warning', !!warning);
    const label = '哨兵 · 45 B · 小 yaw · ';
    if (!f) {
      panel.textContent = label + '等待合法反馈帧';
    } else {
      const deg = x => (x * 180 / Math.PI).toFixed(2) + '°';
      const age = (f.age & 128) ? (f.age & 127) + ' ms' : '未提供';
      const unit = value => value === 'us' ? 'µs' : value === 'ms' ? 'ms' : '待确认';
      const source = f.use_mcu_timestamp === false ? '按主机接收时间对齐' : '配置 '+unit(f.timestamp_unit);
      const rate = f.stale ? '超过 500 ms 无新姿态' : !f.ticks_per_second ? '等待连续姿态测速' :
        '实测 '+Math.round(f.ticks_per_second).toLocaleString('zh-CN')+' 计数/秒 · 推测 '+unit(f.detected_unit)+
        ' · 姿态更新 '+f.pose_hz.toFixed(1)+' Hz';
      if (warning) {
        serEl.textContent = f.unit_mismatch ? '单位不匹配' : '计数未更新';
        serEl.style.color = '#f38ba8';
      }
      const rawUnit = f.use_mcu_timestamp === false || f.unit_mismatch ? '（原始计数）' : unit(f.timestamp_unit);
      panel.textContent = label + source + ' · ' + rate +
        ' · 重复 '+(f.duplicates ?? 0)+' 帧 · 乱序 '+(f.out_of_order ?? 0)+' 帧\n'+
        '最近一帧 MCU ' + f.tick + ' ' + rawUnit + ' · ' +
        (f.valid ? '组包年龄 ' + age : '姿态无效或超龄，已跳过') +
        ' · Yaw / Pitch / Roll ' + [f.yaw, f.pitch, f.roll].map(deg).join(' / ') +
        ' · Yaw / Pitch 角速度 ' + f.yaw_rate.toFixed(2) + ' / ' +
        f.pitch_rate.toFixed(2) + ' rad/s';
    }
  }

  // stream
  if (!knownStream && session.state !== 'idle') {
    document.getElementById('video-placeholder').style.display = 'none';
    document.getElementById('stream-img').style.display = 'block';
    document.getElementById('stream-img').src = '/stream?window=workbench&t='+Date.now();
    document.getElementById('stream-hud').style.display = 'block';
    knownStream = true;
  }
  if (session.state === 'idle') {
    document.getElementById('stream-hud').textContent = '等待任务启动';
  } else {
    document.getElementById('stream-hud').textContent =
      '阶段: '+session.phase+' | 样本: '+session.sample_count+
      (session.task_type === 'intrinsic_calibration' ? '/'+session.goodenough_samples : '')+
      (session.task_type === 'handeye_calibration' ? ' | 手动采集' : '')+
      (session.auto_collect ? ' | 自动采集中' : '');
  }

  // action buttons
  const allowed = session.allowed_actions || [];
  const aa = (id, v) => { const b = document.getElementById(id); if (b) b.disabled = !v; };
  aa('act-collect', allowed.includes('collect'));
  aa('act-auto', allowed.includes('toggle_auto_collect'));
  aa('act-skip', allowed.includes('skip'));
  aa('act-compute', allowed.includes('compute'));
  aa('act-reset', allowed.includes('reset'));

  // auto collect button text
  const ab = document.getElementById('act-auto');
  if (ab) {
    ab.hidden = session.task_type !== 'intrinsic_calibration';
    ab.textContent = session.auto_collect ? '自动采集:开' : '自动采集:关';
  }

  // task cards
  document.getElementById('btn-start').disabled = !(session.state === 'idle' ||
    session.state === 'succeeded' || session.state === 'failed' || session.state === 'stopped');
  document.getElementById('btn-stop').disabled = (session.state === 'idle' ||
    session.state === 'succeeded' || session.state === 'failed' || session.state === 'stopped');

  // update task card statuses
  taskDefs.forEach(t => {
    const card = document.getElementById('task-'+t.id);
    if (!card) return;
    const st = card.querySelector('.status');
    if (session.task_type === t.id && session.state !== 'idle') {
      st.textContent = session.state === 'running' ? '运行中' :
                       session.state === 'review_pending' ? '待确认' :
                       session.state === 'succeeded' ? '已完成' :
                       session.state === 'failed' ? '失败' :
                       session.state === 'stopped' ? '已停止' : session.state;
      st.className = 'status ' + (
        session.state === 'running' ? 'status-running' :
        session.state === 'review_pending' ? 'status-running' :
        session.state === 'succeeded' ? 'status-done' :
        'status-err');
    } else {
      st.textContent = '可启动'; st.className = 'status status-ready';
    }
  });

  // review modal
  if (session.state === 'review_pending' && !timingActive) {
    document.getElementById('review-modal').classList.add('show');
    document.getElementById('new-intrinsics').textContent =
      'camera_matrix: '+JSON.stringify(session.new_camera_matrix)+'\n'+
      'distort_coeffs: '+JSON.stringify(session.new_distort_coeffs);
    document.getElementById('old-intrinsics').textContent =
      'camera_matrix: '+JSON.stringify(session.old_camera_matrix)+'\n'+
      'distort_coeffs: '+JSON.stringify(session.old_distort_coeffs);
  } else {
    document.getElementById('review-modal').classList.remove('show');
  }

  updateGuide();

  // results area
  if (session.result_path) {
    document.getElementById('result-area').innerHTML =
      '<div class="result-block"><span class="label">结果文件</span> '+
      '<span class="value">'+esc(session.result_path)+'</span></div>';
  } else {
    document.getElementById('result-area').textContent = '';
  }

  // logs
  if (session.recent_logs && session.recent_logs.length > 0) {
    const lp = document.getElementById('log-panel');
    lp.innerHTML = session.recent_logs.map(l =>
      '<div class="line">'+esc(l)+'</div>').join('');
    lp.scrollTop = lp.scrollHeight;
  }
}

// keyboard shortcuts
document.body.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (session.task_type?.startsWith('timeshift_')) {
    if (e.key === 'Escape' && session.allowed_actions.includes('stop')) stopTask();
    if (e.key === 'c' && session.allowed_actions.includes('compute')) sendAction('compute');
    if (e.key === 'r' && session.allowed_actions.includes('reset')) sendAction('reset');
    return;
  }
  let code;
  if (e.key === 'Escape') code = 27;
  else if (e.key === 'Enter') code = 13;
  else if (e.key === 'Backspace') code = 8;
  else if (e.key.length === 1) code = e.key.charCodeAt(0);
  else return;
  // 工作台动作走同一 API，避免 /key 和 /api/tasks/action 重复执行。
  if (code === 27) { stopTask(); return; }
  if (e.key === 's') { sendAction('collect'); return; }
  if (e.key === 'a') { sendAction('toggle_auto_collect'); return; }
  if (e.key === 'c') { sendAction('compute'); return; }
  if (e.key === 'r') { sendAction('reset'); return; }
  fetch('/key', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({key: code})
  }).catch(() => {});
});

init();
</script>
</body>
</html>)html";

} // namespace qd
