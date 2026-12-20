const API = window.POCKETBOT_API || 'http://127.0.0.1:8765';
const $ = (id) => document.getElementById(id);
let fieldData = null;
let lastResult = null;
let playbackTimer = null;
let playbackState = null;

function nodeId(index) { return `n${String(index).padStart(2, '0')}`; }
function parseNodes(value) { return value.split(',').map(x => x.trim()).filter(Boolean); }

function robotInputs() {
  const count = Number($('robot-count').value);
  const starts = ['n08', 'n10', 'n11'];
  $('robots').innerHTML = Array.from({length: count}, (_, i) => `
    <div class="row g-2 align-items-end mb-2 robot-row">
      <div class="col-3"><label class="form-label small">Robot ID</label><input class="form-control robot-id" type="number" min="20" max="22" value="${20 + i}"></div>
      <div class="col-5"><label class="form-label small">Start node</label><input class="form-control robot-node" value="${starts[i]}"></div>
      <div class="col-4"><label class="form-label small">Heading</label><select class="form-select robot-heading"><option>N</option><option selected>E</option><option>S</option><option>W</option></select></div>
    </div>`).join('');
  $('robots').querySelectorAll('input, select').forEach(input => input.addEventListener('input', drawBoard));
}

function requestBody() {
  const robots = [...document.querySelectorAll('.robot-row')].map(row => ({
    id: Number(row.querySelector('.robot-id').value),
    node: row.querySelector('.robot-node').value.trim(),
    heading: row.querySelector('.robot-heading').value,
    confidence: 1
  }));
  const caps = parseNodes($('caps').value).map((node, i) => ({track_id: `cap-${i + 1}`, node, confidence: 1}));
  return {schema_version:2, run_id:`web-${Date.now()}`, field_id:$('field').value, field_revision:1,
    robots, active_caps:caps, completed_goals:parseNodes($('completed').value),
    remaining_caps:Number($('remaining').value), phase_id:1, recovery_state:'clear', algorithm:$('algorithm').value};
}

function drawBoard(route = []) {
  if (!fieldData) return;
  const field = fieldData.fields.find(f => f.field_id === $('field').value);
  const image = field.columns === 4 ? 'grid_map_3x4_A3.png' : 'grid_map_3x5_A3.png';
  const robots = requestBody().robots;
  const arrows = {N:'↑', E:'→', S:'↓', W:'←'};
  const headingList = robots.map(robot => `<span class="robot-heading-indicator"><span class="heading-arrow" aria-hidden="true">${arrows[robot.heading] || '↑'}</span> Pocketbot ${robot.id}: ${robot.heading}</span>`).join('');
  const state = playbackState || requestBody();
  // Rotate the graph 90 degrees so it reads portrait like the supplied A3 PNG.
  const width = 100 + (field.rows - 1) * 100, height = 100 + (field.columns - 1) * 100;
  const pos = node => { const i = Number(node.slice(1)); const row = Math.floor(i / field.columns), column = i % field.columns; return [50 + row * 100, 50 + column * 100]; };
  const edges = field.edges.map(([a,b]) => {const [x1,y1]=pos(a),[x2,y2]=pos(b);return `<line class="edge" x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}"/>`;}).join('');
  const goals = field.goals.map(n => {const [x,y]=pos(n);const r=26;const points=Array.from({length:6},(_,i)=>{const a=(Math.PI/3)*i;return `${x+Math.cos(a)*r},${y+Math.sin(a)*r}`}).join(' ');return `<polygon class="goal" points="${points}"/><text x="${x}" y="${y+4}" text-anchor="middle" font-size="9" fill="#247449">G</text>`;}).join('');
  const caps = state.active_caps.map((c,i) => {const [x,y]=pos(c.node);return `<circle class="cap" cx="${x}" cy="${y}" r="9.75"/><text x="${x}" y="${y+3}" text-anchor="middle" font-size="7">${i+1}</text>`;}).join('');
  const direction = {N:[0,-1],E:[1,0],S:[0,1],W:[-1,0]};
  const showQr = $('show-robot-qr')?.checked;
  const robotMarkers = state.robots.map(robot => {const [x,y]=pos(robot.node);const [dx,dy]=direction[robot.heading] || [0,-1];const tag=showQr?`<image href="/assets/robot-tags/pocketbot-${robot.id}.png" x="${x-12}" y="${y-12}" width="24" height="24" preserveAspectRatio="xMidYMid meet"/>`:'';const idLabel=showQr?'':`<text class="robot-id-label" x="${x}" y="${y}" text-anchor="middle" dominant-baseline="central">${robot.id}</text>`;const arrowX=x+dx*23;const arrowY=y+dy*23;return `<g class="graph-robot"><rect class="robot" x="${x-13}" y="${y-13}" width="26" height="26" rx="4"/>${tag}${idLabel}<text class="robot-heading-arrow" x="${arrowX}" y="${arrowY}" text-anchor="middle" dominant-baseline="central">${arrows[robot.heading] || '↑'}</text></g>`;}).join('');
  const nodes = field.nodes.map(n => {const [x,y]=pos(n);const robot=state.robots.find(r=>r.node===n);const labelX=robot?.heading==='W'?x+43:x-43;return `<circle class="node" cx="${x}" cy="${y}" r="4"/><g class="node-label-group"><rect x="${labelX-17}" y="${y-7}" width="34" height="15" rx="3"/><text x="${labelX}" y="${y+4}" text-anchor="middle" class="graph-node-label">${n}</text></g>`;}).join('');
  $('board').innerHTML = `<svg class="graph-board" viewBox="0 0 ${width} ${height}" role="img" aria-label="${field.columns} columns by ${field.rows} rows planner graph">${edges}${nodes}${goals}${caps}${robotMarkers}</svg><div id="playback-control" class="playback-control mt-2 small text-secondary" aria-live="polite">${playbackState ? 'Playing plan…' : 'Planner simulation · choose Plan this phase to animate the robots'}</div><details class="field-reference mt-3"><summary class="small fw-semibold">Show original A3 field pattern</summary><img class="field-pattern mt-2" src="/assets/field-patterns/${image}" alt="Original ${field.columns} by ${field.rows} A3 field pattern"></details><div class="robot-heading-list mt-3" aria-live="polite">${headingList || '<span class="small text-secondary">No Pocketbots selected.</span>'}</div><div class="form-check form-switch mt-3"><input class="form-check-input" type="checkbox" role="switch" id="show-robot-qr" ${showQr ? 'checked' : ''}><label class="form-check-label small" for="show-robot-qr">Show printed robot tags</label></div>`;
  $('show-robot-qr').addEventListener('change', drawBoard);
}

function showResult(data) {
  lastResult = data;
  $('result-badge').className = `badge ${data.status === 'planned' ? 'text-bg-success' : data.status === 'invalid' ? 'text-bg-danger' : 'text-bg-warning'}`;
  $('result-badge').textContent = data.status || 'Error';
  if (data.diagnostics?.length) {
    $('result').innerHTML = `<div class="alert alert-danger mb-0"><strong>Input needs attention</strong><ul class="mb-0 mt-2">${data.diagnostics.map(d => `<li>${d.message}</li>`).join('')}</ul></div>`;
    drawBoard(); return;
  }
  const actions = data.robot_plans || [];
  const barriers = data.barriers || [];
  $('result').innerHTML = `<div class="row g-2 mb-3"><div class="col-4"><div class="result-code"><div class="small text-secondary">Actions</div><strong>${actions.length}</strong></div></div><div class="col-4"><div class="result-code"><div class="small text-secondary">Push barriers</div><strong>${barriers.length}</strong></div></div><div class="col-4"><div class="result-code"><div class="small text-secondary">Expanded</div><strong>${data.expanded ?? 0}</strong></div></div></div>
    ${data.note ? `<div class="alert alert-info py-2">${data.note}</div>` : ''}
    ${actions.length ? `<div class="small fw-semibold mb-2">Action sequence</div><ol class="small ps-4">${actions.map((a,i)=>`<li>Action ${i+1}: Pocketbot ${a.robot_id} · ${a.action}${a.pushed_cap ? ` · pushes ${a.pushed_cap} · recovery barrier` : ''}</li>`).join('')}</ol>` : '<p class="text-secondary">No actions required for this state.</p>'}
    ${barriers.length ? `<div class="small fw-semibold">Recovery barriers</div><ul class="small">${barriers.map(b=>`<li>After action ${b.after_action}: wait for vision check (${b.required_robot_ids.join(', ')})</li>`).join('')}</ul>` : ''}`;
  drawBoard();
  playPlan(actions);
}

function playPlan(actions) {
  if (playbackTimer) clearInterval(playbackTimer);
  playbackState = requestBody();
  drawBoard();
  if (!actions.length) { playbackState = null; drawBoard(); return; }
  let index = 0;
  playbackTimer = setInterval(() => {
    if (index >= actions.length) {
      clearInterval(playbackTimer); playbackTimer = null; playbackState = null; drawBoard(); return;
    }
    const action = actions[index++];
    const robot = playbackState.robots.find(r => r.id === action.robot_id);
    const turns = {N:{left:'W',right:'E'},E:{left:'N',right:'S'},S:{left:'E',right:'W'},W:{left:'S',right:'N'}};
    if (robot && action.action in (turns[robot.heading] || {})) robot.heading = turns[robot.heading][action.action];
    else if (robot && action.action === 'forward') {
      const dx = {E:1,W:-1,N:0,S:0}[robot.heading], dy = {S:1,N:-1,E:0,W:0}[robot.heading];
      const nextIndex = Number(robot.node.slice(1)) + dy * fieldData.fields.find(f => f.field_id === $('field').value).columns + dx;
      robot.node = nodeId(nextIndex);
      if (action.pushed_cap) {
        const cap = playbackState.active_caps.find(c => c.track_id === action.pushed_cap);
        if (cap) cap.node = nodeId(Number(cap.node.slice(1)) + dy * fieldData.fields.find(f => f.field_id === $('field').value).columns + dx);
      }
    }
    drawBoard();
    const control = $('playback-control');
    if (control) control.textContent = `Action ${index} of ${actions.length}: Pocketbot ${action.robot_id} · ${action.action}${action.pushed_cap ? ' · cap pushed' : ''}`;
  }, 450);
}

async function api(path, options = {}) {
  const response = await fetch(`${API}${path}`, {headers:{'Content-Type':'application/json'}, ...options});
  const data = await response.json();
  if (!response.ok && !data.status) throw new Error(data.message || `API error ${response.status}`);
  return data;
}

async function init() {
  robotInputs();
  try {
    fieldData = await api('/api/v2/fields');
    $('api-status').className = 'badge rounded-pill text-bg-success'; $('api-status').textContent = 'API ready';
    drawBoard();
  } catch (error) {
    $('api-status').className = 'badge rounded-pill text-bg-danger'; $('api-status').textContent = 'API offline';
    $('result').innerHTML = `<div class="alert alert-warning mb-0">Start the Python service to plan. ${error.message}</div>`;
  }
}

$('robot-count').addEventListener('change', () => {robotInputs(); drawBoard();});
['field','caps','completed'].forEach(id => $(id).addEventListener('change', () => drawBoard()));
$('plan').addEventListener('click', async () => {
  $('plan').disabled = true; $('plan').textContent = 'Planning…';
  try { showResult(await api('/api/v2/plan', {method:'POST', body:JSON.stringify(requestBody())})); }
  catch (error) { $('result').innerHTML = `<div class="alert alert-danger">${error.message}</div>`; }
  finally {$('plan').disabled = false; $('plan').textContent = 'Plan this phase';}
});
document.querySelectorAll('[data-event]').forEach(button => button.addEventListener('click', async () => {
  try {
    const result = await api('/api/v2/transition', {method:'POST', body:JSON.stringify({session_id:'web-preview', event:{type:button.dataset.event}})});
    $('fsm-state').textContent = result.state || 'Transition rejected';
    $('fsm-message').textContent = result.ok ? `${result.history.at(-1).from} → ${result.history.at(-1).event} → ${result.state}` : result.message;
  } catch (error) {$('fsm-message').textContent = error.message;}
}));
init();
