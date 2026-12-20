const API = window.POCKETBOT_API || 'http://127.0.0.1:8765';
const $ = (id) => document.getElementById(id);
let fieldData = null;
let lastResult = null;
let playbackTimer = null;
let playbackState = null;
let playbackActions = [];
let playbackIndex = 0;
let playbackHistory = [];
let petoiActionSequence = [];
let petoiPosition = {x:0, y:0};
let petoiHeading = 'E';
let petoiTimer = null;
let petoiRoute = [];
let petoiEntryNode = null;
let petoiStatus = 'Petoi is waiting on the outer grid.';
let petoiCarryingCap = null;
let petoiRecoveryInProgress = false;
let petoiRecoveryPlan = null;
let petoiRecoveryToken = 0;

function nodeId(index) { return `n${String(index).padStart(2, '0')}`; }
function parseNodes(value) { return value.split(',').map(x => x.trim()).filter(Boolean); }

function extendedGridSize(field) { return {width:field.rows + 2, height:field.columns + 2}; }

function petoiPositionFromNode(field, value) {
  const size = extendedGridSize(field);
  const match = /^p(\d{1,2})$/i.exec(value.trim());
  const index = match ? Number(match[1]) - 1 : -1;
  if (index < 0 || index >= size.width * size.height) return null;
  return {x:index % size.width, y:Math.floor(index / size.width)};
}

function petoiNodeLabel(field, position=petoiPosition) {
  const size = extendedGridSize(field);
  return `p${String(position.y * size.width + position.x + 1).padStart(2,'0')}`;
}

function fieldNodeGridPosition(field, node) {
  const index = Number(node.slice(1));
  return {x:Math.floor(index / field.columns) + 1, y:(index % field.columns) + 1};
}

function nextPetoiCapNode(field) {
  const caps = parseNodes($('caps').value);
  const robots = requestBody().robots;
  const boundary = field.nodes.filter(node => Math.floor(Number(node.slice(1)) / field.columns) === field.rows - 1);
  return boundary.find(node => !caps.includes(node) && !robots.some(robot => robot.node === node)) || null;
}

function perimeterPath(field, target, start=petoiPosition) {
  const size = extendedGridSize(field);
  const maxX = size.width - 1, maxY = size.height - 1;
  const key = p => `${p.x},${p.y}`;
  const queue = [{...start}];
  const previous = new Map([[key(start), null]]);
  let end = null;
  while (queue.length) {
    const p = queue.shift();
    if (p.x === target.x && p.y === target.y) { end = p; break; }
    for (const [dx,dy] of [[1,0],[-1,0],[0,1],[0,-1]]) {
      const next = {x:p.x+dx,y:p.y+dy};
      if (next.x < 0 || next.y < 0 || next.x > maxX || next.y > maxY || previous.has(key(next))) continue;
      previous.set(key(next), p);
      queue.push(next);
    }
  }
  if (!end) return [];
  const path = [];
  for (let p=end; p && key(p)!==key(start); p=previous.get(key(p))) path.push(p);
  return path.reverse();
}

function startPetoiDelivery() {
  if (petoiTimer || petoiRoute.length) return;
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  if (!field || Number($('remaining').value) <= 0) { drawBoard(); return; }
  const caps = parseNodes($('caps').value);
  if (caps.length >= 4) { petoiStatus = 'Petoi paused: four caps are already on the field.'; drawBoard(); return; }
  const node = nextPetoiCapNode(field);
  if (!node) { petoiStatus = 'Petoi paused: no free entry node remains on the field edge.'; drawBoard(); return; }
  const entry = fieldNodeGridPosition(field, node);
  const outside = {x:field.rows + 1, y:entry.y};
  petoiEntryNode = node;
  petoiCarryingCap = 'waiting-cap';
  petoiRoute = [...perimeterPath(field, outside), entry, outside];
  petoiActionSequence = petoiRoute.map(step => `move to ${petoiNodeLabel(field, step)}`);
  $('result').innerHTML = `<div class="small fw-semibold mb-2">Action sequence</div><ol class="small ps-4">${petoiActionSequence.map((action,i)=>`<li class="petoi-action">Action ${i+1}: Petoi · ${action}</li>`).join('')}${playbackActions.slice(playbackIndex).map((action,i)=>`<li>Action ${petoiActionSequence.length+i+1}: Pocketbot ${action.robot_id} · ${action.action}${action.pushed_cap ? ' · cap push' : ''}</li>`).join('')}</ol>`;
  petoiStatus = `Petoi walking to deliver a cap at ${node}.`;
  drawBoard();
}

function finishPetoiRoute() {
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  if (petoiRecoveryInProgress && petoiRecoveryPlan) {
    const recoveredPlan = petoiRecoveryPlan.result;
    petoiRecoveryInProgress = false;
    petoiRecoveryPlan = null;
    petoiEntryNode = null;
    petoiStatus = 'Petoi finished recovery and is waiting at its final node. Pocketbot is continuing.';
    drawBoard();
    showResult(recoveredPlan, false);
    return;
  }
  if (petoiEntryNode) {
    petoiEntryNode = null;
    petoiCarryingCap = null;
  }
  petoiStatus = Number($('remaining').value) > 0 && parseNodes($('caps').value).length >= 4
    ? 'Petoi is waiting: four caps are on the field.'
    : Number($('remaining').value) > 0
      ? 'Petoi is ready to continue. Press Play or Step.'
      : `Petoi finished at ${fieldData ? petoiNodeLabel(fieldData.fields.find(item => item.field_id === $('field').value)) : 'its final node'}.`;
  drawBoard();
}

function advancePetoi() {
  if (!petoiRoute.length) { finishPetoiRoute(); return; }
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  const previousPosition = petoiPosition;
  const next = petoiRoute.shift();
  petoiPosition = {x:next.x,y:next.y};
  const headingByDelta = {'0,-1':'N','1,0':'E','0,1':'S','-1,0':'W'};
  petoiHeading = headingByDelta[`${petoiPosition.x-previousPosition.x},${petoiPosition.y-previousPosition.y}`] || petoiHeading;
  if (next.event === 'pick' && petoiRecoveryPlan) {
    petoiCarryingCap = petoiRecoveryPlan.capId;
    petoiStatus = `Petoi picked up the cap at ${petoiRecoveryPlan.source}; carrying it to ${petoiRecoveryPlan.destination}.`;
  }
  if (next.event === 'drop' && petoiRecoveryPlan) {
    const caps = requestBody().active_caps;
    const cap = caps.find(item => item.track_id === petoiRecoveryPlan.capId);
    if (cap) cap.node = petoiRecoveryPlan.destination;
    $('caps').value = caps.map(item => item.node).join(',');
    petoiCarryingCap = null;
    petoiStatus = `Petoi placed the cap at ${petoiRecoveryPlan.destination}; Pocketbot will plan from here.`;
  }
  if (petoiEntryNode && field && petoiPosition.x === field.rows && petoiPosition.y === fieldNodeGridPosition(field, petoiEntryNode).y) {
    const currentCaps = parseNodes($('caps').value);
    const currentGoals = parseNodes($('goals').value);
    const nextGoal = field.goals.find(goal => !currentGoals.includes(goal)) || field.nodes.find(goal => !currentGoals.includes(goal));
    $('caps').value = [...currentCaps, petoiEntryNode].join(',');
    if (nextGoal) $('goals').value = [...currentGoals, nextGoal].join(',');
    $('remaining').value = Math.max(0, Number($('remaining').value) - 1);
    petoiCarryingCap = null;
    $('result-badge').className = 'badge text-bg-light';
    $('result-badge').textContent = 'Ready';
    $('result').innerHTML = '<p class="text-secondary mb-0">Petoi delivered a cap. Press Play or Step to continue with another waiting cap.</p>';
    petoiStatus = `Petoi placed a cap at ${petoiEntryNode}; walking back on the gray grid.`;
  }
  drawBoard();
  if (!petoiRoute.length) finishPetoiRoute();
}

function playPetoi() {
  if (petoiTimer) return;
  if (!petoiRoute.length && Number($('remaining').value) > 0 && !petoiRecoveryInProgress) {
    startPetoiDelivery();
    return;
  }
  if (!petoiRoute.length) { petoiStatus = 'Petoi has no queued action.'; drawBoard(); return; }
  petoiStatus = 'Petoi is moving.';
  drawBoard();
  petoiTimer = setInterval(advancePetoi, 500);
}

function stepPetoi() {
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  if (!petoiRoute.length && Number($('remaining').value) > 0 && !petoiRecoveryInProgress) {
    startPetoiDelivery();
    if (petoiTimer) clearInterval(petoiTimer);
    petoiTimer = null;
  }
  if (petoiRoute.length) advancePetoi();
}

function resetPetoi() {
  petoiRecoveryToken += 1;
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  if (petoiCarryingCap && petoiCarryingCap !== 'waiting-cap' && petoiRecoveryPlan) {
    const body = requestBody();
    const cap = body.active_caps.find(item => item.track_id === petoiCarryingCap);
    if (cap) cap.node = petoiRecoveryPlan.source;
    $('caps').value = body.active_caps.map(item => item.node).join(',');
  }
  petoiRoute = [];
  petoiEntryNode = null;
  petoiCarryingCap = null;
  petoiRecoveryInProgress = false;
  petoiRecoveryPlan = null;
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  petoiPosition = field ? petoiPositionFromNode(field, $('petoi-start-node').value) || {x:0,y:0} : {x:0,y:0};
  petoiHeading = 'E';
  petoiStatus = `Petoi reset to ${field ? petoiNodeLabel(field) : 'p01'}.`;
  drawBoard();
}

async function startPetoiRecovery(originalResult) {
  if (petoiRecoveryInProgress) return;
  const recoveryToken = ++petoiRecoveryToken;
  petoiRecoveryInProgress = true;
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  petoiRoute = [];
  petoiEntryNode = null;
  petoiCarryingCap = null;
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  if (!field) { petoiRecoveryInProgress = false; showResult(originalResult, false); return; }
  petoiStatus = 'Pocketbot has no route. Petoi is checking cap pickup and placement options.';
  $('result-badge').className = 'badge text-bg-info';
  $('result-badge').textContent = 'Petoi recovery';
  $('result').innerHTML = '<p class="text-secondary mb-0">Petoi is searching for a cap placement that Pocketbot can continue from.</p>';
  drawBoard();

  const body = requestBody();
  const goalNeighbors = field.edges.flatMap(([a,b]) => body.goals.includes(a) ? [b] : body.goals.includes(b) ? [a] : []);
  const orderedNodes = [...new Set([...goalNeighbors, ...field.nodes])];
  const robotNodes = new Set(body.robots.map(robot => robot.node));
  let selected = null;
  for (const cap of body.active_caps) {
    const occupiedByOtherCaps = new Set(body.active_caps.filter(item => item.track_id !== cap.track_id).map(item => item.node));
    for (const destination of orderedNodes) {
      if (destination === cap.node || robotNodes.has(destination) || occupiedByOtherCaps.has(destination)) continue;
      const candidate = {...body, run_id:`${body.run_id}-petoi`, active_caps:body.active_caps.map(item => item.track_id === cap.track_id ? {...item,node:destination} : {...item})};
      try {
        const result = await api('/api/v2/plan', {method:'POST', body:JSON.stringify(candidate)});
        if (recoveryToken !== petoiRecoveryToken) return;
        if (result.status === 'planned') { selected = {capId:cap.track_id, source:cap.node, destination, result}; break; }
      } catch (_) { if (recoveryToken !== petoiRecoveryToken) return; }
    }
    if (selected) break;
  }
  if (recoveryToken !== petoiRecoveryToken) return;
  if (!selected) {
    petoiRecoveryInProgress = false;
    petoiStatus = 'Petoi checked every free field node for a single-cap move, but Pocketbot still has no valid plan. The current setup may need more than one cap repositioned.';
    drawBoard();
    showResult(originalResult, false);
    return;
  }

  const source = fieldNodeGridPosition(field, selected.source);
  const destination = fieldNodeGridPosition(field, selected.destination);
  const toSource = perimeterPath(field, source, petoiPosition);
  const toDestination = perimeterPath(field, destination, source);
  const grid = extendedGridSize(field);
  const maxX = grid.width - 1, maxY = grid.height - 1;
  const outside = [{x:0,y:destination.y},{x:maxX,y:destination.y},{x:destination.x,y:0},{x:destination.x,y:maxY}]
    .sort((a,b)=>Math.abs(a.x-destination.x)+Math.abs(a.y-destination.y)-Math.abs(b.x-destination.x)-Math.abs(b.y-destination.y))[0];
  const toOutside = perimeterPath(field, outside, destination);
  const route = toSource.length ? [...toSource] : [{...source}];
  route[route.length-1] = {...route[route.length-1], event:'pick'};
  const deliveryPath = toDestination.slice(1);
  if (deliveryPath.length) deliveryPath[deliveryPath.length-1] = {...deliveryPath[deliveryPath.length-1], event:'drop'};
  petoiRoute = [...route, ...deliveryPath, ...toOutside];
  petoiActionSequence = petoiRoute.map(step => step.event === 'pick' ? `pick up cap at ${selected.source}` : step.event === 'drop' ? `place cap at ${selected.destination}` : `move to ${petoiNodeLabel(field, step)}`);
  petoiRecoveryPlan = selected;
  petoiStatus = `Petoi is walking to pick up the cap at ${selected.source}.`;
  drawBoard();
}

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
    robots, active_caps:caps, goals:parseNodes($('goals').value),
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
  const gridWidth = field.rows + 2, gridHeight = field.columns + 2;
  $('petoi-start-help').textContent = `Expanded grid nodes: p01–p${String(gridWidth*gridHeight).padStart(2,'0')}.`;
  const width = gridWidth * 100, height = gridHeight * 100;
  const pos = node => { const i = Number(node.slice(1)); const row = Math.floor(i / field.columns), column = i % field.columns; return [50 + (row + 1) * 100, 50 + (column + 1) * 100]; };
  const outerEdges = [];
  for (let y=0; y<gridHeight; y++) for (let x=0; x<gridWidth-1; x++) outerEdges.push(`<line class="outer-edge" x1="${50+x*100}" y1="${50+y*100}" x2="${50+(x+1)*100}" y2="${50+y*100}"/>`);
  for (let x=0; x<gridWidth; x++) for (let y=0; y<gridHeight-1; y++) outerEdges.push(`<line class="outer-edge" x1="${50+x*100}" y1="${50+y*100}" x2="${50+x*100}" y2="${50+(y+1)*100}"/>`);
  const outerNodes = [];
  for (let y=0; y<gridHeight; y++) for (let x=0; x<gridWidth; x++) {
    const inField = x>=1 && x<=field.rows && y>=1 && y<=field.columns;
    if (!inField) outerNodes.push(`<circle class="outer-node" cx="${50+x*100}" cy="${50+y*100}" r="3.5"/>`);
  }
  const edges = field.edges.map(([a,b]) => {const [x1,y1]=pos(a),[x2,y2]=pos(b);return `<line class="edge" x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}"/>`;}).join('');
  const targetGoals = parseNodes($('goals').value).filter(node => field.nodes.includes(node));
  const goals = targetGoals.map(n => {const [x,y]=pos(n);const r=26;const points=Array.from({length:6},(_,i)=>{const a=(Math.PI/3)*i;return `${x+Math.cos(a)*r},${y+Math.sin(a)*r}`}).join(' ');return `<polygon class="goal" points="${points}"/><text x="${x}" y="${y+4}" text-anchor="middle" font-size="9" fill="#247449">G</text>`;}).join('');
  const caps = state.active_caps.filter(c => c.track_id !== petoiCarryingCap).map((c,i) => {const [x,y]=pos(c.node);return `<circle class="cap" cx="${x}" cy="${y}" r="9.75"/><text x="${x}" y="${y+3}" text-anchor="middle" font-size="7">${i+1}</text>`;}).join('');
  const direction = {N:[0,-1],E:[1,0],S:[0,1],W:[-1,0]};
  const showQr = $('show-robot-qr')?.checked;
  const headingAngle = {N:0,E:90,S:180,W:270};
  const robotMarkers = state.robots.map(robot => {const [x,y]=pos(robot.node);const [dx,dy]=direction[robot.heading] || [0,-1];const tag=showQr?`<image href="/assets/robot-tags/pocketbot-${robot.id}.png" x="${x-12}" y="${y-12}" width="24" height="24" transform="rotate(${headingAngle[robot.heading]||0} ${x} ${y})" preserveAspectRatio="xMidYMid meet"/>`:'';const idLabel=showQr?'':`<text class="robot-id-label" x="${x}" y="${y}" text-anchor="middle" dominant-baseline="central">${robot.id}</text>`;const arrowX=x+dx*23;const arrowY=y+dy*23;return `<g class="graph-robot"><rect class="robot" x="${x-13}" y="${y-13}" width="26" height="26" rx="4"/>${tag}${idLabel}<text class="robot-heading-arrow" x="${arrowX}" y="${arrowY}" text-anchor="middle" dominant-baseline="central">${arrows[robot.heading] || '↑'}</text></g>`;}).join('');
  const nodes = field.nodes.map(n => {const [x,y]=pos(n);return `<circle class="node" cx="${x}" cy="${y}" r="4"/>`;}).join('');
  const nodeLabels = field.nodes.map(n => {const [x,y]=pos(n);return `<g class="node-label-group"><rect x="${x-18}" y="${y-30}" width="36" height="16" rx="3"/><text x="${x}" y="${y-18}" text-anchor="middle" class="graph-node-label">${n}</text></g>`;}).join('');
  const petoiX = 50 + petoiPosition.x*100, petoiY = 50 + petoiPosition.y*100;
  const petoiDirection = direction[petoiHeading] || [1,0];
  const petoiCap = petoiCarryingCap ? `<circle class="petoi-carried-cap" cx="${petoiX+14}" cy="${petoiY-14}" r="8"/>` : '';
  const petoiMarker = `<g class="petoi-map-marker"><rect x="${petoiX-18}" y="${petoiY-18}" width="36" height="36" rx="7"/><text x="${petoiX}" y="${petoiY+1}" text-anchor="middle" dominant-baseline="central">P</text>${petoiCap}<text class="petoi-heading-arrow" x="${petoiX+petoiDirection[0]*25}" y="${petoiY+petoiDirection[1]*25}" text-anchor="middle" dominant-baseline="central">${arrows[petoiHeading] || '→'}</text><text class="petoi-node-id" x="${petoiX}" y="${petoiY+31}" text-anchor="middle">${petoiNodeLabel(field)}</text></g>`;
  $('board').innerHTML = `<svg class="graph-board" viewBox="0 0 ${width} ${height}" role="img" aria-label="Expanded field grid with Pocketbot field and Petoi outer grid">${outerEdges.join('')}${outerNodes.join('')}${edges}${nodes}${goals}${caps}${robotMarkers}${petoiMarker}${nodeLabels}</svg><div class="d-flex align-items-center justify-content-between mt-2"><div id="petoi-status" class="small text-secondary" aria-live="polite">${petoiStatus}</div><div class="d-flex flex-wrap gap-2"><button id="plan-play" class="btn btn-sm btn-primary">${playbackTimer ? 'Pause' : 'Play'}</button><button id="plan-back" class="btn btn-sm btn-outline-primary" title="Step back">Step Back</button><button id="plan-forward" class="btn btn-sm btn-outline-primary" title="Step forward">Step Forward</button><button id="plan-reset" class="btn btn-sm btn-outline-secondary">Reset</button></div></div><div id="playback-control" class="playback-control mt-1 small text-secondary" aria-live="polite">${playbackState ? 'Pocketbot plan is playing…' : 'Pocketbot planner simulation'}</div><details class="field-reference mt-3"><summary class="small fw-semibold">Show original A3 field pattern</summary><img class="field-pattern mt-2" src="/assets/field-patterns/${image}" alt="Original ${field.columns} by ${field.rows} A3 field pattern"></details><div class="robot-heading-list mt-3" aria-live="polite">${headingList || '<span class="small text-secondary">No Pocketbots selected.</span>'}</div><div class="form-check form-switch mt-3"><input class="form-check-input" type="checkbox" role="switch" id="show-robot-qr" ${showQr ? 'checked' : ''}><label class="form-check-label small" for="show-robot-qr">Show printed robot tags</label></div>`;
  $('show-robot-qr').addEventListener('change', drawBoard);
  $('plan-play').addEventListener('click', playAll);
  $('plan-back').addEventListener('click', stepBack);
  $('plan-forward').addEventListener('click', stepAll);
  $('plan-reset').addEventListener('click', resetAll);
}

function showResult(data, allowPetoiRecovery = true) {
  lastResult = data;
  if (data.status === 'no_plan' && allowPetoiRecovery) {
    startPetoiRecovery(data);
    return;
  }
  $('result-badge').className = `badge ${data.status === 'planned' ? 'text-bg-success' : data.status === 'invalid' ? 'text-bg-danger' : 'text-bg-warning'}`;
  $('result-badge').textContent = data.status || 'Error';
  if (data.diagnostics?.length) {
    $('result').innerHTML = `<div class="alert alert-danger mb-0"><strong>Input needs attention</strong><ul class="mb-0 mt-2">${data.diagnostics.map(d => `<li>${d.message}</li>`).join('')}</ul></div>`;
    drawBoard(); return;
  }
  const actions = data.robot_plans || [];
  const barriers = data.barriers || [];
  const noPlanMessage = data.status === 'no_plan'
    ? 'Petoi checked free field nodes, including goal nodes, but one cap move was not enough to create a valid Pocketbot route. Check the goals and occupied nodes, or reposition another cap.'
    : '';
  $('result').innerHTML = `<div class="row g-2 mb-3"><div class="col-4"><div class="result-code"><div class="small text-secondary">Actions</div><strong>${actions.length}</strong></div></div><div class="col-4"><div class="result-code"><div class="small text-secondary">Push barriers</div><strong>${barriers.length}</strong></div></div><div class="col-4"><div class="result-code"><div class="small text-secondary">Expanded</div><strong>${data.expanded ?? 0}</strong></div></div></div>
    ${data.note ? `<div class="alert alert-info py-2">${data.note}</div>` : ''}
    ${noPlanMessage ? `<div class="alert alert-warning py-2">${noPlanMessage}</div>` : ''}
    ${actions.length || petoiActionSequence.length ? `<div class="small fw-semibold mb-2">Action sequence</div><ol class="small ps-4">${petoiActionSequence.map((action,i)=>`<li class="petoi-action">Action ${i+1}: Petoi · ${action}</li>`).join('')}${actions.map((a,i)=>`<li>Action ${petoiActionSequence.length+i+1}: Pocketbot ${a.robot_id} · ${a.action}${a.pushed_cap ? ` · pushes ${a.pushed_cap} · recovery barrier` : ''}</li>`).join('')}</ol>` : data.status !== 'no_plan' ? '<p class="text-secondary">No actions required for this state.</p>' : ''}
    ${barriers.length ? `<div class="small fw-semibold">Recovery barriers</div><ul class="small">${barriers.map(b=>`<li>After action ${b.after_action}: wait for vision check (${b.required_robot_ids.join(', ')})</li>`).join('')}</ul>` : ''}`;
  drawBoard();
  playPlan(actions);
}

function playPlan(actions) {
  if (playbackTimer) clearInterval(playbackTimer);
  playbackTimer = null;
  playbackState = requestBody();
  playbackActions = actions;
  playbackIndex = 0;
  drawBoard();
}

function stepPocketbot() {
  if (!playbackState || playbackIndex >= playbackActions.length) return false;
  const action = playbackActions[playbackIndex++];
  const robot = playbackState.robots.find(r => r.id === action.robot_id);
  const turns = {N:{left:'W',right:'E'},E:{left:'N',right:'S'},S:{left:'E',right:'W'},W:{left:'S',right:'N'}};
  if (robot && action.action in (turns[robot.heading] || {})) robot.heading = turns[robot.heading][action.action];
  else if (robot && action.action === 'forward') {
    const field = fieldData.fields.find(f => f.field_id === $('field').value);
    const dx = {E:1,W:-1,N:0,S:0}[robot.heading], dy = {S:1,N:-1,E:0,W:0}[robot.heading];
    robot.node = nodeId(Number(robot.node.slice(1)) + dx * field.columns + dy);
    if (action.pushed_cap) {
      const cap = playbackState.active_caps.find(c => c.track_id === action.pushed_cap);
      if (cap) cap.node = nodeId(Number(cap.node.slice(1)) + dx * field.columns + dy);
    }
  }
  const control = $('playback-control');
  if (control) control.textContent = `Action ${playbackIndex} of ${playbackActions.length}: Pocketbot ${action.robot_id} · ${action.action}${action.pushed_cap ? ' · cap pushed' : ''}`;
  drawBoard();
  return true;
}

function savePlaybackSnapshot() {
  playbackHistory.push({
    playbackState: playbackState ? JSON.parse(JSON.stringify(playbackState)) : null,
    playbackActions: JSON.parse(JSON.stringify(playbackActions)),
    playbackIndex,
    petoiPosition: {...petoiPosition}, petoiHeading, petoiRoute: JSON.parse(JSON.stringify(petoiRoute)),
    petoiEntryNode, petoiStatus, petoiCarryingCap, petoiRecoveryInProgress,
    petoiRecoveryPlan: petoiRecoveryPlan ? JSON.parse(JSON.stringify(petoiRecoveryPlan)) : null,
    petoiActionSequence: [...petoiActionSequence],
    caps: $('caps').value, goals: $('goals').value, remaining: $('remaining').value
  });
  if (playbackHistory.length > 500) playbackHistory.shift();
}

function stepAll() {
  savePlaybackSnapshot();
  if (petoiRoute.length) { advancePetoi(); return; }
  if (!stepPocketbot()) {
    if (Number($('remaining').value) > 0) startPetoiDelivery();
    else {
      playbackHistory.pop();
      petoiStatus = `Plan complete. Petoi remains at ${petoiNodeLabel(fieldData.fields.find(f => f.field_id === $('field').value))}.`;
      drawBoard();
    }
  }
}

function stepBack() {
  if (playbackTimer) clearInterval(playbackTimer);
  playbackTimer = null;
  const snapshot = playbackHistory.pop();
  if (!snapshot) return;
  playbackState = snapshot.playbackState;
  playbackActions = snapshot.playbackActions;
  playbackIndex = snapshot.playbackIndex;
  petoiPosition = snapshot.petoiPosition;
  petoiHeading = snapshot.petoiHeading;
  petoiRoute = snapshot.petoiRoute;
  petoiEntryNode = snapshot.petoiEntryNode;
  petoiStatus = snapshot.petoiStatus;
  petoiCarryingCap = snapshot.petoiCarryingCap;
  petoiRecoveryInProgress = snapshot.petoiRecoveryInProgress;
  petoiRecoveryPlan = snapshot.petoiRecoveryPlan;
  petoiActionSequence = snapshot.petoiActionSequence;
  $('caps').value = snapshot.caps;
  $('goals').value = snapshot.goals;
  $('remaining').value = snapshot.remaining;
  drawBoard();
}

function playAll() {
  if (playbackTimer) {
    clearInterval(playbackTimer);
    playbackTimer = null;
    drawBoard();
    return;
  }
  if (!petoiRoute.length && playbackIndex >= playbackActions.length && Number($('remaining').value) > 0) startPetoiDelivery();
  if (!petoiRoute.length && playbackIndex >= playbackActions.length) {
    petoiStatus = 'Plan complete. Press Plan this phase to create another plan.';
    drawBoard();
    return;
  }
  playbackTimer = setInterval(() => {
    if (!petoiRoute.length && playbackIndex >= playbackActions.length && Number($('remaining').value) <= 0) {
      clearInterval(playbackTimer); playbackTimer = null;
      petoiStatus = `Plan complete. Petoi remains at ${petoiNodeLabel(fieldData.fields.find(f => f.field_id === $('field').value))}.`;
      drawBoard();
      return;
    }
    stepAll();
  }, 450);
  drawBoard();
}

function resetAll() {
  if (playbackTimer) clearInterval(playbackTimer);
  playbackTimer = null;
  playbackState = null;
  playbackActions = [];
  playbackIndex = 0;
  playbackHistory = [];
  petoiActionSequence = [];
  resetPetoi();
  drawBoard();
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
    if (Number($('remaining').value) > 0) startPetoiDelivery();
  } catch (error) {
    $('api-status').className = 'badge rounded-pill text-bg-danger'; $('api-status').textContent = 'API offline';
    $('result').innerHTML = `<div class="alert alert-warning mb-0">Start the Python service to plan. ${error.message}</div>`;
  }
}

$('robot-count').addEventListener('change', () => {robotInputs(); drawBoard();});
['caps','goals'].forEach(id => $(id).addEventListener('input', () => drawBoard()));
$('caps').addEventListener('change', () => {
  if (Number($('remaining').value) > 0) startPetoiDelivery();
});
$('remaining').addEventListener('change', () => {
  drawBoard();
  if (Number($('remaining').value) > 0) startPetoiDelivery();
});
$('field').addEventListener('change', () => {
  petoiRecoveryToken += 1;
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  petoiRoute = [];
  petoiCarryingCap = null;
  petoiRecoveryInProgress = false;
  petoiRecoveryPlan = null;
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  petoiPosition = field ? petoiPositionFromNode(field, $('petoi-start-node').value) || {x:0,y:0} : {x:0,y:0};
  if (field && !petoiPositionFromNode(field, $('petoi-start-node').value)) $('petoi-start-node').value = 'p01';
  petoiHeading = 'E';
  petoiStatus = 'Petoi is waiting on the outer grid.';
  if (field && parseNodes($('goals').value).some(node => !field.nodes.includes(node))) $('goals').value = field.goals.at(-1);
  drawBoard();
  if (Number($('remaining').value) > 0) startPetoiDelivery();
});
$('petoi-start-node').addEventListener('change', () => {
  const field = fieldData?.fields.find(item => item.field_id === $('field').value);
  if (!field) return;
  const position = petoiPositionFromNode(field, $('petoi-start-node').value);
  if (!position) {
    $('petoi-start-node').classList.add('is-invalid');
    $('petoi-start-help').textContent = `Use p01 through p${String(extendedGridSize(field).width*extendedGridSize(field).height).padStart(2,'0')}.`;
    return;
  }
  if (petoiTimer) clearInterval(petoiTimer);
  petoiTimer = null;
  petoiRoute = [];
  petoiPosition = position;
  petoiHeading = 'E';
  petoiStatus = `Petoi start node set to ${petoiNodeLabel(field)}.`;
  $('petoi-start-node').classList.remove('is-invalid');
  drawBoard();
  if (Number($('remaining').value) > 0) startPetoiDelivery();
});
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
