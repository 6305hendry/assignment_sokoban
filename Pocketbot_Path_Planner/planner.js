/* Discrete 4 x 5 line-following, push-only planner for two Pocketbots. No hardware communication.
 *
 * Model (2026-12-16 review):
 * - Every time step, each car does one of: 0 stay, 1 forward one node, 2 rotate 90 deg clockwise,
 *   3 rotate 90 deg counter-clockwise. All cars act at the same time. Moving forward into a cap
 *   pushes it one node further.
 * - Objective: fewest time steps; among those, fewest car actions (non-stay digits).
 * - Conservative collision rules: a car never enters a node that is occupied at the start of the
 *   step (so no following and no swapping), and all destinations of cars and pushed caps differ.
 * - Caps and cars may start on goals.
 * - Petoi acts only at the start (lift caps off the field) and at the end (put them on the goals
 *   that are still empty). Lifting as few caps as possible comes first.
 */
globalThis.PocketPlanner = (() => {
  'use strict';
  const W = 4, H = 5, N = W * H;
  const GOALS = Object.freeze([0,1,2,3,4,5]); // (0..3,0), (0..1,1)
  const MAX_GOALS = 8, MAX_ROBOTS = 2; // matching table is 2^goals; the sequence string has two car digits
  const DIR = [[0,-1],[1,0],[0,1],[-1,0]]; // N E S W, y grows downwards
  const OP_NAMES = Object.freeze(['停','前進','順轉','逆轉']);
  const BIG = 1000; // cost = steps * BIG + actions (lexicographic)
  const xy = n => [n % W, Math.floor(n / W)];
  function neighbor(n, d) {
    const [x,y] = xy(n), [dx,dy] = DIR[d];
    return x+dx>=0 && x+dx<W && y+dy>=0 && y+dy<H ? (y+dy)*W+x+dx : -1;
  }
  const opposite = d => (d+2)%4;
  const manhattan = (a,b) => Math.abs(a%W-b%W)+Math.abs(Math.floor(a/W)-Math.floor(b/W));
  const turns = (a,b) => Math.min((a-b+4)%4,(b-a+4)%4);
  const clone = s => ({robots:s.robots.map(r=>({n:r.n,d:r.d})), caps:[...s.caps].sort((a,b)=>a-b)});
  const goalCount = (s,goals) => s.caps.filter(n=>goals.includes(n)).length;
  const capsHome = (s,goals) => s.caps.every(n=>goals.includes(n));
  // Finished: every cap on a goal, and no car parked on a goal that the Petoi still has to fill.
  function done(s,goals) {
    if(!capsHome(s,goals)) return false;
    return !s.robots.some(r=>goals.includes(r.n) && !s.caps.includes(r.n));
  }
  const solved = (s,goals) => s.caps.length===goals.length && done(s,goals);
  function validate(s, goals) {
    const nodes=[...s.caps,...s.robots.map(r=>r.n)];
    if(goals.length<1 || goals.length>MAX_GOALS) throw Error(`終點數量需為 1 到 ${MAX_GOALS} 個`);
    if(s.caps.length!==goals.length) throw Error(`瓶蓋數量（${s.caps.length}）需等於終點數量（${goals.length}）`);
    if(s.robots.length<1 || s.robots.length>MAX_ROBOTS) throw Error(`車輛數量需為 1 到 ${MAX_ROBOTS} 台`);
    if(nodes.some(n=>!Number.isInteger(n)||n<0||n>=N) || new Set(nodes).size!==nodes.length) throw Error('物體位置重疊或超出地圖');
    if(new Set(goals).size!==goals.length || goals.some(n=>!Number.isInteger(n)||n<0||n>=N)) throw Error('終點位置無效');
    if(s.robots.some(r=>!Number.isInteger(r.d)||r.d<0||r.d>3)) throw Error('車輛朝向無效');
  }
  const validateInitial = validate; // caps and cars may start on goals

  // ---------- Lower bounds shared by both searches ----------
  const distanceCache=new Map();
  function reverseDistances(goals) {
    const k=goals.join(',');
    if(!distanceCache.has(k)) distanceCache.set(k,goals.map(goal=>{
      // Fewest pushes from each node to `goal`; the pushing car must stand inside the map.
      const dist=Array(N).fill(Infinity), q=[goal]; dist[goal]=0;
      for(let i=0;i<q.length;i++) for(let d=0;d<4;d++) {
        const prev=neighbor(q[i],opposite(d)), stand=prev>=0?neighbor(prev,opposite(d)):-1;
        if(stand>=0 && dist[prev]===Infinity) {dist[prev]=dist[q[i]]+1;q.push(prev);}
      }
      return dist;
    }));
    return distanceCache.get(k);
  }
  // Every cap must reach its own goal. `sum` = cheapest assignment (total pushes);
  // `max` = assignment with the smallest longest push distance (each cap moves at most once per step).
  function matchCaps(caps,goals,dist) {
    const size=1<<goals.length;
    let sum=new Float64Array(size).fill(Infinity), mx=new Float64Array(size).fill(Infinity);
    sum[0]=0;mx[0]=0;
    for(const c of caps) {
      const ns=new Float64Array(size).fill(Infinity), nm=new Float64Array(size).fill(Infinity);
      for(let mask=0;mask<size;mask++) {
        if(sum[mask]===Infinity && mx[mask]===Infinity) continue;
        for(let g=0;g<goals.length;g++) {
          if(mask&(1<<g)) continue;
          const d=dist[g][c]; if(d===Infinity) continue;
          const m2=mask|(1<<g);
          if(sum[mask]+d<ns[m2]) ns[m2]=sum[mask]+d;
          const b=mx[mask]>d?mx[mask]:d; if(b<nm[m2]) nm[m2]=b;
        }
      }
      sum=ns;mx=nm;
    }
    let s=Infinity,m=Infinity;
    for(let mask=0;mask<size;mask++){if(sum[mask]<s)s=sum[mask];if(mx[mask]<m)m=mx[mask];}
    return {sum:s,max:m};
  }
  function makeBounds(goals) {
    const dist=reverseDistances(goals), cache=new Map();
    return caps=>{
      const k=caps.join(',');let b=cache.get(k);
      if(!b){b=matchCaps(caps,goals,dist);if(cache.size>80000)cache.clear();cache.set(k,b);}
      return b;
    };
  }
  const staticDead=goals=>{const dist=reverseDistances(goals),gs=new Set(goals);return new Set(Array.from({length:N},(_,n)=>n).filter(n=>!gs.has(n)&&dist.every(ds=>!Number.isFinite(ds[n]))));};
  // Freeze deadlock (standard Sokoban test): a cap that can be pushed neither horizontally nor
  // vertically, ever. An axis is blocked by the map edge, by dead squares on both sides, or by a
  // neighbouring cap that is itself frozen when this cap is treated as a wall. Cars are ignored.
  function frozenCaps(capList,goals) {
    const caps=new Set(capList),dead=staticDead(goals),frozen=[];
    const blocked=(n,axis,walls)=>{
      const [a,b]=axis?[0,2]:[3,1],na=neighbor(n,a),nb=neighbor(n,b);
      if(na<0||nb<0||walls.has(na)||walls.has(nb))return true;
      if(dead.has(na)&&dead.has(nb))return true;
      for(const m of [na,nb])if(caps.has(m)&&isFrozen(m,new Set([...walls,n])))return true;
      return false;
    };
    const isFrozen=(n,walls)=>blocked(n,0,walls)&&blocked(n,1,walls);
    for(const n of capList)if(isFrozen(n,new Set()))frozen.push(n);
    return frozen;
  }
  // Quick proof that the caps can never all reach goals (cars ignored). null = no proof found.
  function deadlock(s,goals,bounds=makeBounds(goals)) {
    if(capsHome(s,goals)) return null;
    const caps=new Set(s.caps), goalsSet=new Set(goals), dist=reverseDistances(goals);
    const dead=s.caps.filter(n=>!goalsSet.has(n) && dist.every(ds=>!Number.isFinite(ds[n])));
    if(dead.length) return {code:'STATIC_DEAD_SQUARE',reason:'瓶蓋位於無法推到任何終點的位置',nodes:dead};
    for(let y=0;y<H-1;y++) for(let x=0;x<W-1;x++) {
      const block=[y*W+x,y*W+x+1,(y+1)*W+x,(y+1)*W+x+1];
      if(block.every(n=>caps.has(n)) && block.some(n=>!goalsSet.has(n))) return {code:'FROZEN_BLOCK',reason:'瓶蓋形成不可推出的 2×2 區塊',nodes:block};
    }
    const stuck=frozenCaps(s.caps,goals).filter(n=>!goalsSet.has(n));
    if(stuck.length) return {code:'FREEZE_DEADLOCK',reason:'瓶蓋靠邊或互相卡住，任何方向都推不動',nodes:stuck};
    if(!Number.isFinite(bounds(s.caps).sum)) return {code:'NO_GOAL_MATCHING',reason:'瓶蓋無法一對一分配到可達的終點（例如同一邊線上的瓶蓋比該行終點多）',nodes:s.caps.filter(n=>!goalsSet.has(n))};
    return null;
  }

  class Heap {
    constructor(){this.a=[];}
    push(v){let i=this.a.length;this.a.push(v);while(i){const p=(i-1)>>1;if(this.a[p].f<v.f || (this.a[p].f===v.f && this.a[p].h<=v.h))break;this.a[i]=this.a[p];i=p;this.a[i]=v;}}
    pop(){const top=this.a[0],end=this.a.pop();if(this.a.length){this.a[0]=end;let i=0;while(true){let c=i*2+1;if(c>=this.a.length)break;if(c+1<this.a.length && (this.a[c+1].f<this.a[c].f || (this.a[c+1].f===this.a[c].f && this.a[c+1].h<this.a[c].h)))c++;if(this.a[i].f<this.a[c].f || (this.a[i].f===this.a[c].f && this.a[i].h<=this.a[c].h))break;[this.a[i],this.a[c]]=[this.a[c],this.a[i]];i=c;}}return top;}
    get length(){return this.a.length;}
  }
  const tick=()=>new Promise(resolve=>setTimeout(resolve,0));

  // ---------- Compact search encoding ----------
  // Caps = bitmask over the 20 nodes; a car = node*4 + heading (0..79).
  const bit=n=>1<<n;
  const maskOf=caps=>caps.reduce((m,n)=>m|bit(n),0);
  const NB=new Int8Array(N*4);for(let n=0;n<N;n++)for(let d=0;d<4;d++)NB[n*4+d]=neighbor(n,d);
  // NEED[car*80 + stand*4 + d]: fewest steps (moves + turns) before a car can push from `stand`
  // in direction d: already there -> the turns; else Manhattan distance, +1 when its heading does
  // not reduce the distance (it must turn first, or detour by at least two moves).
  const NEED=new Uint8Array(80*80);
  for(let rc=0;rc<80;rc++)for(let st=0;st<N;st++)for(let d=0;d<4;d++){
    const rn=rc>>2,rd=rc&3,m=manhattan(rn,st);let need;
    if(m===0)need=turns(rd,d);
    else{const [rx,ry]=xy(rn),[sx,sy]=xy(st),[dx,dy]=DIR[rd];need=m+((dx&&Math.sign(sx-rx)===dx)||(dy&&Math.sign(sy-ry)===dy)?0:1);}
    NEED[rc*80+st*4+d]=need;
  }
  // PUSHES[c]: stand*4+d for every direction in which a cap at c can be pushed at all.
  const PUSHES=Array.from({length:N},(_,c)=>{const out=[];for(let d=0;d<4;d++){const st=NB[c*4+opposite(d)];if(st>=0&&NB[c*4+d]>=0)out.push(st*4+d);}return out;});
  function capsOfMask(m){const a=[];for(let n=0;n<N;n++)if(m&bit(n))a.push(n);return a;}
  // Per cap layout: matching bounds and the quick deadlock test, cached.
  function makeInfo(goals) {
    const dist=reverseDistances(goals),cache=new Map();
    return m=>{
      let e=cache.get(m);
      if(!e){const caps=capsOfMask(m),b=matchCaps(caps,goals,dist);
        e={caps,sum:b.sum,max:b.max,dead:!!deadlock({caps,robots:[]},goals,()=>b)};
        if(cache.size>200000)cache.clear();cache.set(m,e);}
      return e;
    };
  }

  // ---------- Solvability oracle: cars one at a time, turning free ----------
  // Simultaneous steps under the rules above can always be done one car after another, and
  // turning never blocks anything, so a layout is solvable in the real model exactly when it is
  // solvable here. This smaller search decides solvability and gives a first (upper-bound) plan.
  function seqActions(s) {
    const result=[], caps=new Set(s.caps), robots=new Set(s.robots.map(r=>r.n));
    s.robots.forEach((r,i)=>{
      for(let d=0; d<4; d++) {
        const to=neighbor(r.n,d);
        if(to<0 || robots.has(to)) continue;
        if(caps.has(to)) {
          const dest=neighbor(to,d);
          if(dest<0 || caps.has(dest) || robots.has(dest)) continue;
          result.push({robot:i,to,d,capFrom:to,capTo:dest});
        } else result.push({robot:i,to,d,capFrom:null,capTo:null});
      }
    });
    return result;
  }
  async function feasible(initial,goals,{maxNodes=400000,cancel=()=>false}={}) {
    const info=makeInfo(goals),goalMask=maskOf(goals),R=initial.robots.length;
    const blockers=(m,r)=>{let c=0;for(const n of r)if((goalMask&bit(n))&&!(m&bit(n)))c++;return c;};
    const h=(m,r)=>{const e=info(m);if(e.sum===Infinity)return Infinity;
      if(e.sum===0)return blockers(m,r)?1:0;
      let best=Infinity;for(const n of r)for(const c of e.caps){const d=manhattan(n,c)-1;if(d<best)best=d;}
      return e.sum+(best>0?best:0);};
    const kOf=(m,r)=>m*400+(R===1?r[0]:(r[0]<r[1]?r[0]*20+r[1]:r[1]*20+r[0]));
    const m0=maskOf(initial.caps),r0=initial.robots.map(r=>r.n),h0=h(m0,r0);
    if(h0===Infinity)return {status:'unsolvable',expanded:0};
    const heap=new Heap(),best=new Map([[kOf(m0,r0),0]]);heap.push({m:m0,r:r0,g:0,h:h0,f:h0,parent:null,a:null});
    let expanded=0;
    while(heap.length) {
      if(cancel())return {status:'cancelled'};
      const node=heap.pop(),{m,r}=node;
      if(best.get(kOf(m,r))!==node.g)continue;
      if((m&~goalMask)===0&&!blockers(m,r)){const plan=[];for(let n=node;n.parent;n=n.parent)plan.push(n.a);return {status:'solvable',plan:plan.reverse(),expanded};}
      if(++expanded>maxNodes)return {status:'unknown',expanded};
      let occ=0;for(const n of r)occ|=bit(n);
      for(let i=0;i<R;i++)for(let d=0;d<4;d++) {
        const to=NB[r[i]*4+d];if(to<0||(occ&bit(to)))continue;
        let m2=m;
        if(m&bit(to)){const dest=NB[to*4+d];if(dest<0||(m&bit(dest))||(occ&bit(dest)))continue;m2=(m&~bit(to))|bit(dest);if(info(m2).dead)continue;}
        const r2=r.slice();r2[i]=to;const k=kOf(m2,r2),g=node.g+1;
        if(g>=(best.get(k)??Infinity))continue;
        const ht=h(m2,r2);if(ht===Infinity)continue;
        best.set(k,g);heap.push({m:m2,r:r2,g,h:ht,f:g+ht,parent:node,a:{robot:i,d}});
      }
      if(expanded%1000===0)await tick();
    }
    return {status:'unsolvable',expanded};
  }

  // ---------- Simultaneous model ----------
  // Options for one car: stay, rotate cw/ccw, and forward when legal (target empty of cars;
  // a cap in front needs an empty node behind it).
  function carOptions(code,m,occ,out) {
    const n=code>>2,d=code&3;out.length=0;
    out.push([0,code,-1,-1],[2,n*4+((d+1)&3),-1,-1],[3,n*4+((d+3)&3),-1,-1]);
    const t=NB[n*4+d];
    if(t>=0&&!(occ&bit(t))){
      if(m&bit(t)){const dest=NB[t*4+d];if(dest>=0&&!(m&bit(dest))&&!(occ&bit(dest)))out.push([1,t*4+d,t,dest]);}
      else out.push([1,t*4+d,-1,-1]);
    }
    return out;
  }
  // All legal joint steps from (m, cars): [ops, cars', m', pushed, actions].
  function expand(m,cars) {
    let occ=0;for(const c of cars)occ|=bit(c>>2);
    const out=[];
    if(cars.length===1){for(const o of carOptions(cars[0],m,occ,[]))if(o[0]!==0)out.push([[o[0]],[o[1]],o[2]>=0?(m&~bit(o[2]))|bit(o[3]):m,o[2]>=0,1]);return out;}
    const A=carOptions(cars[0],m,occ,[]),B=carOptions(cars[1],m,occ,[]);
    for(const a of A)for(const b of B){
      if(a[0]===0&&b[0]===0)continue;
      if(a[0]===1&&b[0]===1){const ta=a[1]>>2,tb=b[1]>>2;if(ta===tb||(a[3]>=0&&(a[3]===tb||a[3]===b[3]))||(b[3]>=0&&b[3]===ta))continue;}
      let m2=m;if(a[2]>=0)m2=(m2&~bit(a[2]))|bit(a[3]);if(b[2]>=0)m2=(m2&~bit(b[2]))|bit(b[3]);
      out.push([[a[0],b[0]],[a[1],b[1]],m2,a[2]>=0||b[2]>=0,(a[0]!==0)+(b[0]!==0)]);
    }
    return out;
  }
  const stateCars=s=>s.robots.map(r=>r.n*4+r.d);
  const fromCode=(m,cars)=>({robots:cars.map(c=>({n:c>>2,d:c&3})),caps:capsOfMask(m)});
  function jointActions(s) {
    return expand(maskOf(s.caps),stateCars(s)).map(([ops,cars,m2,pushed,actions])=>({ops,actions,pushed,state:fromCode(m2,cars)}));
  }
  // Checked transition from digits, e.g. [1,3] = car 1 forward, car 2 rotate ccw.
  function applyOps(s,ops) {
    if(ops.length!==s.robots.length)throw Error('非法動作');
    const a=jointActions(s).find(b=>b.ops.every((o,i)=>o===ops[i]));
    if(!a)throw Error('非法動作：'+ops.join(''));
    return a.state;
  }
  const codeKey=(m,cars)=>m*6400+(cars.length===1?cars[0]:(cars[0]<cars[1]?cars[0]*80+cars[1]:cars[1]*80+cars[0]));
  const key=s=>codeKey(maskOf(s.caps),stateCars(s));
  // Admissible bound, encoded steps*BIG + actions. Before the first push some car must stand behind
  // a cap facing the push direction (`ready` steps and actions). After that every step moves each
  // cap at most once and pushes at most once per car; every push is one action.
  function makeCodeHeuristic(goals,R,info=makeInfo(goals)) {
    const goalMask=maskOf(goals);
    return (m,cars)=>{
      const e=info(m);
      if(e.sum===Infinity)return Infinity;
      if(e.sum===0){let blocking=0;for(const c of cars){const n=c>>2;if((goalMask&bit(n))&&!(m&bit(n)))blocking++;}return blocking?BIG+blocking:0;}
      let ready=255;
      for(const c of cars){const row=c*80;for(const cap of e.caps)for(const p of PUSHES[cap]){const v=NEED[row+p];if(v<ready)ready=v;}}
      return (ready+Math.max(Math.ceil(e.sum/R),e.max))*BIG+e.sum+ready;
    };
  }
  function makeHeuristic(goals,R=2){const h=makeCodeHeuristic(goals,R);return s=>h(maskOf(s.caps),stateCars(s));}
  // A one-car-at-a-time plan as simultaneous steps: turn the moving car (shortest way), then go.
  function seqToJoint(initial,seq) {
    let s=clone(initial);const steps=[];
    for(const a of seq) {
      const r=s.robots[a.robot];
      const need=(a.d-r.d+4)%4,rot=need===3?[3]:need===2?[2,2]:need===1?[2]:[];
      for(const op of [...rot,1]){const ops=s.robots.map((_,i)=>i===a.robot?op:0);steps.push(ops);s=applyOps(s,ops);}
    }
    return steps;
  }
  const cost=plan=>plan.length*BIG+plan.reduce((v,ops)=>v+ops.filter(o=>o!==0).length,0);
  async function solveJoint(initial,goals,{witness=null,bound=Infinity,milliseconds=20000,maxNodes=3000000,cancel=()=>false,progress=null}={}) {
    const start=performance.now(),info=makeInfo(goals),R=initial.robots.length,heuristic=makeCodeHeuristic(goals,R,info),goalMask=maskOf(goals);
    let incumbent=null,limit=bound;
    if(witness&&cost(witness)<limit){incumbent=witness;limit=cost(witness);}
    const m0=maskOf(initial.caps),c0=stateCars(initial),h0=heuristic(m0,c0);
    const heap=new Heap(),best=new Map([[codeKey(m0,c0),0]]);
    if(h0<limit)heap.push({m:m0,c:c0,g:0,h:h0,f:h0,parent:null,ops:null});
    let expanded=0;
    const finish=(plan,optimal)=>({status:plan?'solved':'none',plan,optimal,expanded,ms:performance.now()-start});
    while(heap.length) {
      if(cancel())return {status:'cancelled'};
      if(heap.a[0].f>=limit)break;
      const node=heap.pop(),{m,c}=node;
      if(best.get(codeKey(m,c))!==node.g)continue;
      if((m&~goalMask)===0){let ok=true;for(const x of c){const n=x>>2;if((goalMask&bit(n))&&!(m&bit(n)))ok=false;}
        if(ok){const plan=[];for(let n=node;n.parent;n=n.parent)plan.push(n.ops);return finish(plan.reverse(),true);}}
      if(++expanded>maxNodes||(expanded%500===0&&performance.now()-start>milliseconds))return finish(incumbent,false);
      for(const [ops,c2,m2,pushed,actions] of expand(m,c)) {
        if(pushed&&info(m2).dead)continue;
        const g=node.g+BIG+actions,k=codeKey(m2,c2);
        if(g>=(best.get(k)??Infinity))continue;
        const h=heuristic(m2,c2);if(h===Infinity||g+h>=limit)continue;
        best.set(k,g);heap.push({m:m2,c:c2,g,h,f:g+h,parent:node,ops});
      }
      if(expanded%2000===0){if(progress)progress(expanded);await tick();}
    }
    return finish(incumbent,true);
  }

  // ---------- Whole task: Petoi lifts (start), cars, Petoi places (end) ----------
  function combos(list,k){const out=[],pick=[];const go=i=>{if(pick.length===k){out.push([...pick]);return;}for(let j=i;j<list.length;j++){pick.push(list[j]);go(j+1);pick.pop();}};go(0);return out;}
  async function plan(initial,goals,{cancel=()=>false,progress=()=>{},milliseconds=25000,maxNodes=3000000,feasibleNodes=600000}={}) {
    validate(initial,goals);
    const t0=performance.now(),bounds=makeBounds(goals);
    // 1. Fewest caps the Petoi must lift so that the cars can put the rest on goals.
    let options=[],unknown=false,checked=0;
    for(let k=0;k<=initial.caps.length&&!options.length;k++) {
      // Caps that a quick test proves dead are tried first.
      const proof=deadlock(initial,goals,bounds),suspects=new Set(proof?.nodes||[]);
      const order=[...initial.caps].sort((a,b)=>(suspects.has(b)-suspects.has(a))||a-b);
      for(const lift of combos(order,k)) {
        const sub={robots:initial.robots.map(r=>({...r})),caps:initial.caps.filter(n=>!lift.includes(n))};
        if(deadlock(sub,goals,bounds))continue;
        progress({phase:'feasible',lift,checked:++checked});
        const f=await feasible(sub,goals,{maxNodes:feasibleNodes,cancel});
        if(f.status==='cancelled')return {status:'cancelled'};
        if(f.status==='unknown')unknown=true;
        if(f.status==='solvable')options.push({lift,state:sub,witness:seqToJoint(sub,f.plan)});
      }
    }
    if(!options.length)return {status:'failed',reason:unknown?'可解性檢查超出上限':'找不到可行的 Petoi 方案',ms:performance.now()-t0};
    // 2. Shortest simultaneous car plan; with several lift choices, keep the best one.
    options.sort((a,b)=>cost(a.witness)-cost(b.witness));
    let bestOption=null,bestPlan=null,optimal=true,expanded=0;
    for(const option of options) {
      const r=await solveJoint(option.state,goals,{witness:option.witness,bound:bestPlan?cost(bestPlan):Infinity,milliseconds,maxNodes,cancel,progress:n=>progress({phase:'search',lift:option.lift,expanded:expanded+n})});
      if(r.status==='cancelled')return {status:'cancelled'};
      expanded+=r.expanded;optimal=optimal&&r.optimal;
      if(r.plan&&(!bestPlan||cost(r.plan)<cost(bestPlan))){bestPlan=r.plan;bestOption=option;}
    }
    return buildResult(initial,goals,bestOption.lift,bestPlan,{optimal,expanded,ms:performance.now()-t0,proof:deadlock(initial,goals,bounds)});
  }
  // Full step list: Petoi lifts, car steps, Petoi places; each Petoi step keeps every car still.
  function buildResult(initial,goals,lift,carPlan,info={}) {
    const steps=[],states=[clone(initial)];
    for(const cap of lift){const last=states.at(-1);steps.push({type:'petoi',phase:'lift',cap});states.push({robots:last.robots.map(r=>({...r})),caps:last.caps.filter(n=>n!==cap)});}
    for(const ops of carPlan){steps.push({type:'cars',ops:[...ops]});states.push(applyOps(states.at(-1),ops));}
    const empty=goals.filter(g=>!states.at(-1).caps.includes(g));
    for(const goal of empty){const last=states.at(-1);steps.push({type:'petoi',phase:'place',cap:goal});states.push({robots:last.robots.map(r=>({...r})),caps:[...last.caps,goal].sort((a,b)=>a-b)});}
    if(!solved(states.at(-1),goals))throw Error('計畫重播未完成所有終點');
    return {status:'solved',lift:[...lift],placed:empty,steps,states,carSteps:carPlan.length,
      actions:carPlan.reduce((v,ops)=>v+ops.filter(o=>o!==0).length,0),
      sequence:sequence(steps,initial.robots.length),...info};
  }
  // Pocketbot program string: per step 3 digits = Petoi (1 none, 2 acting), car 1, car 2.
  function sequence(steps,robotCount=2) {
    return steps.map(st=>st.type==='petoi'?'2'+'0'.repeat(MAX_ROBOTS):'1'+Array.from({length:MAX_ROBOTS},(_,i)=>i<robotCount?st.ops[i]:0).join('')).join(',');
  }
  // Inverse of sequence(): replays a string from the start, checking every step.
  function replaySequence(initial,goals,text,lift=[]) {
    let s=clone(initial);const states=[clone(s)],lifts=[...lift];
    for(const token of text.split(',').map(t=>t.trim()).filter(Boolean)) {
      if(!/^[12][0-3]{2}$/.test(token))throw Error('指令格式錯誤：'+token);
      if(token[0]==='2') {
        if(token!=='200')throw Error('Petoi 介入時車輛必須停止：'+token);
        if(lifts.length){const cap=lifts.shift();s={robots:s.robots,caps:s.caps.filter(n=>n!==cap)};}
        else{const g=goals.find(g=>!s.caps.includes(g)&&!s.robots.some(r=>r.n===g));if(g===undefined)throw Error('沒有可放瓶蓋的空終點');s={robots:s.robots,caps:[...s.caps,g].sort((a,b)=>a-b)};}
      } else s=applyOps(s,s.robots.map((_,i)=>Number(token[i+1])));
      states.push(clone(s));
    }
    return states;
  }

  // ---------- Scenarios (two cars, headings 0 = north) ----------
  function rng(seed){let a=seed>>>0;return()=>{a+=0x6D2B79F5;let t=a;t=Math.imul(t^(t>>>15),t|1);t^=t+Math.imul(t^(t>>>7),t|61);return((t^(t>>>14))>>>0)/4294967296;};}
  function shuffled(list,random){const a=[...list];for(let i=a.length-1;i>0;i--){const j=Math.floor(random()*(i+1));[a[i],a[j]]=[a[j],a[i]];}return a;}
  function randomLayout(random) {
    const nodes=shuffled(Array.from({length:N},(_,i)=>i),random);
    return {caps:nodes.slice(0,6).sort((a,b)=>a-b),robots:nodes.slice(6,8).map(n=>({n,d:Math.floor(random()*4)}))};
  }
  // Random layout the cars can finish without the Petoi: at most two caps already on goals.
  async function solvableRandom(seed=1) {
    const random=rng(seed),goals=[...GOALS],bounds=makeBounds(goals);
    for(let attempt=0;attempt<400;attempt++) {
      const s=randomLayout(random);
      if(goalCount(s,goals)>2||deadlock(s,goals,bounds))continue;
      const f=await feasible(s,goals,{maxNodes:60000});
      if(f.status==='solvable'&&f.plan.length>0)return {initial:s,goals,seed};
    }
    throw Error('隨機生成失敗');
  }
  const fixed=(caps,robots)=>({initial:{caps,robots:robots.map(([n,d])=>({n,d}))},goals:[...GOALS]});
  const SCENES={
    demo:()=>fixed([6,8,9,10,14,15],[[12,0],[17,0]]),
    ongoal:()=>fixed([0,1,4,7,10,14],[[5,0],[13,0]]),
    edge:()=>fixed([8,9,10,11,13,15],[[16,0],[17,0]]),
    bottom:()=>fixed([6,8,9,10,14,19],[[12,0],[17,0]]),
    frozen:()=>fixed([8,9,10,12,13,14],[[7,3],[11,3]]),
    corner:()=>fixed([12,15,16,17,18,19],[[8,2],[9,0]]),
  };
  async function scenario(name,seed=12) {
    if(name==='random')return solvableRandom(seed);
    if(name==='arbitrary'){const s=randomLayout(rng(seed));return {initial:s,goals:[...GOALS],seed};}
    return {...(SCENES[name]||SCENES.demo)(),seed};
  }
  return {W,H,N,GOALS,MAX_GOALS,MAX_ROBOTS,DIR,OP_NAMES,BIG,xy,neighbor,opposite,clone,done,solved,goalCount,validate,validateInitial,
    reverseDistances,makeBounds,deadlock,frozenCaps,feasible,seqActions,jointActions,applyOps,key,makeHeuristic,seqToJoint,cost,
    solveJoint,plan,buildResult,sequence,replaySequence,scenario,solvableRandom};
})();
