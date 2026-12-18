(async()=>{
  const checks=[],$=id=>document.getElementById('pp-'+id);
  function check(condition,label){if(!condition)throw Error(label+' | status: '+$('status').textContent+' | meta: '+$('meta').textContent);checks.push(label);}
  async function waitUntil(fn){for(let n=0;n<3000;n++){if(fn())return;await new Promise(r=>setTimeout(r,15));}throw Error('UI wait exceeded: '+$('status').textContent);}
  const ready=()=>!$('plan').disabled&&!$('status').textContent.startsWith('正在')&&!$('status').textContent.startsWith('檢查')&&!$('status').textContent.startsWith('搜尋');
  async function pick(scene){$('scene').value=scene;$('scene').dispatchEvent(new Event('change'));await new Promise(r=>setTimeout(r,60));await waitUntil(ready);}
  const tokens=()=>[...$('seq').querySelectorAll('span')];
  await waitUntil(ready);
  // Default example: cars alone, simultaneous steps, program string.
  check($('status').textContent.includes('可執行最短計畫')&&$('status').textContent.includes('第 1 / 24 拍'),'Demo: proven shortest plan of 24 steps');
  check($('meta').textContent.includes('車輛 24 拍、42 個動作')&&$('meta').textContent.includes('不需 Petoi')&&$('meta').textContent.includes('已證明最少拍數'),'Demo meta: 24 steps, 42 actions, no Petoi, proven');
  check($('summary').textContent.startsWith('2 台車')&&$('summary').textContent.includes('同時移動'),'Header shows two cars moving simultaneously');
  check(!$('program').hidden&&tokens().length===24&&tokens()[0].classList.contains('now'),'Program string shows 24 three-digit steps, the first one highlighted');
  check(tokens().every(t=>/^1[0-3]{2}$/.test(t.textContent)),'Demo string has no Petoi step');
  check($('poses').textContent.includes('車 1 在 (0,3) 朝北')&&$('poses').textContent.includes('車 2 在 (1,4) 朝北'),'Start poses with headings are listed');
  check($('detail').textContent.includes('指令 '+tokens()[0].textContent),'Next-step text quotes the current instruction');
  $('next').click();await waitUntil(()=>$('step').textContent.startsWith('1 /'));
  check(tokens()[0].classList.contains('past')&&tokens()[1].classList.contains('now'),'Highlight follows playback');
  $('prev').click();check($('step').textContent==='0 / 24 拍','Previous step restores the start');
  $('play').click();await waitUntil(()=>$('status').textContent.startsWith('完成'));
  check($('status').textContent.includes('所有終點各有一個瓶蓋'),'Demo plays to completion');
  $('copy').click();await waitUntil(()=>$('copied').textContent!=='');
  check(['已複製','已選取'].some(t=>$('copied').textContent.startsWith(t)),'Copy button copies or selects the program string');
  // Petoi lifts at the start and puts back at the end.
  await pick('edge');
  check($('status').textContent.includes('Petoi 開始前拿走瓶蓋')&&$('step').textContent==='0 / 21 拍','Edge pair: Petoi lift first, 1 + 19 + 1 steps');
  const plan=JSON.parse($('json').textContent);
  check(!$('handoff').hidden&&plan.type==='PETOI_PLAN'&&plan.simulation&&plan.lift_at_start.length===1&&plan.place_at_end.length===1,'Petoi plan lists one lift and one placement');
  check(tokens()[0].textContent==='200'&&tokens().at(-1).textContent==='200'&&tokens().slice(1,-1).every(t=>t.textContent[0]==='1'),'String: 200 only at the start and at the end');
  check($('meta').textContent.includes('Petoi 開頭拿走 1 個、結尾放回 1 個')&&$('meta').textContent.includes('車輛 19 拍'),'Meta separates Petoi steps from car steps');
  $('next').click();await waitUntil(()=>$('step').textContent.startsWith('1 /'));
  check($('status').textContent.includes('第 1 / 19 拍'),'After the lift the cars start');
  $('play').click();await waitUntil(()=>$('status').textContent.startsWith('完成'));
  $('prev').click();
  check($('status').textContent.includes('Petoi 結束後放回瓶蓋')&&$('detail').textContent.includes('空的終點'),'Last step is the Petoi placing a cap on the empty goal');
  await pick('frozen');
  check($('status').textContent.includes('第 1 / 2 個'),'2x2 block: two Petoi lifts');
  await pick('ongoal');
  check($('meta').textContent.includes('不需 Petoi')&&$('meta').textContent.includes('車輛 17 拍'),'Caps and a car starting on goals: cars alone, 17 steps');
  check(/已到終點 [1-9]/.test($('status').textContent),'On-goal start counts the caps already on goals');
  // Custom layout editor: caps and cars may be placed on goals; the car tool rotates a placed car.
  const canvas=$('canvas');
  function clickNode(n){
    const rect=canvas.getBoundingClientRect(),step=Math.min((rect.width-72)/3,(rect.height-88)/4);
    const x=rect.left+(rect.width-step*3)/2+(n%4)*step,y=rect.top+(rect.height-step*4)/2+12+Math.floor(n/4)*step;
    canvas.dispatchEvent(new MouseEvent('click',{clientX:x,clientY:y,bubbles:true}));
  }
  function useTool(v){const input=document.querySelector(`input[name="pp-tool"][value="${v}"]`);input.checked=true;input.dispatchEvent(new Event('change'));}
  $('scene').value='custom';$('scene').dispatchEvent(new Event('change'));
  check(!$('editor').hidden&&$('status').textContent.startsWith('自訂局面'),'Custom mode shows the layout editor');
  $('clear').click();
  check($('plan').disabled&&$('status').textContent.includes('至少放 1 個終點'),'Empty custom layout cannot be planned');
  useTool('goal');clickNode(0);clickNode(3);
  useTool('cap');clickNode(0);
  check($('count').textContent.includes('瓶蓋 1'),'A cap can be placed on a goal');
  clickNode(0);clickNode(8);clickNode(11);
  useTool('robot');clickNode(12);clickNode(12);
  check($('count').textContent.includes('車 1 朝東'),'Clicking a placed car rotates it clockwise');
  clickNode(12);clickNode(12);clickNode(12);
  check($('count').textContent.includes('車 1 朝北'),'Four clicks bring the car back to north');
  clickNode(8);
  check($('detail').textContent.includes('已有瓶蓋'),'A car cannot share a node with a cap');
  clickNode(15);clickNode(16);
  check($('count').textContent.includes('車 2 /')&&$('detail').textContent.includes('最多 2 台車'),'No more than two cars can be placed');
  check(!$('plan').disabled&&$('status').textContent.includes('已就緒'),'Valid custom layout can be planned');
  $('plan').click();await waitUntil(()=>$('status').textContent.includes('可執行最短計畫'));
  check($('meta').textContent.includes('車輛 2 拍、4 個動作')&&$('status').textContent.includes('/ 2'),'Two cars push at the same time: 2 steps, 4 actions');
  check(tokens().map(t=>t.textContent).join(',')==='111,111','Custom program string is 111,111');
  $('play').click();await waitUntil(()=>$('status').textContent.startsWith('完成'));
  check($('status').textContent.includes('所有終點'),'Custom plan plays to completion');
  useTool('cap');clickNode(9);
  check($('status').textContent.startsWith('自訂局面')&&$('step').textContent==='0 / 0 拍'&&$('program').hidden,'Editing after planning discards the old plan');
  check(document.documentElement.scrollWidth<=window.innerWidth,'No horizontal overflow');
  parent.postMessage({type:'pocket-ui-test',passed:checks.length,checks},'*');
})().catch(error=>parent.postMessage({type:'pocket-ui-test',error:error.stack},'*'));
