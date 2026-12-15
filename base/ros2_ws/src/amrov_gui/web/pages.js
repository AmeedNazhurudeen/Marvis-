'use strict';
// the pages: every button and read-out is wired here
for(const[id,name,path]of PAGES){const b=el('button',{innerHTML:`<svg viewBox="0 0 24 24"><path d="${path}"/></svg>${name}`});b.dataset.page=id;b.onclick=()=>go(id);$('nav').append(b)}
$$('[data-cmd]').forEach(b=>b.onclick=()=>b.dataset.cmd==='stop'?stopNow():cmd(b.dataset.cmd));
document.addEventListener('click',e=>{const b=e.target.closest('button');if(b)b.blur()});        // so that Space always means STOP
document.addEventListener('change',e=>e.target.blur&&e.target.matches('input,select')&&e.target.blur());

// ---- pilot ----
$$('[data-mode]').forEach(b=>b.onclick=()=>cmd('mode',{value:b.dataset.mode}));
$('gain').oninput=()=>setGain($('gain').value/100);setGain(prefs.gain);
$('depgo').onclick=()=>cmd('depth',{value:+$('dep').value});
$$('[data-depth]').forEach(b=>b.onclick=()=>{const from=S.g.mode&&S.g.mode!=='idle'&&S.g.depth_target!=null?S.g.depth_target:S.o.depth;if(from!=null)cmd('depth',{value:Math.max(.2,+from+ +b.dataset.depth)})});
$('habgo').onclick=()=>cmd('altitude',{value:+$('hab').value});$('haboff').onclick=()=>cmd('altitude',{value:null});
$$('[data-turn]').forEach(b=>b.onclick=()=>cmd('turn',{value:+b.dataset.turn}));
$('hdggo').onclick=()=>cmd('heading',{value:+$('hdg').value});
$$('[data-step]').forEach(b=>b.onclick=()=>{const[f,r]=b.dataset.step.split(',').map(Number),d=clamp(+$('stepm').value||1,.5,10);cmd('step',{forward:f*d,right:r*d})});
for(const id of['stickL','stickR']){const s=$(id),knob=s.firstElementChild;
 const move=e=>{const r=s.getBoundingClientRect(),m=r.width/2;let x=(e.clientX-r.left-m)/(m*.75),y=(r.top+m-e.clientY)/(m*.75);const l=Math.hypot(x,y);if(l>1){x/=l;y/=l}sticks[id]=[x,y];knob.style.transform=`translate(${x*m*.55}px,${-y*m*.55}px)`};
 const release=()=>{sticks[id]=[0,0];knob.style.transform=''};
 s.addEventListener('pointerdown',e=>{s.setPointerCapture(e.pointerId);move(e)});s.addEventListener('pointermove',e=>{if(s.hasPointerCapture(e.pointerId))move(e)});
 for(const k of['pointerup','pointercancel','lostpointercapture'])s.addEventListener(k,release)}
const auxSent={};
function auxSlider(id,unit){const i=$(id),out=i.nextElementSibling;i.oninput=()=>{out.textContent=i.value+unit;clearTimeout(auxSent[id]);auxSent[id]=setTimeout(()=>cmd('aux',{what:id,value:+i.value}),80)}}
auxSlider('lights',' %');auxSlider('tilt','°');
$$('[data-grip]').forEach(b=>{let t=null;const send=v=>cmd('aux',{what:'gripper',value:v}),end=()=>{if(t){clearInterval(t);t=null;send(0)}};
 b.addEventListener('pointerdown',()=>{end();send(+b.dataset.grip);t=setInterval(()=>send(+b.dataset.grip),200)});for(const k of['pointerup','pointerleave','pointercancel'])b.addEventListener(k,end)});
$('hudbtn').onclick=()=>{prefs.hud=!prefs.hud;savePrefs();$('hudbtn').textContent=prefs.hud?'HUD on':'HUD off';drawHud()};$('hudbtn').textContent=prefs.hud?'HUD on':'HUD off';

// ---- recording and snapshots ----
const record=what=>post('/record',what);
$('vidbtn').onclick=$('vidbtn2').onclick=()=>record({video:!S.st.record?.video});$('logbtn').onclick=()=>record({log:!S.st.record?.log});
$$('[data-snap]').forEach(b=>b.onclick=async()=>{const what=b.dataset.snap,body={what};if(what==='sonar'){const v=visible($('sonar'));if(!v){$('sonar').getContext('2d').drawImage(sonarOff,0,0)}body.png=$('sonar').toDataURL('image/png')}
 const ok=await post('/snapshot',body);toast(ok?'Saved to the Data page':'Nothing to save yet for that',ok?'info':'warn');if(ok&&page==='data')loadFiles()});

// ---- navigate ----
function setClickMode(m){clickMode=m;corner=null;if(m!=='measure')ruler=[];$$('[data-click]').forEach(b=>b.classList.toggle('on',b.dataset.click===m));
 $('clickhint').textContent={go:'The vehicle plans a route and drives to the point you click, at the depth on the slider.',way:'Each click adds a numbered point at the slider depth. Press Start mission to run them in order.',
  area:'Click two opposite corners. Survey lines are added to the mission.',measure:'Click two points to read the distance between them.',look:'Clicks do nothing: safe for turning the map around.'}[m];dirty=true;tip()}
$$('[data-click]').forEach(b=>b.onclick=()=>setClickMode(b.dataset.click));setClickMode('go');
function missionTable(){const body=$('waypoints').tBodies[0];
 body.replaceChildren(...Mission.points.map((p,i)=>{const row=el('tr',{},el('td',{textContent:i+1}));
  for(const k of['x','y','depth']){const inp=el('input',{type:'number',step:k==='depth'?'0.1':'0.5',value:p[k]});inp.onchange=()=>{const v=+inp.value;if(isFinite(v)){p[k]=k==='depth'?Math.max(.2,v):v;Mission.changed()}};row.append(el('td',{},inp))}
  const act=el('td');for(const[t,f]of[['↑',()=>Mission.move(i,-1)],['↓',()=>Mission.move(i,1)],['✕',()=>Mission.remove(i)]])act.append(el('button',{textContent:t,onclick:e=>{e.stopPropagation();f()}}));row.append(act);
  row.onclick=e=>{if(e.target.tagName!=='INPUT'){Mission.sel=Mission.sel===i?-1:i;Mission.changed()}};if(i===Mission.sel)row.className='sel';return row}));
 markRunning();
 let len=0,prev=vehiclePose();for(const p of Mission.points){if(prev)len+=Math.hypot(p.x-prev.x,p.y-prev.y,p.depth-prev.depth);prev=p}
 $('mcount').textContent=Mission.points.length?`· ${Mission.points.length} points`:'';$('mstats').textContent=Mission.points.length?`About ${len.toFixed(0)} m, roughly ${Math.ceil(len/.2/60)} min at survey speed.`:'No waypoints yet.'}
function markRunning(){const m=S.g.mission;[...$('waypoints').tBodies[0].rows].forEach((r,i)=>r.classList.toggle('now',!!m&&m.n===Mission.points.length&&m.i===i))}
Mission.subs.push(missionTable);missionTable();
$('mstart').onclick=()=>Mission.start(0);$('mfrom').onclick=()=>Mission.start(Math.max(0,Mission.sel));
$('mhere').onclick=()=>{const p=vehiclePose();if(p)Mission.add(p.x,p.y,Math.max(.2,p.depth));else toast('No position yet','warn')};
$('mundo').onclick=()=>Mission.remove(Mission.points.length-1);$('mclear').onclick=()=>Mission.set([]);
$('msave').onclick=async()=>{const ok=await post('/mission/save',{name:$('mname').value.replace(/[^A-Za-z0-9_. -]/g,'_'),points:Mission.points});toast(ok?'Mission saved':'Add waypoints first',ok?'info':'warn');missionFiles()};
async function missionFiles(){try{const f=await(await fetch('/files')).json();$('mfiles').replaceChildren(...f.filter(q=>q.kind==='mission').map(q=>el('option',{value:q.name,textContent:q.name.replace(/\.json$/,'')})))}catch(e){}}
async function loadMission(name){if(!name)return;try{const d=await(await fetch('/file?name='+encodeURIComponent(name))).json();Mission.set(d.points.map(p=>({x:+p.x,y:+p.y,depth:+p.depth})));toast(`Loaded ${name}`)}catch(e){toast('Could not read that mission','warn')}}
$('mload').onclick=()=>loadMission($('mfiles').value);onPage('navigate',missionFiles);
$('surveygo').onclick=()=>cmd('survey',{length:+$('len').value,width:+$('wid').value,spacing:+$('spacing').value});
$('sethome').onclick=()=>{cmd('home');toast('Home moved to where the vehicle is now')};
$$('.guardbox').forEach(c=>c.onchange=()=>cmd('guard',{value:c.checked}));

// ---- sonar ----
function sonarByHand(){$('sauto').checked=false;post('/sonar',{auto:false,range_m:+$('rng').value,sector_deg:+$('sec').value,step_grad:+$('step').value,center_deg:+$('ctr').value});sonarWipe()}
for(const id of['rng','sec','step','ctr'])$(id).onchange=sonarByHand;
$('sauto').onchange=()=>$('sauto').checked?post('/sonar',{auto:true}):sonarByHand();
$('sgain').value=prefs.sgain*100;$('spal').value=prefs.palette;const sgainText=()=>$('sgain').nextElementSibling.textContent=prefs.sgain.toFixed(1)+'×';sgainText();
$('sgain').oninput=()=>{prefs.sgain=$('sgain').value/100;savePrefs();sgainText();sonarRepaint()};$('spal').onchange=()=>{prefs.palette=$('spal').value;savePrefs();sonarRepaint()};
$('swipe').onclick=sonarWipe;$('ssave').onclick=async()=>{const ok=await post('/snapshot',{what:'sonar',png:sonarEl.toDataURL('image/png')});toast(ok?'Sonar picture saved':'Could not save',ok?'info':'warn')};
onPage('sonar',drawSonar);onPage('photomap',()=>requestAnimationFrame(drawPlan));onPage('sensors',()=>requestAnimationFrame(drawCharts));

// ---- data ----
const size=b=>b>1e6?(b/1e6).toFixed(1)+' MB':Math.max(1,Math.round(b/1e3))+' kB';
let files=[];
function showFiles(){const want=$('ffilter').value;$('files').tBodies[0].replaceChildren(...files.filter(f=>!want||f.kind===want).map(f=>{const url='/file?name='+encodeURIComponent(f.name),act=el('td',{className:'row'});
  act.append(el('a',{className:'btn',href:url,download:f.name,textContent:'Download'}));
  if(f.kind==='mission')act.append(el('button',{textContent:'Load',onclick:()=>{loadMission(f.name);go('navigate')}}));
  act.append(el('button',{textContent:'Delete',onclick:async()=>{if(confirm(`Delete ${f.name}? This cannot be undone.`)){const ok=await post('/file/delete',{name:f.name});if(!ok)toast('Could not delete it (is it still recording?)','warn');loadFiles()}}}));
  return el('tr',{},el('td',{},f.kind==='picture'?el('img',{className:'thumb',src:url,alt:''}):''),el('td',{textContent:f.name}),el('td',{textContent:f.kind}),el('td',{textContent:size(f.size)}),el('td',{textContent:new Date(f.time*1000).toLocaleString()}),act)}));
 if(!files.length)$('files').tBodies[0].replaceChildren(el('tr',{},el('td',{colSpan:6,className:'muted',textContent:'Nothing saved yet. Start a log or take a snapshot.'})))}
async function loadFiles(){try{files=await(await fetch('/files')).json();showFiles()}catch(e){}}
$('frefresh').onclick=loadFiles;$('ffilter').onchange=showFiles;onPage('data',loadFiles);
let recWas='';
onState(()=>{const r=S.st.record||{};$('logbtn').textContent=r.log?'■ Stop telemetry log':'Start telemetry log';$('logbtn').className=r.log?'on':'';
 for(const id of['vidbtn','vidbtn2']){$(id).textContent=r.video?'■ Stop video':(id==='vidbtn'?'Record video':'Start camera video');$(id).className=r.video?'on':''}
 $('recinfo').textContent=[r.log&&`${r.log}: ${r.rows} lines`,r.video&&`${r.video}: ${r.seconds} s`].filter(Boolean).join(' · ')||'Logs hold depth, position, heading, battery and task twice a second.';
 $('fwhere').textContent=r.folder?'Files are kept on this computer in '+r.folder:'';
 $('p_rec').hidden=!(r.log||r.video);const now=(r.log||'')+(r.video||'');if(recWas!==now){recWas=now;if(page==='data')setTimeout(loadFiles,400)}});

// ---- settings ----
function fillSettings(){const l=S.g.limits;if(!l)return false;for(const f of[$('limits'),$('guardform')])for(const i of f.querySelectorAll('input'))if(l[i.name]!=null)i.value=+(+l[i.name]).toFixed(2);$('limits').max_depth.max=l.depth_limit;return true}
let filled=false;onPage('settings',fillSettings);
for(const id of['limits','guardform']){const f=$(id);f.onsubmit=e=>{e.preventDefault();const d={};for(const i of f.querySelectorAll('input'))if(i.value!=='')d[i.name]=+i.value;cmd('limits',d);setTimeout(()=>{fillSettings();toast('Applied. The boxes show what the vehicle now uses.')},700)};
 f.querySelector('.reload').onclick=fillSettings}
onState(()=>{if(!filled&&S.g.limits)filled=fillSettings()});

// ---- status shown on every page ----
function chip(id,str,cls){const e=$(id);e.textContent=str;e.className='chip '+(cls||'')}
const TASK={idle:'manual',hold:'holding',goto:'going to point',survey:'survey',scan:'3D scan',return:'returning'};
function health(){const a=S.st.age||{},row=(name,key,limit,note)=>{const t=a[key];return[name,t==null?'✕ nothing received':t>limit?`▲ silent for ${Math.round(t)} s`:/^[▲✕]/.test(note||'')?note:'● '+(note||'live'),t==null?'bad':t>limit?'warn':'']};
 return[row('Autopilot','vehicle',2,S.v.link?'linked':'✕ no link'),row('Position estimate','odom',2),row('DVL','dvl',2,S.d.valid?'bottom lock':'▲ no bottom lock'),row('Ping360 sonar','sonar',3),row('Front camera','camera',3),row('Down camera','down_camera',3),row('3D map','map3d',20),row('Automation','guidance',2)]}
let evShown=0;
onState(()=>{const v=S.v,g=S.g,d=S.d,o=S.o;
 chip('p_link',v.link?'link OK':'NO LINK',v.link?'ok':'bad');chip('p_arm',v.armed?'ARMED':'disarmed',v.armed?'warn':'');chip('p_mode',v.mode||'?');
 chip('p_auto',g.paused?'PAUSED':g.blocked?'BLOCKED':g.mission?`mission ${g.mission.i+1}/${g.mission.n}`:(TASK[g.mode]||'?'),g.blocked||g.paused?'warn':g.mode&&g.mode!=='idle'?'ok':'');
 chip('p_dvl',d.valid?'DVL lock':'DVL LOST',d.valid?'ok':'bad');chip('p_slam',g.slam?'SLAM on':'SLAM off',g.slam?'ok':'warn');chip('p_leak',v.leak?'LEAK!':'no leak',v.leak?'bad':'ok');chip('p_bat',v.voltage?v.voltage.toFixed(1)+' V':'battery n/a');
 $('msg').textContent=g.message||g.reason||'';$('clock').textContent=new Date().toLocaleTimeString();
 $$('[data-mode]').forEach(b=>b.classList.toggle('on',v.mode===b.dataset.is));
 if(g.guard!=null)$$('.guardbox').forEach(c=>{if(document.activeElement!==c)c.checked=g.guard});
 const fitted=g.fitted||{};$$('[data-aux]').forEach(n=>n.querySelectorAll('input,button').forEach(i=>i.disabled=!fitted[n.dataset.aux]));
 $('auxnote').textContent=Object.values(fitted).some(x=>!x)?'Greyed controls have no output set up on this vehicle (config/real.yaml).':'These send a signal to the vehicle’s spare outputs. The simulator has no lamp, tilt motor or gripper to move.';
 if(page==='dashboard'){
  const kpi=(label,value,unit,cls)=>`<div class="kpi ${cls||''}"><small>${label}</small><b>${value}<i>${value==='–'?'':unit}</i></b></div>`;
  $('kpis').innerHTML=kpi('Depth',fmt(o.depth),'m')+kpi('Above bottom',fmt(altitude()),'m',d.valid?'':'bad')+kpi('Heading',fmt(heading(),0),'°')+kpi('Speed',o.forward==null?'–':fmt(Math.hypot(o.forward,o.left)),'m/s')+
   kpi('Battery',fmt(v.voltage,1),'V')+kpi('Obstacle ahead',fmt(g.nearest,1),'m',g.nearest!=null&&g.nearest<1?'warn':'');
  const n=g.waypoints?.length||0,m=g.mission,frac=m?m.i/m.n:n&&['survey','goto','return'].includes(g.mode)?g.index/n:null;
  const title=!v.armed?'Disarmed':m?`Mission: heading to point ${m.i+1} of ${m.n}${m.loop?' (repeating)':''}`:{idle:'Manual control',hold:'Holding position',goto:'Going to a point',survey:`Survey: leg ${g.index+1} of ${n}`,scan:'3D scan',return:'Returning home'}[g.mode]||'–';
  $$('.taskbox')[0].innerHTML=`<b>${title}</b>${frac==null?'':`<div class="bar"><i style="width:${Math.round(frac*100)}%"></i></div>`}<div class="muted">${g.paused?'Paused because you took over. Press Resume to continue.':(g.message||g.reason||'').replace(/</g,'&lt;')}</div>
   <table class="kv"><tr><td>Target depth</td><td>${fmt(g.depth_target,2,' m')}</td></tr><tr><td>Height hold</td><td>${g.alt_target!=null?fmt(g.alt_target,1,' m'):'off'}</td></tr><tr><td>Waypoints on screen</td><td>${Mission.points.length}</td></tr></table>`}
 $$('.health').forEach(t=>{if(visible(t))t.innerHTML=health().map(([a,b,c])=>`<tr><td>${a}</td><td style="color:${c==='bad'?'#ff9b9b':c==='warn'||b.startsWith('▲')||b.startsWith('✕')?'#ffd48a':'#8ff0bd'}">${b}</td></tr>`).join('')});
 if(evShown!==S.st.event_id){evShown=S.st.event_id;const lines=S.events.slice(-80).reverse();$$('.events').forEach(box=>box.replaceChildren(...lines.map(([,t,level,str])=>el('div',{className:level},el('time',{textContent:new Date(t*1000).toLocaleTimeString()}),str))))}
 markRunning();
 if(page==='sensors'){
  const t=v.thrusters||[];$('thr').replaceChildren(...t.map((u,i)=>{const p=clamp((u-1500)/400,-1,1),bar=el('i',{className:p<0?'rev':''});bar.style.top=(p>0?50-p*50:50)+'%';bar.style.height=Math.max(1,Math.abs(p)*50)+'%';
   return el('div',{title:`motor ${i+1}: ${u} µs`},el('b',{textContent:Math.round(p*100)+'%'}),el('span',{},bar),`M${i+1}`)}));
  const f=v.ekf_flags||0;$('ekf').innerHTML=[['Attitude',1],['Velocity, horizontal',2],['Velocity, vertical',4],['Position, horizontal',8],['Depth',32],['Height above ground',64]].map(([n,b])=>`<tr><td>${n}</td><td>${f&b?'● good':'▲ not ready'}</td></tr>`).join('')+`<tr><td>Raw flags</td><td>${f}</td></tr>`;
  $('tab').innerHTML=[['Depth',fmt(o.depth,2,' m')],['Height above bottom',fmt(altitude(),2,' m')],['Bottom is at',altitude()&&g.depth!=null?fmt(g.depth+altitude()+.2,1,' m deep'):'–'],['Heading',fmt(heading(),0,'°')],['Roll / pitch',`${fmt(o.roll,1)}° / ${fmt(o.pitch,1)}°`],
   ['Speed forward',fmt(o.forward,2,' m/s')],['Speed left',fmt(o.left,2,' m/s')],['Position (map)',g.pose?`${fmt(g.pose[0])}, ${fmt(g.pose[1])}`:'–'],['Voltage',fmt(v.voltage,2,' V')],['Current',fmt(v.current,2,' A')],['Commands from',g.source||'–'],
   ['Extra outputs',Object.entries(v.aux||{}).slice(0,3).map(([k,u])=>`${k}: ${u}`).join('  ')||'–']].map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('')}});

imageLoop($('cam'),'/camera.jpg',140);imageLoop($('downcam'),'/down.jpg',400);$('cam').addEventListener('load',()=>drawHud());
addEventListener('hashchange',()=>go(location.hash.slice(1)));
go(location.hash.slice(1)||'dashboard');poll();
