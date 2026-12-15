'use strict';
// MARVIS pages: mission planner, survey progress, coral health
const M={mission:{},survey:{},cells:new Map(),v:0,e:0,preview:null,marking:false,sel:null,visit:1};
const mcmd=(action,extra)=>post('/marvis/cmd',Object.assign({action},extra||{}));
const scmd=(action,extra)=>post('/marvis/survey',Object.assign({action},extra||{}));
const COL={sand:'#7d7056',healthy:'#22a866',bleached:'#f4f1ea'};
const hms=s=>s==null?'–':s>=3600?`${Math.floor(s/3600)} h ${String(Math.round(s%3600/60)).padStart(2,'0')} min`:`${Math.floor(s/60)} min ${String(Math.round(s%60)).padStart(2,'0')} s`;
const dist=m=>m==null?'–':m>=1000?(m/1000).toFixed(2)+' km':Math.round(m)+' m';
const truePose=()=>{const p=vehiclePose();if(!p)return null;const o=M.mission.offset||[0,0];return{x:p.x+o[0],y:p.y+o[1],yaw:p.yaw,depth:p.depth}};

// ---- a north-up map of the area: cells, planned lanes, vehicle ----
const SPAN=2048,cellImg=el('canvas',{width:SPAN,height:SPAN}),cx=cellImg.getContext('2d'),CELL=.25;
function paintCell(i,j,c){if(Math.abs(i)>=SPAN/2||Math.abs(j)>=SPAN/2)return;const x=i+SPAN/2,y=SPAN/2-1-j;cx.clearRect(x,y,1,1);cx.globalAlpha=c.last<M.visit?.45:1;cx.fillStyle=COL[c.label];cx.fillRect(x,y,1,1);cx.globalAlpha=1}
function repaint(){cx.clearRect(0,0,SPAN,SPAN);for(const[k,c]of M.cells){const[i,j]=k.split(',').map(Number);paintCell(i,j,c)}}
const siteGps=(x,y)=>{const o=M.survey.site?.origin;return o?[o[0]+y/111320,o[1]+x/(111320*Math.cos(o[0]*Math.PI/180))]:null};
class AreaMap{
 constructor(id,{click,lanes=true}={}){this.c=$(id);this.s=40;this.cx=3;this.cy=3;this.lanes=lanes;this.auto=true;let down=null;
  this.c.addEventListener('wheel',e=>{e.preventDefault();const[wx,wy]=this.world(e);const k=e.deltaY<0?1.2:1/1.2;this.s=clamp(this.s*k,.5,400);const[nx,ny]=this.world(e);this.cx+=wx-nx;this.cy+=wy-ny;this.auto=false;this.draw()},{passive:false});
  this.c.addEventListener('pointerdown',e=>{down={x:e.clientX,y:e.clientY,cx:this.cx,cy:this.cy,moved:false};this.c.setPointerCapture(e.pointerId)});
  this.c.addEventListener('pointermove',e=>{if(!down)return;const dx=e.clientX-down.x,dy=e.clientY-down.y;if(Math.hypot(dx,dy)>4)down.moved=true;if(down.moved){this.cx=down.cx-dx/this.s;this.cy=down.cy+dy/this.s;this.auto=false;this.draw()}});
  this.c.addEventListener('pointerup',e=>{if(down&&!down.moved&&click)click(...this.world(e));down=null})}
 world(e){const r=this.c.getBoundingClientRect();return[this.cx+(e.clientX-r.left-r.width/2)/this.s,this.cy-(e.clientY-r.top-r.height/2)/this.s]}
 plan(){const p=M.mission.plan;return this.lanes&&M.preview&&!M.busy?M.preview:p||M.preview}
 fit(){const p=this.plan(),w=this.c.clientWidth,h=this.c.clientHeight;if(!w||!h)return;const q=p?p.corners:[[0,0],[6,6]],xs=q.map(c=>c[0]),ys=q.map(c=>c[1]);
  const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(...ys);this.cx=(x0+x1)/2;this.cy=(y0+y1)/2;this.s=.86*Math.min(w/Math.max(1,x1-x0),h/Math.max(1,y1-y0))}
 draw(){if(!visible(this.c))return;const s=sizeCanvas(this.c);if(!s)return;const{x,w,h}=s;if(this.auto)this.fit();
  const X=wx=>w/2+(wx-this.cx)*this.s,Y=wy=>h/2-(wy-this.cy)*this.s;
  x.imageSmoothingEnabled=false;const k=CELL*this.s;x.drawImage(cellImg,X(-SPAN/2*CELL),Y(SPAN/2*CELL),SPAN*k,SPAN*k);
  const step=[.5,1,2,5,10,20,50,100].find(v=>v*this.s>=55)||200;x.lineWidth=1;x.strokeStyle='#4aa3c92a';
  for(let g=Math.ceil((this.cx-w/2/this.s)/step)*step;g<this.cx+w/2/this.s;g+=step){x.beginPath();x.moveTo(X(g),0);x.lineTo(X(g),h);x.stroke();text(x,+g.toFixed(1)+' m',X(g),h-8,{size:10,color:'#87a8ba'})}
  for(let g=Math.ceil((this.cy-h/2/this.s)/step)*step;g<this.cy+h/2/this.s;g+=step){x.beginPath();x.moveTo(0,Y(g));x.lineTo(w,Y(g));x.stroke();text(x,+g.toFixed(1)+' m',4,Y(g)-7,{size:10,color:'#87a8ba',align:'left'})}
  const p=this.plan();
  if(p){x.strokeStyle='#ffffff88';x.setLineDash([6,4]);x.beginPath();p.corners.forEach((c,i)=>i?x.lineTo(X(c[0]),Y(c[1])):x.moveTo(X(c[0]),Y(c[1])));x.closePath();x.stroke();x.setLineDash([]);
   x.strokeStyle='#35c2ffcc';x.lineWidth=2;x.beginPath();p.waypoints.forEach((q,i)=>i?x.lineTo(X(q[0]),Y(q[1])):x.moveTo(X(q[0]),Y(q[1])));x.stroke();
   const a=p.waypoints[0];x.fillStyle='#35c2ff';x.beginPath();x.arc(X(a[0]),Y(a[1]),5,0,7);x.fill();text(x,'start',X(a[0]),Y(a[1])+15,{size:11,shadow:true});
   if(p===M.mission.plan&&M.mission.index>0){const n=p.waypoints[Math.min(M.mission.index,p.waypoints.length-1)];x.strokeStyle='#ffd48a';x.beginPath();x.arc(X(n[0]),Y(n[1]),7,0,7);x.stroke()}}
  if(S.trail.length>1){const o=M.mission.offset||[0,0];x.strokeStyle='#ffb84d88';x.lineWidth=1.5;x.beginPath();S.trail.forEach((q,i)=>i?x.lineTo(X(q[0]+o[0]),Y(q[1]+o[1])):x.moveTo(X(q[0]+o[0]),Y(q[1]+o[1])));x.stroke()}
  const lp=M.survey.site?.start;if(lp){x.strokeStyle='#ffffff';x.lineWidth=2;x.strokeRect(X(lp[0])-7,Y(lp[1])-7,14,14);text(x,`launch (${lp[0]}, ${lp[1]})`,X(lp[0]),Y(lp[1])-16,{size:11,shadow:true})}
  const sp=M.mission.spot;if(sp){x.strokeStyle='#ff6bd6';x.lineWidth=2.5;x.beginPath();x.arc(X(sp[0]),Y(sp[1]),9,0,7);x.moveTo(X(sp[0])-14,Y(sp[1]));x.lineTo(X(sp[0])+14,Y(sp[1]));x.moveTo(X(sp[0]),Y(sp[1])-14);x.lineTo(X(sp[0]),Y(sp[1])+14);x.stroke();text(x,'spot',X(sp[0]),Y(sp[1])-18,{size:11,shadow:true})}
  if(M.sel){const[i,j]=M.sel;x.strokeStyle='#ffd48a';x.lineWidth=2;x.strokeRect(X(i*CELL),Y((j+1)*CELL),k,k)}
  const v=truePose();if(v){x.save();x.translate(X(v.x),Y(v.y));x.rotate(-v.yaw);x.fillStyle='#ffb84d';x.strokeStyle='#000';x.beginPath();x.moveTo(13,0);x.lineTo(-8,8);x.lineTo(-8,-8);x.closePath();x.fill();x.stroke();x.restore()}}}

const planMap=new AreaMap('map_plan',{click:(x,y)=>{if(M.marking){M.marking=false;$('m_mark').classList.remove('on');mcmd('mark',{x,y})}}});
const surveyMap=new AreaMap('map_survey',{lanes:false});
const coralMap=new AreaMap('map_coral',{lanes:false,click:(x,y)=>{const i=Math.floor(x/CELL),j=Math.floor(y/CELL);M.sel=M.cells.has(i+','+j)?[i,j]:null;cellBar();coralMap.draw()}});
const redraw=()=>{planMap.draw();surveyMap.draw();coralMap.draw()};
$('pl_fit').onclick=()=>{planMap.auto=true;planMap.draw()};$('co_fit').onclick=()=>{coralMap.auto=true;coralMap.draw()};

// ---- planner ----
function params(){const n=id=>$(id).value===''?null:+$(id).value;
 const p={width:n('f_width'),length:n('f_length'),heading:n('f_heading'),mode:$('f_mode').value,height:n('f_height'),depth:n('f_depth'),side_overlap:n('f_side')/100,forward_overlap:n('f_forward')/100,speed:n('f_speed'),dive_minutes:n('f_dive')};
 for(const k in p)if(p[k]==null)delete p[k];
 const o=M.mission.spot||M.survey.site?.start||[0,0],x=n('f_x'),y=n('f_y');p.x=x??o[0];p.y=y??o[1];return p}
const launch=()=>scmd('launch',{site:$('l_site').value,lat:$('l_lat').value,lon:$('l_lon').value});
const siteName=()=>$('l_site').value||'reef-1';
async function setLaunch(){if(!truePose()){toast('No position estimate yet: wait for DVL lock, then try again','warn');return false}const before=M.survey.site?.visit;await launch();
 for(let i=0;i<12;i++){await new Promise(r=>setTimeout(r,500));const t=M.survey.site;if(t&&t.name===siteName()&&(i>2||t.visit!==before))return true}toast('The launch point was not accepted: check the site name and GPS','warn');return false}
$('m_launch').onclick=async()=>{if(await setLaunch())toast('Launch point set where the vehicle is now')};
const ensureLaunch=async()=>M.survey.site?.name===siteName()||await setLaunch();
let previewTimer=0;
function preview(){clearTimeout(previewTimer);previewTimer=setTimeout(async()=>{$$('.depthonly').forEach(e=>e.hidden=$('f_mode').value!=='depth');
 try{const r=await fetch('/marvis/preview?p='+encodeURIComponent(JSON.stringify(params())));if(!r.ok)return;const d=await r.json();M.preview=d.plan;estimates(d);planMap.draw()}catch(e){}},250)}
function estimates({plan,compare}){const e=plan.estimate,row=(k,v)=>el('tr',{},el('td',{textContent:k}),el('td',{textContent:v}));
 $('est').replaceChildren(row('Area',e.area_m2+' m²'),row('One picture covers',`${e.swath_m} × ${e.along_m} m`),row('Lanes',`${plan.lanes}, ${plan.spacing} m apart`),row('Distance to drive',dist(e.path_m)),row('Time',hms(e.seconds)),
  row('Stereo photo pairs',e.pairs.toLocaleString()),row('Storage (full-quality)',e.storage_gb+' GB'),row('Dives needed',String(e.dives)),row('Position drift, about',e.drift_m+' m'));
 const w=[];
 if(e.dives>1)w.push(`Too big for one dive: ${e.dives} dives. The vehicle stops at the dive limit, comes up, and continues from the same place after Resume.`);
 if(e.drift_m>1)w.push(`Position drifts as the vehicle drives (about 3 % of distance in this simulator, ${e.drift_m} m here). Pictures correct it only where ground is seen again: keep side overlap at 40 % or more.`);
 if(plan.params.side_overlap<.4)w.push('With this little side overlap the lanes rarely see each other: little or no drift correction.');
 if(plan.params.height>2.5)w.push('From this high, turbid water will hide the corals. Sharp pictures usually need 0.5 to 1.5 m.');
 if(plan.params.mode==='depth')w.push('A fixed depth ignores the shape of the seabed: check the whole area is deeper than this.');
 if(plan.params.width>7||plan.params.length>7)w.push('Simulator: the seabed is only 10 × 10 m (2 m around the 6 × 6 m plot). A bigger area can be planned here but not driven.');
 $('warns').replaceChildren(...w.map(t=>el('div',{className:'warnbox',textContent:t})));
 $('cmp').tBodies[0].replaceChildren(...compare.map(c=>el('tr',{className:Math.abs(c.height-plan.params.height)<.05?'sel':''},...[c.height+' m',dist(c.path_m),hms(c.seconds),c.pairs.toLocaleString(),c.dives].map(t=>el('td',{textContent:t})))))}
$$('#pform input,#pform select').forEach(i=>i.oninput=()=>{planMap.auto=true;preview()});
$$('[data-preset]').forEach(b=>b.onclick=()=>{const[w,l]=b.dataset.preset.split(',');$('f_width').value=w;$('f_length').value=l;planMap.auto=true;preview()});
$('m_plan').onclick=()=>mcmd('plan',{params:params()});
$('m_start').onclick=async()=>{if(!M.mission.plan){toast('Press 1 · Plan survey first','warn');return}if(!S.v.armed){toast('Press Arm (top right) first','warn');return}if(!await ensureLaunch())return;mcmd('start');go('survey')};
for(const[id,a]of[['m_pause','pause'],['s_pause','pause'],['m_resume','resume'],['s_resume','resume'],['m_return','return'],['s_return','return'],['m_stop','stop'],['s_stop','stop'],['m_reset','reset']])$(id).onclick=()=>mcmd(a);
$('m_mark').onclick=()=>{M.marking=!M.marking;$('m_mark').classList.toggle('on',M.marking);if(M.marking)toast('Now click the spot on the map')};
$('m_descend').onclick=async()=>{if(!S.v.armed){toast('Press Arm (top right) first','warn');return}if(!await ensureLaunch())return;mcmd('descend',{height:+$('f_height').value})};

// ---- survey ----
const STAGES=[['transit','Go to start'],['descend','Lower slowly'],['check','Look for coral'],['survey','Photograph lanes'],['return','Return'],['surface','Come up'],['done','Done']];
$('steps').replaceChildren(...STAGES.map(([id,t])=>el('span',{textContent:t,id:'st_'+id})));
function kpis(box,list){$(box).replaceChildren(...list.map(([k,v,u,cls])=>el('div',{className:'kpi '+(cls||'')},el('small',{textContent:k}),el('b',{},String(v),el('i',{textContent:u||''})))))}
function been(s){const t=s.site;if(!t)return['launch not set',''];if(t.visit===1)return['first visit',''];
 const seen=Object.keys(t.seen_before||{});return seen.length?['yes',` visit ${seen.join(', ')} · ${s.covered_before_pct}% of area`]:t.locked?['yes','']:['searching…','']}
function sitePanel(){const t=M.survey.site;$('m_site').textContent=!t?'Not set yet. Start sets it for you.':
  `Site ${t.name}, visit ${t.visit}. Launch is at (${t.start[0]} m east, ${t.start[1]} m north) of the first launch. ${t.views} pictures remembered. ${t.visit>1&&!t.locked?'Looking for ground seen before…':''}${Object.keys(t.seen_before||{}).length?' Recognised ground from an earlier visit.':''}`}
function surveyPage(){if(!visible($('steps')))return;const m=M.mission,s=M.survey,alt=altitude();
 const stage=m.stage==='dive_done'?'done':m.stage,at=STAGES.findIndex(x=>x[0]===stage);
 STAGES.forEach(([id],i)=>$('st_'+id).className=i===at?'now':i<at?'past':'');
 $('sbar').style.width=(m.total?100*m.index/m.total:0)+'%';
 $('snote').textContent=`${m.stage==='paused'?'PAUSED. ':''}${m.note||''}${m.total?` · waypoint ${m.index} of ${m.total} · dive ${m.dive}`:''}`;
 kpis('skpis',[['Area photographed',s.covered_pct??0,'%'],['Photo pairs this dive',s.frames??0],['Time left',hms(m.remaining_s)],['Height above seabed',fmt(alt,2),'m',alt!=null&&alt<.45?'warn':''],['Depth',fmt(S.o.depth,2),'m'],['Picture fixes',s.site?.fixes??0,s.site?.last_fix?` last ${s.site.last_fix.size} m`:''],['Been here before?',...been(s)],['Coral cover',s.stats?.coral_cover_pct??0,'%']]);
 $('s_record').classList.toggle('on',!!s.recording);$('s_record').textContent=s.recording?'Stop recording':'Record pictures by hand';
 $('stereoinfo').textContent=s.stereo_height?`Stereo: seabed ${s.stereo_height} m below the cameras, ${Math.round((s.relief||0)*100)} cm of relief in view. Red is nearest.`:''}
$('s_record').onclick=()=>scmd('record',{value:!M.survey.recording});
let lampT=0;$('mlights').oninput=()=>{const i=$('mlights');i.nextElementSibling.textContent=i.value+' %';clearTimeout(lampT);lampT=setTimeout(()=>cmd('aux',{what:'lights',value:+i.value}),80)};
imageLoop($('camL'),'/down.jpg',400);imageLoop($('camR'),'/right.jpg',700);imageLoop($('camD'),'/depth.jpg',900);

// ---- coral health ----
function cellBar(){const bar=$('cellbar');if(!M.sel){bar.replaceChildren(el('span',{className:'muted',textContent:'Click a square on the map to see or correct its answer.'}));return}
 const[i,j]=M.sel,c=M.cells.get(i+','+j),x=(i+.5)*CELL,y=(j+.5)*CELL,g=siteGps(x,y);bar.replaceChildren(el('span',{textContent:`${x.toFixed(2)} m E, ${y.toFixed(2)} m N${g?` (${g[0].toFixed(6)}, ${g[1].toFixed(6)})`:''}, seen on visit ${c.first===c.last?c.first:c.first+' and '+c.last}: ${c.label} (${Math.round(c.conf*100)} %). Set to:`}),...fixButtons(i,j))}
const fixButtons=(i,j)=>['healthy','bleached','sand'].map(l=>el('button',{textContent:l,onclick:()=>scmd('correct',{i,j,label:l})}));
let reviewKey='';
function coralPage(){if(!visible($('review')))return;const s=M.survey,t=s.stats||{};
 kpis('ckpis',[['Seabed judged',t.area_m2??0,'m²'],['Coral cover',t.coral_cover_pct??0,'%'],['Of the coral, bleached',t.bleached_pct??0,'%',t.bleached_pct>30?'warn':''],['Healthy squares',t.healthy??0],['Bleached squares',t.bleached??0],['Unsure',t.unsure??0]]);
 $('models').textContent=s.models?`Coral or not: ${s.models.coral_or_not}. Healthy or bleached: ${s.models.healthy_bleached}. Treat answers as suggestions until checked.`:'';
 const c=s.score;$('score').textContent=c&&c.squares?`Simulator check against what is really on the seabed (${c.squares} squares): sand/coral right ${c.coral_or_not_pct} %, healthy/bleached right ${c.health_pct??'–'} % of ${c.health_squares} coral squares.`:'';
 const key=JSON.stringify((s.review||[]).map(r=>[r.i,r.j,r.label]));
 if(key!==reviewKey){reviewKey=key;$('review').replaceChildren(...(s.review||[]).map(r=>el('div',{className:'rev'},el('img',{src:'data:image/jpeg;base64,'+r.jpg,alt:'seabed square'}),
   el('div',{},el('div',{textContent:`${r.label}? ${Math.round(r.conf*100)} % sure`}),el('div',{className:'hint',textContent:`${((r.i+.5)*CELL).toFixed(1)} m E, ${((r.j+.5)*CELL).toFixed(1)} m N`}),el('div',{className:'row'},...fixButtons(r.i,r.j))))));
  if(!(s.review||[]).length)$('review').replaceChildren(el('div',{className:'hint',textContent:'Nothing waiting.'}))}}
$('co_report').onclick=()=>{scmd('report');toast('Report will appear on the Data page')};

// ---- live ----
async function mpoll(){
 try{const r=await fetch(`/marvis/state?v=${M.v}&e=${M.e}`);if(r.ok){const d=await r.json();
   if(d.epoch!==M.e){M.e=d.epoch;M.cells.clear();cx.clearRect(0,0,SPAN,SPAN);M.sel=null;cellBar()}
   for(const[i,j,label,conf,first,last]of d.cells){const c={label,conf,first,last};M.cells.set(i+','+j,c);paintCell(i,j,c)}M.v=d.cell_v;
   const visit=d.survey?.site?.visit||1;if(visit!==M.visit){M.visit=visit;repaint()}
   const before=M.mission.stage;M.mission=d.mission||{};M.survey=d.survey||{};M.busy=!['idle','done',undefined].includes(M.mission.stage);
   $('m_note').textContent=M.mission.note?`${M.mission.stage}: ${M.mission.note}`:'';
   if(before!==M.mission.stage&&before!==undefined&&['done','dive_done','paused'].includes(M.mission.stage))toast(`Mission: ${M.mission.note||M.mission.stage}`,M.mission.stage==='done'?'info':'warn');
   sitePanel();surveyPage();coralPage();redraw();if(M.sel&&d.cells.length)cellBar()}}catch(e){console.error(e)}
 setTimeout(mpoll,500)}
for(const p of['planner','survey','coral'])onPage(p,()=>setTimeout(()=>{redraw();surveyPage();coralPage();if(p==='planner')preview()},30));
addEventListener('resize',redraw);
preview();mpoll();
