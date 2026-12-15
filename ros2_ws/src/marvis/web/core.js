'use strict';
// shared helpers, the connection to the vehicle, pilot input, the mission being edited, and page switching
const $=id=>document.getElementById(id),$$=(s,r=document)=>[...r.querySelectorAll(s)];
const el=(tag,props={},...kids)=>{const e=Object.assign(document.createElement(tag),props);e.append(...kids);return e};
const fmt=(x,n=2,u='')=>x==null||!isFinite(x)?'–':(+x).toFixed(n)+u;
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const post=(path,body)=>fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}).then(r=>r.ok).catch(()=>false);
const cmd=(action,extra)=>post('/cmd',Object.assign({action},extra||{}));
const prefs=Object.assign({gain:.5,hud:true,sgain:1,palette:'green'},JSON.parse(localStorage.getItem('amrov')||'{}'));
const savePrefs=()=>localStorage.setItem('amrov',JSON.stringify(prefs));

const S={st:{},v:{},g:{},d:{},o:{},events:[],online:false,trail:[]};
const hooks=[],onState=f=>hooks.push(f);
const compassDeg=yaw=>yaw==null?null:((90-yaw*180/Math.PI)%360+360)%360;
const heading=()=>compassDeg(S.o.yaw);
const altitude=()=>S.d.valid&&S.d.altitude>0?S.d.altitude:null;
const vehiclePose=()=>S.g.pose?{x:S.g.pose[0],y:S.g.pose[1],yaw:S.g.pose[2],depth:S.g.depth||0}:null;
const visible=e=>!!e&&e.offsetParent!==null;

function toast(text,level='info'){const t=el('div',{className:level,textContent:text});$('toasts').append(t);setTimeout(()=>t.remove(),4500);while($('toasts').children.length>4)$('toasts').firstChild.remove()}

// ---- the mission being edited on this screen (kept if the page is reloaded) ----
const Mission={points:JSON.parse(localStorage.getItem('amrov-mission')||'[]'),sel:-1,subs:[],
 changed(){localStorage.setItem('amrov-mission',JSON.stringify(this.points));this.subs.forEach(f=>f())},
 add(x,y,depth){this.points.push({x:+x.toFixed(2),y:+y.toFixed(2),depth:+depth.toFixed(2)});this.changed()},
 remove(i){this.points.splice(i,1);if(this.sel>=this.points.length)this.sel=-1;this.changed()},
 move(i,by){const j=i+by;if(j<0||j>=this.points.length)return;[this.points[i],this.points[j]]=[this.points[j],this.points[i]];this.sel=j;this.changed()},
 set(list){this.points=list;this.sel=-1;this.changed()},
 start(from=0){if(!this.points.length){toast('Add at least one waypoint first','warn');return}cmd('mission',{points:this.points,start:from,loop:$('mloop').checked})},
 // lawnmower lines filling the rectangle between two opposite corners, lines along its longer side
 area(a,b,spacing,depth){const x0=Math.min(a[0],b[0]),x1=Math.max(a[0],b[0]),y0=Math.min(a[1],b[1]),y1=Math.max(a[1],b[1]),alongX=x1-x0>=y1-y0;
  const span=alongX?y1-y0:x1-x0,n=Math.min(60,Math.max(1,Math.round(span/Math.max(.3,spacing))+1)),step=n>1?span/(n-1):0;
  for(let i=0;i<n;i++){const c=(alongX?y0:x0)+i*step,ends=alongX?[[x0,c],[x1,c]]:[[c,y0],[c,y1]];if(i%2)ends.reverse();for(const[x,y]of ends)this.add(x,y,depth)}}};

// ---- pilot input: keyboard, on-screen sticks, gamepad. Sent 10 times a second while used; the vehicle stops by itself without it ----
const keys=new Set(),sticks={stickL:[0,0],stickR:[0,0]};let driving=false,padWas=[];
function manualAxes(){const k=(p,n)=>(keys.has(p)?1:0)-(keys.has(n)?1:0),L=sticks.stickL,R=sticks.stickR;
 let surge=k('w','s')+L[1],sway=k('a','d')-L[0],yaw=k('q','e')-R[0],heave=k('r','f')+R[1];
 const pad=[...(navigator.getGamepads?.()||[])].find(p=>p);
 if(pad){const d=v=>Math.abs(v||0)<.12?0:v;surge-=d(pad.axes[1]);sway-=d(pad.axes[0]);yaw-=d(pad.axes[2]);heave-=d(pad.axes[3]);
  const hit=i=>pad.buttons[i]?.pressed&&!padWas[i];
  if(hit(0))cmd('hold');if(hit(1))cmd('stop');if(hit(4))setGain(prefs.gain-.1);if(hit(5))setGain(prefs.gain+.1);padWas=pad.buttons.map(b=>b.pressed)}
 const g=v=>clamp(v,-1,1)*prefs.gain,h=clamp(heave,-1,1);
 // in depth hold ArduSub ignores a small up/down input, so any push starts above that dead zone
 return{surge:g(surge),sway:g(sway),yaw:g(yaw),heave:Math.abs(h)<.05?0:Math.sign(h)*(.22+.6*Math.abs(h)*prefs.gain)}}
function setGain(v){prefs.gain=Math.round(clamp(v,.1,1)*20)/20;savePrefs();const i=$('gain');i.value=prefs.gain*100;i.nextElementSibling.textContent=Math.round(prefs.gain*100)+' %'}
setInterval(()=>{const m=manualAxes(),on=Object.values(m).some(v=>v!==0);if(on||driving)post('/manual',m);driving=on},100);
const typing=t=>t.tagName==='TEXTAREA'||t.tagName==='SELECT'||(t.tagName==='INPUT'&&!['range','checkbox','button'].includes(t.type));
function stopNow(){keys.clear();sticks.stickL=[0,0];sticks.stickR=[0,0];cmd('stop')}
addEventListener('keydown',e=>{if(e.ctrlKey||e.altKey||e.metaKey)return;if(e.code==='Space'){e.preventDefault();if(!e.repeat)stopNow();return}if(typing(e.target))return;
 const n=+e.key;if(n>=1&&n<=PAGES.length){go(PAGES[n-1][0]);return}const k=e.key.toLowerCase();if('wasdqerf'.includes(k))keys.add(k)});
addEventListener('keyup',e=>keys.delete(e.key.toLowerCase()));
addEventListener('blur',()=>{keys.clear();sticks.stickL=[0,0];sticks.stickR=[0,0]});

// ---- pages ----
const PAGES=[['planner','Planner','M4 4h16v16H4zM4 9h13M7 14h13M4 19h13'],['survey','Survey','M4 8h3l2-3h6l2 3h3v11H4zM12 10a3.5 3.5 0 100 7 3.5 3.5 0 000-7z'],['coral','Coral','M12 21v-8M12 13c-5 0-7-3-7-8M12 15c5 0 7-3 7-8M9 4v5M15 3v7M7 21h10'],
 ['dashboard','Dashboard','M3 3h8v10H3zM13 3h8v6h-8zM13 11h8v10h-8zM3 15h8v6H3z'],['pilot','Pilot','M12 3a9 9 0 100 18 9 9 0 000-18zM12 10a2 2 0 100 4 2 2 0 000-4zM3 12h7M14 12h7M12 14v7'],
 ['navigate','Navigate','M9 4L3 6v14l6-2 6 2 6-2V4l-6 2zM9 4v14M15 6v14'],['sonar','Sonar','M12 12L19 6M12 3a9 9 0 109 9M12 7a5 5 0 105 5'],['photomap','Photo map','M3 5h18v14H3zM3 16l5-5 4 4 3-3 6 6M16 9h.01'],
 ['sensors','Sensors','M3 12h4l3-8 4 16 3-8h4'],['data','Data','M4 6c0-4 16-4 16 0s-16 4-16 0v12c0 4 16 4 16 0V6M4 12c0 4 16 4 16 0'],['settings','Settings','M4 6h10M18 6h2M4 12h4M12 12h8M4 18h12M18 18h2M16 4v4M10 10v4M16 16v4']];
let page='';const pageHooks={};
function go(name){if(!PAGES.some(p=>p[0]===name))name='planner';if(name===page)return;page=name;
 $$('.page').forEach(p=>p.classList.toggle('on',p.id==='pg-'+name));$$('#nav button').forEach(b=>b.classList.toggle('on',b.dataset.page===name));
 $$('.slot').forEach(s=>{if(s.closest('.page').id==='pg-'+name)s.append($('w-'+s.dataset.widget))});
 history.replaceState(null,'','#'+name);(pageHooks[name]||[]).forEach(f=>f())}
const onPage=(name,f)=>(pageHooks[name]=pageHooks[name]||[]).push(f);

// ---- live connection ----
let beamSeq=0,voxV=0,mosV=0,evId=0;
async function poll(){
 try{const r=await fetch(`/state?beam=${beamSeq}&vox=${voxV}&mos=${mosV}&ev=${evId}&map=1000000000`);if(!r.ok)throw 0;const s=await r.json();
  if(s.event_id<evId){evId=0;S.events=[]}                                 // the vehicle software was restarted
  else{S.events.push(...s.events);if(S.events.length>200)S.events.splice(0,S.events.length-200);
   if(S.online)for(const[,,level,text]of s.events)if(level!=='info')toast(text,level);evId=s.event_id}
  S.st=s;S.v=s.vehicle||{};S.g=s.guidance||{};S.d=s.dvl||{};S.o=s.odom||{};beamSeq=s.beam_seq;S.online=true;
  const p=vehiclePose();if(p){const q=[p.x,p.y,-p.depth],l=S.trail[S.trail.length-1];if(!l||Math.hypot(l[0]-q[0],l[1]-q[1],l[2]-q[2])>.08)S.trail.push(q);if(S.trail.length>2000)S.trail.shift()}
  for(const f of hooks)try{f(s)}catch(e){console.error(e)}
  voxV=s.map3d_version;mosV=s.mosaic_version}
 catch(e){S.online=false;const c=$('p_link');c.textContent='SCREEN OFFLINE';c.className='chip bad'}
 setTimeout(poll,250)}
// camera pictures are only fetched while they are on the open page
function imageLoop(img,url,ms){(async function next(){if(visible(img)&&!document.hidden)try{const r=await fetch(url);if(r.ok){const b=await r.blob(),old=img.src,u=URL.createObjectURL(b);img.onload=()=>{if(old.startsWith('blob:'))URL.revokeObjectURL(old)};img.src=u}}catch(e){}setTimeout(next,ms)})()}
