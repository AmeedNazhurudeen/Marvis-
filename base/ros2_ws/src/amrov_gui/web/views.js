'use strict';
// drawn views: sonar, camera overlay (HUD), horizon, compass, top-down plan and time charts
const compassName=d=>({0:'N',45:'NE',90:'E',135:'SE',180:'S',225:'SW',270:'W',315:'NW'})[d];
function sizeCanvas(c){const d=devicePixelRatio,w=Math.round(c.clientWidth*d),h=Math.round(c.clientHeight*d);if(!w||!h)return null;if(c.width!==w||c.height!==h){c.width=w;c.height=h}
 const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);x.clearRect(0,0,c.clientWidth,c.clientHeight);return{x,w:c.clientWidth,h:c.clientHeight}}
function text(x,str,px,py,{size=12,color='#e3f0f6',align='center',bold=false,shadow=false}={}){x.font=`${bold?'700 ':''}${size}px system-ui,sans-serif`;x.textAlign=align;x.textBaseline='middle';
 if(shadow){x.lineWidth=3;x.strokeStyle='#000a';x.strokeText(str,px,py)}x.fillStyle=color;x.fillText(str,px,py)}

// ---- sonar ----
const sonarEl=$('sonar'),sonarOff=el('canvas',{width:840,height:840}),sctx=sonarOff.getContext('2d'),SC=420,SR=396;
const beams=new Map();let sonarMax=10,lastBeam=null,sonarHover=null;
const PALETTES={green:v=>[v>150?v:v*.2,v,v*.45],amber:v=>[v,v*.68,v*.1],ice:v=>[v*.35,v*.82,v],grey:v=>[v,v,v]};
function paintBeam(e){const a=-Math.PI/2-e.b,half=Math.PI/200*1.15,n=e.data.length;
 for(let i=0;i<n;i++){const v=Math.min(255,e.data[i]*prefs.sgain),[r,g,b]=PALETTES[prefs.palette](v);sctx.beginPath();sctx.arc(SC,SC,(i+.5)*SR/n,a-half,a+half);sctx.lineWidth=SR/n+.7;sctx.strokeStyle=`rgb(${r|0},${g|0},${b|0})`;sctx.stroke()}}
const sonarRepaint=()=>{sctx.clearRect(0,0,840,840);beams.forEach(paintBeam);drawSonar()};
const sonarWipe=()=>{beams.clear();lastBeam=null;sonarRepaint()};
const side=b=>{const d=Math.round(-b*180/Math.PI),a=((d+540)%360)-180;return Math.abs(a)<5?'ahead':Math.abs(a)>175?'behind':`${Math.abs(a)}° ${a>0?'right':'left'}`};
function drawSonar(){if(!visible(sonarEl))return;const x=sonarEl.getContext('2d');x.clearRect(0,0,840,840);x.fillStyle='#000';x.beginPath();x.arc(SC,SC,SR+2,0,7);x.fill();x.drawImage(sonarOff,0,0);
 x.strokeStyle='#4aa3c955';x.lineWidth=1.2;for(let i=1;i<=4;i++){x.beginPath();x.arc(SC,SC,SR*i/4,0,7);x.stroke();text(x,fmt(sonarMax*i/4,sonarMax<8?1:0,' m'),SC+6,SC-SR*i/4+12,{align:'left',size:17,color:'#bfe3f2',shadow:true})}
 for(let d=0;d<360;d+=30){const a=(d-90)*Math.PI/180;x.beginPath();x.moveTo(SC+Math.cos(a)*SR*.08,SC+Math.sin(a)*SR*.08);x.lineTo(SC+Math.cos(a)*SR,SC+Math.sin(a)*SR);x.stroke();
  if(d%90===0)text(x,['AHEAD','RIGHT','BACK','LEFT'][d/90],SC+Math.cos(a)*(SR-22),SC+Math.sin(a)*(SR-22),{size:15,color:'#8fc3d8',shadow:true})}
 if(lastBeam){const a=-Math.PI/2-lastBeam.b;x.strokeStyle='#d8ff9a99';x.lineWidth=2;x.beginPath();x.moveTo(SC,SC);x.lineTo(SC+Math.cos(a)*SR,SC+Math.sin(a)*SR);x.stroke()}
 const p=vehiclePose();if(p)Mission.points.forEach((q,i)=>{const dx=q.x-p.x,dy=q.y-p.y,d=Math.hypot(dx,dy),b=Math.atan2(dy,dx)-p.yaw;if(d>sonarMax)return;const a=-Math.PI/2-b,px=SC+Math.cos(a)*d/sonarMax*SR,py=SC+Math.sin(a)*d/sonarMax*SR;
  x.strokeStyle='#ffb84d';x.lineWidth=2.5;x.beginPath();x.arc(px,py,10,0,7);x.stroke();text(x,String(i+1),px,py-20,{size:17,color:'#ffd9a0',shadow:true})});
 x.fillStyle='#fff';x.beginPath();x.moveTo(SC,SC-15);x.lineTo(SC-9,SC+10);x.lineTo(SC+9,SC+10);x.fill();
 if(sonarHover){x.strokeStyle='#fff';x.lineWidth=1.5;x.beginPath();x.arc(sonarHover.px,sonarHover.py,9,0,7);x.stroke();text(x,`${sonarHover.d.toFixed(1)} m · ${side(sonarHover.b)}`,sonarHover.px,sonarHover.py-24,{size:19,bold:true,shadow:true})}}
function sonarPoint(e){const r=sonarEl.getBoundingClientRect(),s=Math.min(r.width,r.height),px=(e.clientX-r.left-(r.width-s)/2)*840/s,py=(e.clientY-r.top-(r.height-s)/2)*840/s,d=Math.hypot(px-SC,py-SC)/SR*sonarMax;
 let b=-Math.PI/2-Math.atan2(py-SC,px-SC);b=Math.atan2(Math.sin(b),Math.cos(b));return d<=sonarMax?{px,py,d,b}:null}
sonarEl.addEventListener('pointermove',e=>{sonarHover=sonarPoint(e);drawSonar()});
sonarEl.addEventListener('pointerleave',()=>{sonarHover=null;drawSonar()});
sonarEl.addEventListener('click',e=>{const q=sonarPoint(e),p=vehiclePose();if(!q||!p||!$('sclick').checked)return;const a=p.yaw+q.b;
 Mission.add(p.x+.15*Math.cos(p.yaw)+q.d*Math.cos(a),p.y+.15*Math.sin(p.yaw)+q.d*Math.sin(a),Math.max(.2,p.depth));toast(`Waypoint ${Mission.points.length} added from the sonar`)});

// ---- echo strength of the latest ping ----
let ascanHover=null;
function drawAscan(){const c=$('ascan');if(!visible(c))return;const s=sizeCanvas(c);if(!s)return;const{x,w,h}=s,l=34,r=8,t=8,b=20,W=w-l-r,H=h-t-b;
 x.strokeStyle='#1d3849';x.lineWidth=1;for(const v of[0,128,255]){const y=t+H-v/255*H;x.beginPath();x.moveTo(l,y);x.lineTo(l+W,y);x.stroke();text(x,String(v),l-6,y,{align:'right',size:10,color:'#87a8ba'})}
 for(let i=0;i<=4;i++)text(x,fmt(sonarMax*i/4,sonarMax<8?1:0,' m'),l+W*i/4,h-9,{size:10,color:'#87a8ba',align:i?i===4?'right':'center':'left'});
 if(!lastBeam)return;const d=lastBeam.data,n=d.length;x.strokeStyle='#338ced';x.lineWidth=2;x.beginPath();d.forEach((v,i)=>{const px=l+(i+.5)/n*W,py=t+H-v/255*H;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke();
 if(lastBeam.rng>0){const px=l+lastBeam.rng/sonarMax*W;x.strokeStyle='#e76624';x.beginPath();x.moveTo(px,t);x.lineTo(px,t+H);x.stroke();text(x,`echo ${lastBeam.rng.toFixed(2)} m`,Math.min(px+4,w-70),t+8,{align:'left',size:11})}
 if(ascanHover!=null){const i=clamp(Math.floor((ascanHover-l)/W*n),0,n-1),px=l+(i+.5)/n*W;x.strokeStyle='#fff8';x.lineWidth=1;x.beginPath();x.moveTo(px,t);x.lineTo(px,t+H);x.stroke();
  text(x,`${((i+.5)/n*sonarMax).toFixed(2)} m · strength ${d[i]}`,clamp(px,l+70,w-70),t+H-10,{size:11,shadow:true})}}
$('ascan').addEventListener('pointermove',e=>{ascanHover=e.offsetX;drawAscan()});$('ascan').addEventListener('pointerleave',()=>{ascanHover=null;drawAscan()});
function contacts(){const now=Date.now(),list=[...beams.values()].filter(e=>e.rng>0&&now-e.t<12000).sort((a,b)=>a.rng-b.rng),out=[];
 for(const e of list){if(out.every(o=>Math.abs(Math.atan2(Math.sin(e.b-o.b),Math.cos(e.b-o.b)))>.4))out.push(e);if(out.length===6)break}return out}
onState(s=>{for(const[b,rng,max,data]of s.beams||[]){if(max!==sonarMax){sonarMax=max;beams.clear();sctx.clearRect(0,0,840,840)}const e={b,rng,data,t:Date.now()};beams.set(Math.round(b*200/(2*Math.PI)),e);paintBeam(e);lastBeam=e}
 drawSonar();drawAscan();
 const so=S.st.sonar||{};$('sinfo').textContent=so.auto?`Auto: ${so.why} (${so.sector_deg}°, ${so.range_m} m, about ${so.sweep_s} s per sweep)`:'Sonar set by hand';
 if(visible($('contacts')))$('contacts').tBodies[0].replaceChildren(...contacts().map(e=>el('tr',{},el('td',{textContent:e.rng.toFixed(2)+' m'}),el('td',{textContent:side(e.b)}))))});

// ---- camera overlay ----
function drawHud(){const c=$('hud');if(!visible(c))return;const s=sizeCanvas(c);if(!s||!prefs.hud)return;const{x,w,h}=s,img=$('cam'),iw=img.naturalWidth||4,ih=img.naturalHeight||3,k=Math.min(w/iw,h/ih),W=iw*k,H=ih*k,X=(w-W)/2,Y=(h-H)/2,small=W<460;
 const cx=X+W/2,cy=Y+H/2,hd=heading(),o=S.o,g=S.g,box=(bx,by,bw,bh)=>{x.fillStyle='#04121bcc';x.fillRect(bx,by,bw,bh);x.strokeStyle='#35c2ff';x.lineWidth=1;x.strokeRect(bx,by,bw,bh)};
 if(hd!=null){const span=Math.min(W*.6,420),ppd=span/120;x.save();x.beginPath();x.rect(cx-span/2,Y+2,span,34);x.clip();x.fillStyle='#04121b99';x.fillRect(cx-span/2,Y+2,span,34);
   for(let d=Math.ceil((hd-60)/15)*15;d<=hd+60;d+=15){const px=cx+(d-hd)*ppd,n=(d+360)%360;x.fillStyle='#cfeaf7';x.fillRect(px,Y+24,1,n%45?6:10);text(x,compassName(n)||String(n),px,Y+13,{size:11,bold:n%90===0})}x.restore();
   box(cx-22,Y+38,44,18);text(x,fmt(hd,0,'°'),cx,Y+47,{bold:true,size:12})}
 if(o.depth!=null){const hh=Math.min(H*.62,300),ppm=hh/4,rx=X+W-8;x.save();x.beginPath();x.rect(rx-46,cy-hh/2,46,hh);x.clip();x.fillStyle='#04121b77';x.fillRect(rx-46,cy-hh/2,46,hh);
   for(let m=Math.ceil((o.depth-2)*2)/2;m<=o.depth+2;m+=.5){const py=cy+(m-o.depth)*ppm;if(m<0)continue;x.fillStyle='#cfeaf7';x.fillRect(rx-8,py,8,1);text(x,m.toFixed(1),rx-12,py,{align:'right',size:10})}
   const t=g.mode&&g.mode!=='idle'?g.depth_target:null;if(t!=null){x.fillStyle='#ffb84d';x.fillRect(rx-46,cy+(t-o.depth)*ppm-1,46,3)}x.restore();
   box(rx-64,cy-11,62,22);text(x,fmt(o.depth,2,' m'),rx-33,cy,{bold:true,size:12});text(x,'DEPTH',rx-23,cy-hh/2-8,{size:9,shadow:true})}
 const left=(dy,label,value)=>{box(X+6,cy+dy,66,32);text(x,label,X+39,cy+dy+9,{size:9,color:'#8fc3d8'});text(x,value,X+39,cy+dy+22,{bold:true,size:12})};
 if(!small||H>200){left(-52,'ABOVE BOTTOM',fmt(altitude(),2,' m'));left(-14,'SPEED',o.forward==null?'–':fmt(Math.hypot(o.forward,o.left),2,' m/s'));left(24,'OBSTACLE',fmt(g.nearest,1,' m'))}
 if(o.roll!=null){x.save();x.translate(cx,cy+clamp(o.pitch,-30,30)*H/70);x.rotate(-o.roll*Math.PI/180);x.strokeStyle='#8dffb0cc';x.lineWidth=1.5;const a=Math.min(90,W*.14);x.beginPath();x.moveTo(-a-30,0);x.lineTo(-30,0);x.moveTo(30,0);x.lineTo(a+30,0);x.stroke();x.restore()}
 x.strokeStyle='#8dffb0';x.lineWidth=1.5;x.beginPath();x.arc(cx,cy,7,0,7);x.moveTo(cx-16,cy);x.lineTo(cx-7,cy);x.moveTo(cx+7,cy);x.lineTo(cx+16,cy);x.moveTo(cx,cy-16);x.lineTo(cx,cy-7);x.stroke();
 const warn=[];if(S.v.leak)warn.push('WATER LEAK');if(S.v.link===false)warn.push('NO VEHICLE LINK');if(S.d.valid===false)warn.push('DVL LOST');if(g.blocked)warn.push('PATH BLOCKED');if(g.guarding)warn.push('OBSTACLE GUARD BRAKING');
 warn.forEach((m,i)=>{const by=Y+H-30-i*24;x.fillStyle='#8f1f1fdd';x.fillRect(cx-105,by-11,210,22);text(x,m,cx,by,{bold:true,size:13})});
 const state=(S.v.armed?'ARMED':'DISARMED')+' · '+(S.v.mode||'?')+(g.paused?' · mission paused':'');text(x,state,X+8,Y+H-10,{align:'left',size:11,shadow:true,color:S.v.armed?'#ffd48a':'#cfeaf7'});
 if(S.st.record&&S.st.record.video)text(x,`● REC ${S.st.record.seconds} s`,X+W-8,Y+H-10,{align:'right',size:12,bold:true,color:'#ff8a8a',shadow:true})}

// ---- artificial horizon and compass ----
function drawHorizon(){const c=$('horizon');if(!visible(c))return;const x=c.getContext('2d'),R=104,roll=(S.o.roll||0)*Math.PI/180,pitch=S.o.pitch||0;x.clearRect(0,0,220,220);x.save();x.beginPath();x.arc(110,110,R,0,7);x.clip();
 x.translate(110,110);x.rotate(-roll);const off=clamp(pitch,-40,40)*2.4;x.fillStyle='#2b7bb0';x.fillRect(-200,-260+off,400,260);x.fillStyle='#4c3b2a';x.fillRect(-200,off,400,260);x.fillStyle='#fff';x.fillRect(-200,off-1,400,2);
 for(const d of[-20,-10,10,20]){const y=off-d*2.4;x.fillRect(-22,y,44,1.5);text(x,String(Math.abs(d)),36,y,{size:12})}x.restore();
 x.strokeStyle='#ffd48a';x.lineWidth=4;x.beginPath();x.moveTo(50,110);x.lineTo(88,110);x.lineTo(110,124);x.lineTo(132,110);x.lineTo(170,110);x.stroke();x.strokeStyle='#2a5369';x.lineWidth=5;x.beginPath();x.arc(110,110,R,0,7);x.stroke();
 text(x,`roll ${fmt(S.o.roll,0,'°')}   pitch ${fmt(S.o.pitch,0,'°')}`,110,190,{size:13,shadow:true})}
let compassHover=null;
function drawCompass(){const c=$('compass');if(!visible(c))return;const x=c.getContext('2d'),R=104,hd=heading();x.clearRect(0,0,220,220);x.fillStyle='#0a1f2c';x.beginPath();x.arc(110,110,R,0,7);x.fill();x.strokeStyle='#2a5369';x.lineWidth=5;x.stroke();
 for(let d=0;d<360;d+=15){const a=(d-90)*Math.PI/180,big=d%45===0;x.strokeStyle='#6f9bb0';x.lineWidth=big?2:1;x.beginPath();x.moveTo(110+Math.cos(a)*(R-(big?14:8)),110+Math.sin(a)*(R-(big?14:8)));x.lineTo(110+Math.cos(a)*(R-3),110+Math.sin(a)*(R-3));x.stroke();
  if(d%90===0)text(x,compassName(d),110+Math.cos(a)*(R-27),110+Math.sin(a)*(R-27),{size:17,bold:true,color:d?'#e3f0f6':'#ff9b7a'})}
 const needle=(d,color,len,width)=>{const a=(d-90)*Math.PI/180;x.strokeStyle=color;x.lineWidth=width;x.beginPath();x.moveTo(110,110);x.lineTo(110+Math.cos(a)*len,110+Math.sin(a)*len);x.stroke()};
 if(compassHover!=null)needle(compassHover,'#ffffff55',R-6,3);if(hd!=null){needle(hd,'#35c2ff',R-18,6);text(x,fmt(hd,0,'°'),110,142,{size:19,bold:true,shadow:true})}
 if(compassHover!=null)text(x,`turn to ${compassHover}°`,110,78,{size:13,shadow:true})}
const compassAt=e=>{const r=$('compass').getBoundingClientRect();return Math.round((Math.atan2(e.clientX-r.left-r.width/2,-(e.clientY-r.top-r.height/2))*180/Math.PI+360)%360/5)*5%360};
$('compass').addEventListener('pointermove',e=>{compassHover=compassAt(e);drawCompass()});$('compass').addEventListener('pointerleave',()=>{compassHover=null;drawCompass()});
$('compass').addEventListener('click',e=>cmd('heading',{value:compassAt(e)}));
onState(()=>{drawHud();drawHorizon();drawCompass()});
addEventListener('resize',()=>{drawHud();drawPlan();drawSonar()});

// ---- top-down plan / photo map ----
const plan={x:0,y:0,s:60,auto:true,follow:false,hover:null,drag:null};
function planBounds(){let a=1e9,b=-1e9,c=1e9,d=-1e9;const take=(x,y)=>{a=Math.min(a,x);b=Math.max(b,x);c=Math.min(c,y);d=Math.max(d,y)};
 if(map3)for(const s of map3.seen)take(s[0]*map3.fres,s[1]*map3.fres);for(const t of tiles.values()){take(t.i*tileSize,-t.j*tileSize);take((t.i+1)*tileSize,-(t.j+1)*tileSize)}
 const p=vehiclePose();if(p)take(p.x,p.y);for(const q of Mission.points)take(q.x,q.y);return a>b?null:[a,b,c,d]}
function drawPlan(){const c=$('plan');if(!visible(c))return;const s=sizeCanvas(c);if(!s)return;const{x,w,h}=s,p=vehiclePose();
 if(plan.follow&&p){plan.x=p.x;plan.y=p.y}else if(plan.auto){const b=planBounds();if(b){plan.x=(b[0]+b[1])/2;plan.y=(b[2]+b[3])/2;plan.s=clamp(Math.min(w/(b[1]-b[0]+2),h/(b[3]-b[2]+2)),4,160)}}
 const X=v=>w/2+(v-plan.x)*plan.s,Y=v=>h/2-(v-plan.y)*plan.s,cell=(cx,cy,r)=>x.fillRect(X(cx),Y(cy+r),r*plan.s+.6,r*plan.s+.6);
 if(map3){x.fillStyle='#10293a';for(const[i,j]of map3.seen)cell(i*map3.fres,j*map3.fres,map3.fres)}
 x.imageSmoothingEnabled=true;for(const t of tiles.values())if(t.img)x.drawImage(t.img,X(t.i*tileSize),Y(-t.j*tileSize),tileSize*plan.s+.6,tileSize*plan.s+.6);
 const every=plan.s>18?1:5;x.lineWidth=1;for(let m=Math.floor((plan.x-w/2/plan.s)/every)*every;X(m)<w;m+=every){x.strokeStyle=m%5?'#35c2ff1c':'#35c2ff45';x.beginPath();x.moveTo(X(m),0);x.lineTo(X(m),h);x.stroke()}
 for(let m=Math.floor((plan.y-h/2/plan.s)/every)*every;Y(m)>0;m+=every){x.strokeStyle=m%5?'#35c2ff1c':'#35c2ff45';x.beginPath();x.moveTo(0,Y(m));x.lineTo(w,Y(m));x.stroke()}
 if(map3&&$('pwalls').checked){x.fillStyle='#7ef0d8cc';for(const[i,j]of map3.col)cell(i*map3.res,j*map3.res,map3.res)}
 if($('ptrail').checked&&S.trail.length){x.strokeStyle='#59ccff';x.lineWidth=2;x.beginPath();S.trail.forEach((q,i)=>i?x.lineTo(X(q[0]),Y(q[1])):x.moveTo(X(q[0]),Y(q[1])));x.stroke()}
 if(S.g.home){const[hx,hy]=S.g.home;x.strokeStyle='#ccc';x.lineWidth=2;x.beginPath();x.arc(X(hx),Y(hy),9,0,7);x.stroke();text(x,'H',X(hx),Y(hy),{size:11,bold:true,shadow:true})}
 x.strokeStyle='#ffb84d';x.lineWidth=2;x.beginPath();Mission.points.forEach((q,i)=>i?x.lineTo(X(q.x),Y(q.y)):x.moveTo(X(q.x),Y(q.y)));x.stroke();
 Mission.points.forEach((q,i)=>{x.fillStyle=i===Mission.sel?'#fff':'#e76624';x.beginPath();x.arc(X(q.x),Y(q.y),10,0,7);x.fill();text(x,String(i+1),X(q.x),Y(q.y),{size:11,bold:true,color:i===Mission.sel?'#000':'#fff'})});
 if(p){x.save();x.translate(X(p.x),Y(p.y));x.rotate(-p.yaw);x.fillStyle='#4df28c';x.strokeStyle='#04121b';x.lineWidth=2;x.beginPath();x.moveTo(17,0);x.lineTo(-11,11);x.lineTo(-5,0);x.lineTo(-11,-11);x.closePath();x.fill();x.stroke();x.restore()}
 const bar=[.5,1,2,5,10,20,50].find(m=>m*plan.s>=80)||100;x.fillStyle='#fff';x.fillRect(16,h-18,bar*plan.s,3);x.fillRect(16,h-24,2,9);x.fillRect(14+bar*plan.s,h-24,2,9);text(x,bar+' m',16+bar*plan.s/2,h-31,{size:12,shadow:true});
 text(x,'N ↑',w-24,18,{size:13,bold:true,shadow:true});
 $('pinfo').textContent=plan.hover?`x ${plan.hover[0].toFixed(2)}  y ${plan.hover[1].toFixed(2)}`:`${tiles.size} photo tiles`}
const planAt=e=>{const c=$('plan');return[plan.x+(e.offsetX-c.clientWidth/2)/plan.s,plan.y-(e.offsetY-c.clientHeight/2)/plan.s]};
{const c=$('plan');
 c.addEventListener('pointerdown',e=>{c.setPointerCapture(e.pointerId);plan.drag={x:e.clientX,y:e.clientY,moved:0}});
 c.addEventListener('pointermove',e=>{const d=plan.drag;if(d){const dx=e.clientX-d.x,dy=e.clientY-d.y;d.x=e.clientX;d.y=e.clientY;d.moved+=Math.abs(dx)+Math.abs(dy);if(d.moved>5){plan.auto=plan.follow=false;$('pfollow').className='';plan.x-=dx/plan.s;plan.y+=dy/plan.s}}plan.hover=planAt(e);drawPlan()});
 c.addEventListener('pointerup',e=>{if(plan.drag&&plan.drag.moved<=5&&$('pway').checked){const[px,py]=planAt(e);Mission.add(px,py,chosenDepth())}plan.drag=null;drawPlan()});
 c.addEventListener('pointerleave',()=>{if(!plan.drag){plan.hover=null;drawPlan()}});
 c.addEventListener('wheel',e=>{e.preventDefault();const[ax,ay]=planAt(e),k=e.deltaY<0?1.2:1/1.2,s=clamp(plan.s*k,3,400);plan.auto=false;plan.x=ax+(plan.x-ax)*plan.s/s;plan.y=ay+(plan.y-ay)*plan.s/s;plan.s=s;drawPlan()},{passive:false})}
$('pfit').onclick=()=>{plan.auto=true;plan.follow=false;$('pfollow').className='';drawPlan()};
$('pfollow').onclick=()=>{plan.follow=!plan.follow;plan.auto=false;$('pfollow').className=plan.follow?'on':'';drawPlan()};
$('pwalls').onchange=$('ptrail').onchange=()=>drawPlan();
onState(()=>drawPlan());Mission.subs.push(()=>{drawPlan();drawSonar()});

// ---- time charts (one axis each; blue and orange are the first two slots of a colour-blind-checked dark palette) ----
const BLUE='#338ced',ORANGE='#e76624';
const CHARTS=[['Depth','m',[['vehicle',r=>r[1]],['bottom',r=>r[1]==null||r[2]==null?null:r[1]+r[2]+.2]],{down:true,zero:true}],['Height above bottom','m',[['height',r=>r[2]]],{zero:true}],
 ['Speed over the bottom','m/s',[['speed',r=>r[3]]],{zero:true,min:.5}],['Heading','°',[['heading',r=>r[4]]],{fixed:[0,360],wrap:true}],['Tilt','°',[['roll',r=>r[7]],['pitch',r=>r[8]]],{min:5}],
 ['Battery voltage','V',[['voltage',r=>r[5]]],{}],['Battery current','A',[['current',r=>r[6]]],{zero:true,min:1}],['Nearest obstacle ahead','m',[['distance',r=>r[9]]],{zero:true}]];
let history_=[];
function buildCharts(){$('charts').replaceChildren(...CHARTS.map((c,i)=>{const cvs=el('canvas',{className:'chart'});c.canvas=cvs;cvs.onpointermove=e=>{c.hover=e.offsetX;drawChart(c)};cvs.onpointerleave=()=>{c.hover=null;drawChart(c)};
 const legend=el('div',{className:'row hint'});if(c[2].length>1)c[2].forEach(([n],k)=>legend.append(el('span',{innerHTML:`<span style="display:inline-block;width:14px;height:3px;background:${[BLUE,ORANGE][k]};vertical-align:middle"></span> ${n}`})));
 return el('section',{className:'card'},el('h2',{textContent:`${c[0]} (${c[1]})`}),legend,cvs)}))}
function niceStep(span){const p=10**Math.floor(Math.log10(span/4)),m=span/4/p;return p*(m<1.5?1:m<3?2:m<7?5:10)}
function drawChart(c){const s=sizeCanvas(c.canvas);if(!s)return;const{x,w,h}=s,[,unit,series,o]=c,seconds=+$('span').value,l=42,r=56,t=8,b=20,W=w-l-r,H=h-t-b,now=history_.length?history_[history_.length-1][0]:0,rows=history_.filter(q=>q[0]>=now-seconds);
 const vals=series.flatMap(([,f])=>rows.map(f)).filter(v=>v!=null);let lo=o.zero?0:Math.min(...vals),hi=Math.max(...vals);if(o.fixed)[lo,hi]=o.fixed;
 if(!vals.length){text(x,'no readings yet',w/2,h/2,{color:'#87a8ba'});return}if(hi-lo<(o.min||.4)){const m=(hi+lo)/2,k=(o.min||.4)/2;lo=o.zero?0:m-k;hi=o.zero?(o.min||.4):m+k}
 const step=o.fixed?90:niceStep(hi-lo);lo=Math.floor(lo/step)*step;hi=Math.ceil(hi/step)*step;
 const X=q=>l+W*(1-(now-q)/seconds),Y=v=>o.down?t+(v-lo)/(hi-lo)*H:t+H-(v-lo)/(hi-lo)*H,digits=step<.1?2:step<1?1:0;
 x.lineWidth=1;for(let v=lo;v<=hi+step/2;v+=step){x.strokeStyle='#1d3849';x.beginPath();x.moveTo(l,Y(v));x.lineTo(l+W,Y(v));x.stroke();text(x,v.toFixed(digits),l-6,Y(v),{align:'right',size:10,color:'#87a8ba'})}
 for(let i=0;i<=4;i++){const ago=seconds*(1-i/4);text(x,ago?`−${ago>=120?ago/60+' min':ago+' s'}`:'now',l+W*i/4,h-9,{size:10,color:'#87a8ba'})}
 series.forEach(([,f],k)=>{x.strokeStyle=[BLUE,ORANGE][k];x.lineWidth=2;x.beginPath();let pen=false,prev=null,last=null;for(const q of rows){const v=f(q);if(v==null){pen=false;continue}
   if(o.wrap&&prev!=null&&Math.abs(v-prev)>180)pen=false;pen?x.lineTo(X(q[0]),Y(v)):x.moveTo(X(q[0]),Y(v));pen=true;prev=v;last=v}x.stroke();
  if(last!=null)text(x,last.toFixed(Math.max(digits,1)),l+W+6,clamp(Y(last)+(series.length>1?(k?7:-7):0),t+6,t+H),{align:'left',size:12,bold:true})});
 if(c.hover!=null&&rows.length){const at=now-seconds*(1-(c.hover-l)/W);let q=rows[0];for(const z of rows)if(Math.abs(z[0]-at)<Math.abs(q[0]-at))q=z;const px=X(q[0]);x.strokeStyle='#fff8';x.lineWidth=1;x.beginPath();x.moveTo(px,t);x.lineTo(px,t+H);x.stroke();
  const lines=[`${Math.round(now-q[0])} s ago`,...series.map(([n,f])=>`${n} ${f(q)==null?'–':f(q).toFixed(2)} ${unit}`)],bx=clamp(px+8,l,w-138);x.fillStyle='#04121bee';x.fillRect(bx,t+2,132,lines.length*15+6);lines.forEach((s_,i)=>text(x,s_,bx+6,t+12+i*15,{align:'left',size:11}))}}
function drawCharts(){for(const c of CHARTS)if(c.canvas&&visible(c.canvas))drawChart(c);
 if(!$('tablecard').hidden){const head=['seconds ago','depth m','above bottom m','speed m/s','heading °','voltage V','current A','roll °','pitch °','obstacle m'],now=history_.length?history_[history_.length-1][0]:0;
  $('readings').innerHTML='<tr>'+head.map(n=>`<th>${n}</th>`).join('')+'</tr>'+history_.slice(-40).reverse().map(q=>'<tr><td>'+Math.round(now-q[0])+'</td>'+q.slice(1).map(v=>`<td>${v??'–'}</td>`).join('')+'</tr>').join('')}}
async function historyLoop(){if(page==='sensors'&&!document.hidden)try{history_=await(await fetch('/history')).json();drawCharts()}catch(e){}setTimeout(historyLoop,1000)}
buildCharts();historyLoop();$('span').onchange=drawCharts;$('astable').onchange=()=>{$('tablecard').hidden=!$('astable').checked;drawCharts()};
