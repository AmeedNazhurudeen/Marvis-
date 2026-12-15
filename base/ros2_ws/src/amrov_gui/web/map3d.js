'use strict';
// ---- live 3D map (WebGL): only what the sensors have found; no assumed size or depth. x east, y north, z up, surface z=0 ----
const cv=$('map'),gl=cv.getContext('webgl',{preserveDrawingBuffer:true,antialias:true});
let dirty=true,map3=null,cam={az:-Math.PI/2,el:1.0,d:9,t:[0,0,-1.5]},goal=null,camTouched=false,follow=false,depthTouched=false,hover=null,useCam=false,base=-2,echoes=[],beam=null,triN=0,linN=0;
let clickMode='go',corner=null,ruler=[];const layers={mos:true,echo:true,trail:true};
function setDepth(v){const e=$('tdep');e.value=clamp(v,+e.min,+e.max).toFixed(1);$('tdepv').textContent=(+e.value).toFixed(1)+' m';dirty=true}
const chosenDepth=()=>+$('tdep').value;
$('tdep').oninput=()=>{depthTouched=true;setDepth(chosenDepth())};
// the slider reaches as deep as the sensors say there is water; nothing is preset
function depthRange(){const known=[];if(S.g.depth!=null&&altitude())known.push(S.g.depth+altitude());
 if(map3&&map3.floor.length)known.push(-Math.min(...map3.floor.map(f=>f[2])));$('tdep').max=Math.max(1,known.length?Math.max(...known)-.3:(S.g.depth||0)+3).toFixed(1)}
const sh=(t,s)=>{const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o};
let loc,triBuf,linBuf,dynBuf,prog,tprog,tloc;
if(gl){prog=gl.createProgram();gl.attachShader(prog,sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec4 c;uniform mat4 m;uniform float ps;varying vec4 v;void main(){gl_Position=m*vec4(p,1.0);gl_PointSize=ps;v=c;}'));
 gl.attachShader(prog,sh(gl.FRAGMENT_SHADER,'precision mediump float;varying vec4 v;void main(){gl_FragColor=v;}'));gl.linkProgram(prog);gl.useProgram(prog);
 loc={p:gl.getAttribLocation(prog,'p'),c:gl.getAttribLocation(prog,'c'),m:gl.getUniformLocation(prog,'m'),ps:gl.getUniformLocation(prog,'ps')};gl.enableVertexAttribArray(loc.p);gl.enableVertexAttribArray(loc.c);
 triBuf=gl.createBuffer();linBuf=gl.createBuffer();dynBuf=gl.createBuffer();
 tprog=gl.createProgram();gl.attachShader(tprog,sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec2 t;uniform mat4 m;varying vec2 u;void main(){gl_Position=m*vec4(p,1.0);u=t;}'));
 gl.attachShader(tprog,sh(gl.FRAGMENT_SHADER,'precision mediump float;uniform sampler2D s;varying vec2 u;void main(){vec4 c=texture2D(s,u);if(c.a<0.5)discard;gl_FragColor=c;}'));gl.linkProgram(tprog);
 tloc={p:gl.getAttribLocation(tprog,'p'),t:gl.getAttribLocation(tprog,'t'),m:gl.getUniformLocation(tprog,'m')}}
else $('hover').textContent='This browser has no WebGL, so the 3D map cannot be drawn.';
const vert=(o,p,c)=>o.push(p[0],p[1],p[2],c[0],c[1],c[2],1);
const line=(o,a,b,c)=>{vert(o,a,c);vert(o,b,c)};
// a flat four-cornered face; ca colours the first two corners (bottom edge), cb the other two (top edge)
function face(o,a,b,c,d,ca,cb){vert(o,a,ca);vert(o,b,ca);vert(o,c,cb);vert(o,a,ca);vert(o,c,cb);vert(o,d,cb)}
const mul=(c,h)=>[c[0]*h,c[1]*h,c[2]*h];
// colour by depth over whatever range has been found: light near the surface, violet deep down
function ramp(z,top,bot){const k=clamp((top-z)/Math.max(.5,top-bot),0,1),s=[[.55,.98,.86],[.25,.72,1],[.62,.45,.95]],n=k<.5?0:1,f=k*2-n;return[0,1,2].map(i=>s[n][i]+(s[n+1][i]-s[n][i])*f)}
function setMap(m){map3=m;if(!gl||!m)return;const T=[],L=[],r=m.res,zr=m.zres,fr=m.fres,runs=new Map();let top=-1e9,bot=1e9;
 for(const c of m.col){const k=c[0]+','+c[1];if(!runs.has(k))runs.set(k,[]);runs.get(k).push([c[2],c[3]]);top=Math.max(top,(c[3]+1)*zr);bot=Math.min(bot,c[2]*zr)}
 for(const f of m.floor)bot=Math.min(bot,f[2]);
 base=bot<1e9?bot-.02:-(S.g.depth||1)-.5;if(top<-1e8)top=base+1;
 const rgb=(R,G,B)=>[R/255,G/255,B/255];
 // explored water (flat, under everything), with a line each metre for scale; measured bottom on top of it
 for(const[i,j]of m.seen){const x=i*fr,y=j*fr,z=base-.02,c=[.07,.17,.22];face(T,[x,y,z],[x+fr,y,z],[x+fr,y+fr,z],[x,y+fr,z],c,c);
  if(((i%5)+5)%5===0)line(L,[x,y,z+.01],[x,y+fr,z+.01],[.14,.32,.4]);if(((j%5)+5)%5===0)line(L,[x,y,z+.01],[x+fr,y,z+.01],[.14,.32,.4])}
 for(const[i,j,z,R,G,B]of m.floor){const x=i*fr,y=j*fr,c=useCam&&R>=0?rgb(R,G,B):mul(ramp(z,top,base),.42);face(T,[x,y,z],[x+fr,y,z],[x+fr,y+fr,z],[x,y+fr,z],c,c)}
 const covered=(i,j,a,b)=>(runs.get(i+','+j)||[]).some(([p,q])=>p<=a&&q>=b);
 for(const[i,j,k0,k1,R,G,B]of m.col){const x=i*r,y=j*r,X=x+r,Y=y+r,z=k0*zr,Z=(k1+1)*zr,cam_=useCam&&R>=0,lo=cam_?rgb(R,G,B):ramp(z,top,base),hi=cam_?lo:ramp(Z,top,base);
  face(T,[x,y,Z],[X,y,Z],[X,Y,Z],[x,Y,Z],hi,hi);
  for(const[di,dj,a,b,s]of[[-1,0,[x,Y],[x,y],.78],[1,0,[X,y],[X,Y],.78],[0,-1,[x,y],[X,y],.62],[0,1,[X,Y],[x,Y],.62]]){if(covered(i+di,j+dj,k0,k1))continue;
   face(T,[a[0],a[1],z],[b[0],b[1],z],[b[0],b[1],Z],[a[0],a[1],Z],mul(lo,s),mul(hi,s));
   line(L,[a[0],a[1],Z],[b[0],b[1],Z],hi.map(v=>Math.min(1,v*1.25+.1)));line(L,[a[0],a[1],z],[b[0],b[1],z],mul(lo,.4))}}
 gl.bindBuffer(gl.ARRAY_BUFFER,triBuf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(T),gl.STATIC_DRAW);triN=T.length/7;
 gl.bindBuffer(gl.ARRAY_BUFFER,linBuf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(L),gl.STATIC_DRAW);linN=L.length/7;
 depthRange();fit();shapeTiles();dirty=true}
// keep everything found so far in view, moving gently and only when the map has grown noticeably
function fit(){if(!map3)return;let a=1e9,b=-1e9,c=1e9,d=-1e9;const take=(x,y)=>{a=Math.min(a,x);b=Math.max(b,x);c=Math.min(c,y);d=Math.max(d,y)};
 for(const s of map3.seen)take(s[0]*map3.fres,s[1]*map3.fres);for(const s of map3.col)take(s[0]*map3.res,s[1]*map3.res);if(a>b)return;
 const asp=(cv.clientWidth||1)/(cv.clientHeight||1),next={t:[(a+b)/2,(c+d)/2,base/2],d:Math.max(5,1.25*Math.max(d-c,(b-a)/asp)+1)};
 if(!goal||Math.hypot(next.t[0]-goal.t[0],next.t[1]-goal.t[1])>.6||Math.abs(next.d-goal.d)>1)goal=next}
// the sonar as it happens: the current beam and the last few seconds of echoes
function liveEchoes(beams){const p=vehiclePose();if(!p)return;const h=p.yaw,z=-p.depth+.148,ox=p.x+.15*Math.cos(h),oy=p.y+.15*Math.sin(h),now=Date.now();
 for(const[b,rng,max]of beams){const a=h+b,d=rng>0?rng:Math.min(max,4),q=[ox+d*Math.cos(a),oy+d*Math.sin(a),z];beam=[[ox,oy,z],q];if(rng>0)echoes.push([...q,now])}
 echoes=echoes.filter(e=>now-e[3]<5000)}
const sub3=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>{const l=Math.hypot(...a)||1;return[a[0]/l,a[1]/l,a[2]/l]};
const TAN=Math.tan(.4);
function view3(){const ce=Math.cos(cam.el),eye=[cam.t[0]+cam.d*ce*Math.cos(cam.az),cam.t[1]+cam.d*ce*Math.sin(cam.az),cam.t[2]+cam.d*Math.sin(cam.el)],f=unit(sub3(cam.t,eye)),r=unit(cross(f,[0,0,1])),u=cross(r,f);return{eye,f,r,u,asp:(cv.clientWidth||1)/(cv.clientHeight||1)}}
function matrix(V){const n=.1,far=400,sx=1/(TAN*V.asp),sy=1/TAN,a=(far+n)/(n-far),b=2*far*n/(n-far),R=V.r,U=V.u,F=V.f,e=V.eye,tr=-dot(R,e),tu=-dot(U,e),tf=dot(F,e);
 return new Float32Array([sx*R[0],sy*U[0],-a*F[0],F[0], sx*R[1],sy*U[1],-a*F[1],F[1], sx*R[2],sy*U[2],-a*F[2],F[2], sx*tr,sy*tu,a*tf+b,-tf])}
function project(p,M=matrix(view3())){const c=[0,1,2,3].map(i=>M[i]*p[0]+M[4+i]*p[1]+M[8+i]*p[2]+M[12+i]);return c[3]<=0?null:[(c[0]/c[3]+1)/2*cv.clientWidth,(1-c[1]/c[3])/2*cv.clientHeight]}
function draw(buf,count,mode){if(!count)return;gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.vertexAttribPointer(loc.p,3,gl.FLOAT,false,28,0);gl.vertexAttribPointer(loc.c,4,gl.FLOAT,false,28,12);gl.drawArrays(mode,0,count)}
function dyn(o,mode){if(!o.length)return;gl.bindBuffer(gl.ARRAY_BUFFER,dynBuf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(o),gl.DYNAMIC_DRAW);draw(dynBuf,o.length/7,mode)}
function ring(o,q,radius,c){for(let i=0;i<24;i++){const a=i*Math.PI/12,b=(i+1)*Math.PI/12;line(o,[q[0]+radius*Math.cos(a),q[1]+radius*Math.sin(a),q[2]],[q[0]+radius*Math.cos(b),q[1]+radius*Math.sin(b),q[2]],c)}}
function vehicle(T,p,h){const c=Math.cos(h),s=Math.sin(h),P=(i,j,k)=>[p[0]+c*i-s*j,p[1]+s*i+c*j,p[2]+k],body=[.3,.95,.55];
 const q=[[-.23,-.29],[.23,-.29],[.23,.29],[-.23,.29]];face(T,P(...q[0],.13),P(...q[1],.13),P(...q[2],.13),P(...q[3],.13),body,body);
 for(let i=0;i<4;i++){const a=q[i],b=q[(i+1)%4],col=mul(body,i===1?.8:.55);face(T,P(...a,-.13),P(...b,-.13),P(...b,.13),P(...a,.13),col,col)}
 face(T,P(.23,-.16,.14),P(.5,0,.14),P(.5,0,.14),P(.23,.16,.14),[1,1,1],[1,1,1])}
function labels(M){const out=[],tag=(p,text,cls)=>{const s=project(p,M);if(s)out.push(el('span',{className:cls||'',textContent:text,style:`left:${s[0]}px;top:${s[1]}px`}))};
 Mission.points.forEach((q,i)=>tag([q.x,q.y,-q.depth],`${i+1} · ${q.depth.toFixed(1)} m`));
 if(S.g.home&&S.g.pose)tag([S.g.home[0],S.g.home[1],base+.05],'home','ruler');
 if(ruler.length){const[a,b]=[ruler[0],ruler[1]||hover];if(b)tag([(a[0]+b[0])/2,(a[1]+b[1])/2,-chosenDepth()],Math.hypot(b[0]-a[0],b[1]-a[1]).toFixed(2)+' m','ruler')}
 $('labels').replaceChildren(...out)}
function render(){requestAnimationFrame(render);if(!gl||!visible(cv))return;const w=Math.round(cv.clientWidth*devicePixelRatio),h=Math.round(cv.clientHeight*devicePixelRatio);
 if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;dirty=true}
 const v=vehiclePose(),p=v?[v.x,v.y,-v.depth]:null;
 const aim=follow&&p?{t:p,d:cam.d}:(!camTouched&&goal?goal:null);
 if(aim&&Math.hypot(...sub3(aim.t,cam.t),aim.d-cam.d)>.02){cam.t=cam.t.map((x,i)=>x+(aim.t[i]-x)*.12);cam.d+=(aim.d-cam.d)*.12;dirty=true}
 if(!dirty||!w||!h)return;dirty=false;
 gl.viewport(0,0,w,h);gl.clearColor(.02,.055,.08,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);const M=matrix(view3());gl.uniformMatrix4fv(loc.m,false,M);gl.uniform1f(loc.ps,4*devicePixelRatio);
 draw(triBuf,triN,gl.TRIANGLES);drawMosaic(M);draw(linBuf,linN,gl.LINES);
 const L=[],T=[],D=[],g=S.g,orange=[1,.72,.3],z=-chosenDepth();
 if(g.home)ring(L,[g.home[0],g.home[1],base+.03],.3,[.7,.7,.7]);
 if(layers.trail)for(let i=1;i<S.trail.length;i++)line(L,S.trail[i-1],S.trail[i],[.35,.8,1]);
 if(layers.echo){if(beam&&p)line(L,beam[0],beam[1],[.45,.55,.2]);for(const e of echoes)vert(D,e,[1,.95,.4])}
 if(p){vehicle(T,p,v.yaw);line(L,p,[p[0],p[1],base],[.3,.95,.55]);ring(L,[p[0],p[1],base+.03],.29,[.3,.95,.55])}
 if(g.waypoints&&g.waypoints.length&&p&&['goto','survey','return'].includes(g.mode)){let a=p;g.waypoints.slice(g.index).forEach(q=>{const b=[q[0],q[1],-(q[2]??g.depth_target??0)];line(L,a,b,orange);ring(L,b,.15,orange);a=b})}
 Mission.points.forEach((q,i)=>{const b=[q.x,q.y,-q.depth];ring(L,b,i===Mission.sel?.34:.2,i===Mission.sel?[1,1,1]:[1,.6,.2]);line(L,b,[q.x,q.y,base],[.45,.32,.15]);if(i){const a=Mission.points[i-1];line(L,[a.x,a.y,-a.depth],b,[.8,.55,.25])}});
 if(ruler.length){const[a,b]=[ruler[0],ruler[1]||hover];if(b)line(L,[a[0],a[1],z],[b[0],b[1],z],[1,1,1])}
 if(corner&&hover){const[x0,y0]=corner,[x1,y1]=hover,c=[1,.85,.3];[[x0,y0,x1,y0],[x1,y0,x1,y1],[x1,y1,x0,y1],[x0,y1,x0,y0]].forEach(([a,b,d,e])=>line(L,[a,b,z],[d,e,z],c))}
 if(hover&&clickMode!=='look'){const q=[hover[0],hover[1],z],c=[1,1,1];ring(L,q,.3,c);ring(L,q,.08,c);line(L,[q[0],q[1],0],[q[0],q[1],Math.min(base,z)],[.75,.75,.75])}
 dyn(T,gl.TRIANGLES);dyn(L,gl.LINES);dyn(D,gl.POINTS);labels(M)}
// where the mouse points, on the level at the chosen depth
function pick(e){const r=cv.getBoundingClientRect(),V=view3(),nx=2*(e.clientX-r.left)/r.width-1,ny=1-2*(e.clientY-r.top)/r.height,d=[0,1,2].map(i=>V.f[i]+V.r[i]*nx*TAN*V.asp+V.u[i]*ny*TAN),t=(-chosenDepth()-V.eye[2])/d[2];
 return t>0&&t<400?[V.eye[0]+t*d[0],V.eye[1]+t*d[1]]:null}
const HINTS={go:'click to go to',way:'click to add a waypoint at',area:'click a corner of the survey area at',measure:'click to measure from',look:''};
function tip(){$('hover').textContent=hover&&clickMode!=='look'?`${corner?'click the opposite corner at':HINTS[clickMode]} x ${hover[0].toFixed(1)}, y ${hover[1].toFixed(1)}, depth ${chosenDepth().toFixed(1)} m`:'drag to turn · right-drag to move · wheel to zoom · Shift+wheel depth'}
function mapClick(q){depthTouched=true;
 if(clickMode==='go')cmd('goto',{x:q[0],y:q[1],depth:chosenDepth()});
 else if(clickMode==='way')Mission.add(q[0],q[1],chosenDepth());
 else if(clickMode==='area'){if(!corner)corner=q;else{Mission.area(corner,q,+$('spacing').value,chosenDepth());corner=null;toast('Survey lines added to the mission. Press Start mission.')}}
 else if(clickMode==='measure')ruler=ruler.length===1?[ruler[0],q]:[q];
 dirty=true}
let drag=null;
cv.addEventListener('contextmenu',e=>e.preventDefault());
cv.addEventListener('pointerdown',e=>{cv.setPointerCapture(e.pointerId);drag={x:e.clientX,y:e.clientY,b:e.button,moved:0}});
cv.addEventListener('pointermove',e=>{if(drag){const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;drag.moved+=Math.abs(dx)+Math.abs(dy);
   if(drag.moved>5){camTouched=true;hover=null;if(drag.b===2||e.shiftKey){const k=cam.d*.0015,V=view3(),fh=[-Math.cos(cam.az),-Math.sin(cam.az)];follow=false;$('follow').className='';cam.t=[cam.t[0]-V.r[0]*dx*k+fh[0]*dy*k,cam.t[1]-V.r[1]*dx*k+fh[1]*dy*k,cam.t[2]]}
    else{cam.az-=dx*.007;cam.el=clamp(cam.el+dy*.007,.05,1.55)}}}
  else hover=pick(e);tip();dirty=true});
cv.addEventListener('pointerup',e=>{if(drag&&drag.b===0&&drag.moved<=5&&!e.shiftKey){const q=pick(e);if(q)mapClick(q)}drag=null});
cv.addEventListener('pointerleave',()=>{if(!drag){hover=null;tip();dirty=true}});
cv.addEventListener('wheel',e=>{e.preventDefault();const s=(e.deltaY||e.deltaX)<0;if(e.shiftKey){depthTouched=true;setDepth(chosenDepth()+(s?.1:-.1)*-1)}else{camTouched=true;cam.d=clamp(cam.d*(s?.87:1.15),2,120)}hover=pick(e);tip();dirty=true},{passive:false});
$('vtop').onclick=()=>{cam.az=-Math.PI/2;cam.el=1.55;dirty=true};
$('v3').onclick=()=>{cam.az=-Math.PI/2;cam.el=1.0;dirty=true};
$('vfit').onclick=()=>{camTouched=false;follow=false;$('follow').className='';goal=null;fit();dirty=true};
$('follow').onclick=()=>{follow=!follow;$('follow').className=follow?'on':'';if(follow)cam.d=Math.min(cam.d,8);dirty=true};
$('vcol').onclick=()=>{useCam=!useCam;$('vcol').textContent=useCam?'Colour: camera':'Colour: depth';setMap(map3)};
for(const[id,key]of[['vmos','mos'],['vecho','echo'],['vtrail','trail']])$(id).onclick=()=>{layers[key]=!layers[key];$(id).className=layers[key]?'on':'';dirty=true};
$('vclear').onclick=()=>{if(!confirm('Forget the 3D map and photo map and start again?'))return;cmd('clear_map');echoes=[];S.trail.length=0;goal=null;camTouched=false};
// the photo map: one picture per tile, laid over the bottom the DVL measured (the Photo map page uses the same pictures)
let tiles=new Map(),tileSize=2.56;
function floorAt(){const fr=map3?map3.fres:.2,h=new Map();if(map3)for(const f of map3.floor)h.set(f[0]+','+f[1],f[2]);const all=[...h.values()].sort((a,b)=>a-b),mid=all.length?all[all.length>>1]:base;
 return(x,y)=>{const i=Math.floor(x/fr),j=Math.floor(y/fr);for(let r=0;r<7;r++){let sum=0,n=0;for(let a=-r;a<=r;a++)for(let b=-r;b<=r;b++){const v=h.get((i+a)+','+(j+b));if(v!==undefined){sum+=v;n++}}if(n)return sum/n}return mid}}
function shapeTiles(){if(!gl)return;const z=floorAt();for(const t of tiles.values()){const o=[],N=8,T=tileSize,P=(a,b)=>{const x=t.i*T+a*T/N,y=-t.j*T-b*T/N;o.push(x,y,z(x,y)+.04,a/N,b/N)};
  for(let a=0;a<N;a++)for(let b=0;b<N;b++){P(a,b);P(a+1,b);P(a+1,b+1);P(a,b);P(a+1,b+1);P(a,b+1)}gl.bindBuffer(gl.ARRAY_BUFFER,t.buf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(o),gl.STATIC_DRAW);t.count=o.length/5}dirty=true}
function setMosaic(m){tileSize=m.size;const keep=new Set();for(const[i,j,v]of m.tiles){const k=i+','+j;keep.add(k);let t=tiles.get(k);if(!t){t={i,j,v:0,buf:gl&&gl.createBuffer(),tex:null,img:null,count:0};tiles.set(k,t)}
  if(t.v!==v){t.v=v;const img=new Image();img.onload=()=>{t.img=img;if(gl){if(!t.tex)t.tex=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,t.tex);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,img);
     for(const[p,q]of[[gl.TEXTURE_MIN_FILTER,gl.LINEAR],[gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE],[gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE]])gl.texParameteri(gl.TEXTURE_2D,p,q);shapeTiles()}drawPlan()};img.src=`/tile?i=${i}&j=${j}&v=${v}`}}
 for(const k of[...tiles.keys()])if(!keep.has(k))tiles.delete(k);dirty=true}
function drawMosaic(M){if(!layers.mos||!tiles.size)return;gl.useProgram(tprog);gl.uniformMatrix4fv(tloc.m,false,M);gl.disableVertexAttribArray(loc.c);gl.enableVertexAttribArray(tloc.p);gl.enableVertexAttribArray(tloc.t);
 for(const t of tiles.values()){if(!t.tex||!t.count)continue;gl.bindTexture(gl.TEXTURE_2D,t.tex);gl.bindBuffer(gl.ARRAY_BUFFER,t.buf);gl.vertexAttribPointer(tloc.p,3,gl.FLOAT,false,20,0);gl.vertexAttribPointer(tloc.t,2,gl.FLOAT,false,20,12);gl.drawArrays(gl.TRIANGLES,0,t.count)}
 gl.disableVertexAttribArray(tloc.t);gl.useProgram(prog);gl.enableVertexAttribArray(loc.p);gl.enableVertexAttribArray(loc.c)}
onState(s=>{if(s.mosaic)setMosaic(s.mosaic);if(s.map3d)setMap(s.map3d);liveEchoes(s.beams||[]);const g=S.g;
 if(g.pose&&!depthTouched){depthRange();setDepth(g.depth_target??(g.depth>.4?g.depth:1.5))}dirty=true});
Mission.subs.push(()=>{dirty=true});
render();tip();
