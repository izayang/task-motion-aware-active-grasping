const $ = (s) => root.querySelector(s);
async function unpack(value) {
  const bytes = Uint8Array.from(atob(value.trim()), c => c.charCodeAt(0));
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
  return JSON.parse(await new Response(stream).text());
}
const data = await unpack(root.querySelector('[data-payload]').textContent);
let caseIndex = 0, frameIndex = 0, playing = false, timer = null;
let yaw = -1.9, pitch = .5, zoom = 1;
const select = $('[data-case]'), slider = $('[data-frame]'), play = $('[data-play]');
for (let i=0; i<data.length; i++) {
  const opt=document.createElement('option');opt.value=i;opt.textContent=data[i].name;select.append(opt);
}
function applyState(state) {
  const s=state?.privateContent;
  if(s?.view!==root.id)return;
  caseIndex=Math.max(0,Math.min(data.length-1,Number(s.caseIndex)||0));
  frameIndex=Math.max(0,Math.min(data[caseIndex].frames.length-1,Number(s.frameIndex)||0));
  yaw=Number.isFinite(s.yaw)?s.yaw:yaw;pitch=Number.isFinite(s.pitch)?s.pitch:pitch;
  zoom=Number.isFinite(s.zoom)?s.zoom:zoom;
}
applyState(window.openai?.widgetState);
function remember() {
  window.openai?.setWidgetState({modelContent:{view:root.id,trial:data[caseIndex].trial,frame:frameIndex+1},
    privateContent:{view:root.id,caseIndex,frameIndex,yaw,pitch,zoom}})?.catch(()=>{});
}
function halt(){playing=false;clearTimeout(timer);play.textContent='Play';}
function update(){
  select.value=caseIndex;slider.max=data[caseIndex].frames.length-1;slider.value=frameIndex;
  $('[data-progress]').textContent=`Trial  ${frameIndex+1} / ${data[caseIndex].frames.length} frames · Recorded at ${data[caseIndex].elapsed[frameIndex].toFixed(2)} s`;
  draw();
}
function step(){
  if(!playing)return;
  if(frameIndex>=data[caseIndex].frames.length-1){halt();remember();return;}
  frameIndex++;update();timer=setTimeout(step,430);
}
play.addEventListener('click',()=>{
  if(playing){halt();remember();return;}
  if(frameIndex===data[caseIndex].frames.length-1)frameIndex=0;
  playing=true;play.textContent='Pause';update();timer=setTimeout(step,430);
});
slider.addEventListener('input',()=>{halt();frameIndex=Number(slider.value);update();});
slider.addEventListener('change',remember);
select.addEventListener('change',()=>{halt();caseIndex=Number(select.value);frameIndex=0;zoom=1;update();remember();});
window.addEventListener('openai:set_globals',e=>{if(e.detail?.globals?.widgetState){halt();applyState(e.detail.globals.widgetState);update();}});
const probe=document.createElement('span');probe.hidden=true;root.append(probe);
function color(token){probe.style.color=`var(${token})`;return getComputedStyle(probe).color;}
function palette(){return {fg:color('--foreground'),muted:color('--muted-foreground'),grid:color('--border'),
  empty:color('--muted'),bg:color('--background'),s1:color('--viz-series-1'),s2:color('--viz-series-2'),s3:color('--viz-series-3'),s4:color('--viz-series-4')};}
function context(canvas,height){
  const w=canvas.parentElement.clientWidth,h=height,dpr=window.devicePixelRatio||1;
  canvas.style.width='100%';canvas.style.height=h+'px';
  canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
  const c=canvas.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);
  c.clearRect(0,0,w,h);
  const style=getComputedStyle(root);c.font=`${style.fontSize} ${style.fontFamily}`;
  return {c,w,h};
}
function setupOrbit(canvas){
  let previous=null;
  canvas.addEventListener('pointerdown',e=>{previous=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);});
  canvas.addEventListener('pointermove',e=>{if(!previous)return;yaw+=(e.clientX-previous[0])*.01;pitch=Math.max(-1.5,Math.min(1.5,pitch+(e.clientY-previous[1])*.008));previous=[e.clientX,e.clientY];draw();});
  canvas.addEventListener('pointerup',()=>{previous=null;remember();});
  canvas.addEventListener('pointercancel',()=>{previous=null;});
  canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.6,Math.min(2.5,zoom*Math.exp(-e.deltaY*.001)));draw();},{passive:false});
  root.querySelectorAll('[data-orbit]').forEach(button=>button.addEventListener('click',()=>{yaw=-1.9;pitch=button.dataset.orbit==='top'?1.5:.5;zoom=1;draw();remember();}));
}
function view3d(canvas,points,caseData,opacity=1){
  const {c,w,h}=context(canvas,Math.min(380,Math.max(290,canvas.parentElement.clientWidth*.52)));
  const col=palette(),center=caseData.center;
  const last=caseData.frames.at(-1).points||caseData.frames.at(-1).surface;
  const radius=Math.max(60,...last.map(p=>Math.hypot(p[0]-center[0],p[1]-center[1],p[2]-center[2])));
  const scale=Math.min(w,h)*.39/radius*zoom;
  function project(p){const dx=p[0]-center[0],dy=p[1]-center[1],dz=p[2]-center[2];
    const x=Math.cos(yaw)*dx-Math.sin(yaw)*dy,y=Math.sin(yaw)*dx+Math.cos(yaw)*dy;
    return [w/2+x*scale,h*.53-(Math.cos(pitch)*dz-Math.sin(pitch)*y)*scale,Math.sin(pitch)*dz+Math.cos(pitch)*y];}
  c.lineWidth=1;c.strokeStyle=col.grid;
  const bottom=center[2]-radius*.65;
  for(let v=-radius;v<=radius;v+=20){
    for(const pair of [[[center[0]+v,center[1]-radius,bottom],[center[0]+v,center[1]+radius,bottom]],[[center[0]-radius,center[1]+v,bottom],[center[0]+radius,center[1]+v,bottom]]]){
      const a=project(pair[0]),b=project(pair[1]);c.beginPath();c.moveTo(a[0],a[1]);c.lineTo(b[0],b[1]);c.stroke();}}
  const projected=points.map(p=>({p,v:project(p)})).sort((a,b)=>a.v[2]-b.v[2]);
  c.globalAlpha=opacity;
  for(const {p,v} of projected){c.fillStyle=caseData.allowed.includes(p[3])?col.s1:col.s2;
    const r=Math.max(1.4,Math.min(3,1.1*scale));c.beginPath();c.arc(v[0],v[1],r,0,Math.PI*2);c.fill();}
  c.globalAlpha=1;c.fillStyle=col.muted;c.fillText('Display grid spacing 20 mm',8,h-12);
  return {c,w,h,project,col,scale};
}
new ResizeObserver(()=>draw()).observe(root);
new MutationObserver(()=>draw()).observe(document.documentElement,{attributes:true,attributeFilter:['class','style','data-theme']});
