const S=3,CX=340,CY=205,G=9.80665,NS='http://www.w3.org/2000/svg';
const $=id=>document.getElementById(id), svg=$('map');
function el(t,a,p){const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);(p||svg).appendChild(e);return e}
const sx=x=>CX+x/S, sy=y=>CY-y/S;
const gLinks=el('g',{}),gPlan=el('g',{}),gStat=el('g',{}),gPk=el('g',{}),gMain=el('g',{});
const BASE={x:-700,y:-450},GND={x:780,y:-465};
const COL={d:'#1D9E75',r:'#7F77DD',g:'#888780'};
const P=()=>({wf:+$('wf').value,w:+$('w').value,v:+$('v').value,h:+$('h').value,werr:+$('werr').value,loss:+$('loss').value/100,spd:+$('spd').value});
el('line',{x1:40,y1:392,x2:40+100/S,y2:392,stroke:'var(--text-secondary)','stroke-width':1.5},gStat);
el('text',{x:40,y:408,class:'ts'},gStat).textContent='100 m';
const wg=el('g',{},gStat),wl=el('text',{x:64,y:48,class:'ts'},gStat);
function windArrow(){const p=P();wg.setAttribute('transform','translate(36,44) rotate('+(p.wf+180)+')');wg.innerHTML='';el('line',{x1:0,y1:16,x2:0,y2:-16,stroke:'#378ADD','stroke-width':2.5,'marker-end':'url(#arrow)'},wg);wl.textContent='Vent '+p.w+' m/s, vient du '+p.wf+'°'}
['wf','w','v','h','werr','loss','spd'].forEach(id=>{const u={wf:'°',w:' m/s',v:' m/s',h:' m',werr:' m/s',loss:' %',spd:'×'}[id];const f=()=>{$('o-'+id).textContent=$(id).value+u;if(id==='wf'||id==='w')windArrow()};$(id).addEventListener('input',f);f()});
el('circle',{cx:sx(BASE.x),cy:sy(BASE.y),r:12,fill:'none',stroke:'var(--border-strong)','stroke-dasharray':'3 3'},gStat);
el('text',{x:sx(BASE.x)-14,y:sy(BASE.y)+26,class:'ts'},gStat).textContent='Base drone 2';
const gx=sx(GND.x),gy=sy(GND.y);
el('rect',{x:gx-9,y:gy-6,width:18,height:12,rx:2,fill:'var(--surface-2)',stroke:'#888780','stroke-width':1.5},gStat);
el('line',{x1:gx,y1:gy-6,x2:gx,y2:gy-18,stroke:'#888780','stroke-width':1.5},gStat);
el('text',{x:gx-36,y:gy+24,class:'ts'},gStat).textContent='Station sol';
const fire=el('g',{opacity:0},gStat);
el('circle',{cx:CX,cy:CY,r:7,fill:'none',stroke:'#D85A30','stroke-dasharray':'2 2'},fire);
el('polygon',{points:(CX-4)+','+(CY+3)+' '+CX+','+(CY-7)+' '+(CX+4)+','+(CY+3),fill:'#D85A30'},fire);
el('polygon',{points:(CX-2)+','+(CY+3)+' '+CX+','+(CY-3)+' '+(CX+2)+','+(CY+3),fill:'#EF9F27'},fire);
const dr1=el('g',{},gMain),dr2=el('g',{},gMain);
el('polygon',{points:'0,-8 6,7 0,3 -6,7',fill:COL.d,stroke:'var(--text-primary)','stroke-width':0.5},dr1);
el('polygon',{points:'0,-8 6,7 0,3 -6,7',fill:COL.r,stroke:'var(--text-primary)','stroke-width':0.5},dr2);
const t1=el('text',{class:'ts'},gMain),t2=el('text',{class:'ts'},gMain);
t1.textContent='Drone 1';t2.textContent='Drone 2';
const wat=el('circle',{r:3,fill:'#378ADD',opacity:0},gMain);
const wtrail=el('line',{stroke:'#378ADD','stroke-width':1.5,opacity:0},gMain);
const linkEls={};
[['d','r'],['d','g'],['r','g']].forEach(k=>{linkEls[k.join('')]=el('line',{stroke:'var(--border-strong)','stroke-width':0.5,'stroke-dasharray':'3 4'},gLinks)});
let R=null;
const rad=d=>d*Math.PI/180;
function pos(n){return n==='d'?R.d1:n==='r'?R.d2:GND}
function lg(txt,c){R.log.push({t:R.T,txt,c:c||'inf'});if(R.log.length>40)R.log.shift();$('log').innerHTML=R.log.slice(-9).map(l=>'<div class="'+l.c+'">t = '+l.t.toFixed(1)+' s · '+l.txt+'</div>').join('')}
function at(delay,fn){R.ev.push({t:R.T+delay,fn})}
function fmt(m){const lat=48.816+m.y/111195;return{lat,lon:2.12+m.x/(111195*Math.cos(rad(lat)))}}
function reset(){
 gPlan.innerHTML='';gPk.innerHTML='';
 R={T:0,run:false,cut:0,ev:[],pk:[],fx:[],log:[],ang:0,d1:{x:130,y:0,h:0},d2:{x:BASE.x,y:BASE.y,h:rad(40)},
  det:{stage:'idle',acked:0,tries:0,next:0,nonce:0,txt:'En patrouille.'},drp:{mask:0,nonce:0,consumed:0,txt:'En attente à la base.'},gnd:{mask:0,shown:false,txt:'En écoute, lecture seule.'},
  plan:null,mis:null,water:null,landed:false,p:P()};
 fire.setAttribute('opacity',0);wat.setAttribute('opacity',0);wtrail.setAttribute('opacity',0);
 ['m-vg','m-fall','m-lead','m-err'].forEach(i=>$(i).textContent='–');$('c1b').textContent='';$('c3b').textContent='';
 $('log').innerHTML='<div class="inf">Prêt. Règle le vent et les pertes radio, puis lance la mission.</div>';
}
function startRun(){
 reset();R.run=true;
 lg('Drone 1 en patrouille, caméra et IA locale actives.');
 at(3,()=>{fire.setAttribute('opacity',1);R.det.txt='Feu détecté (confiance 91 %).';lg('Jetson : feu détecté, position transmise au calcul.','warn')});
 at(4.5,computePlan);
}
function computePlan(){
 const p=R.p,Vg=p.v-p.w;
 if(Vg<5){R.det.txt='Calcul impossible : vent de face trop fort.';lg('Jetson : vitesse sol trop faible, plan refusé.','bad');return}
 const fall=Math.sqrt(2*p.h/G),lead=fall*Vg,u={x:Math.sin(rad(p.wf)),y:Math.cos(rad(p.wf))};
 const pt=d=>({x:u.x*d,y:u.y*d});
 const app=pt(-lead-400),rel=pt(-lead),ext=pt(400),imp={x:0,y:0};
 R.plan={app,rel,ext,imp,u,Vg,fall,lead};
 $('m-vg').textContent=Vg.toFixed(1)+' m/s';$('m-fall').textContent=fall.toFixed(2)+' s';$('m-lead').textContent=lead.toFixed(0)+' m';
 const items=[[0,app,p.h],[1,rel,p.h],[0,ext,p.h],[2,imp,0]];
 R.line='PLAN,4,'+items.map(i=>{const f=fmt(i[1]);return i[0]+','+f.lat.toFixed(7)+','+f.lon.toFixed(7)+','+i[2].toFixed(1)}).join(',');
 $('c1b').textContent=R.line;
 el('polyline',{points:[app,rel,ext].map(q=>sx(q.x)+','+sy(q.y)).join(' '),fill:'none',stroke:'#7F77DD','stroke-width':1.5,'stroke-dasharray':'5 4'},gPlan);
 [[app,'entrée'],[ext,'sortie']].forEach(a=>{el('rect',{x:sx(a[0].x)-4,y:sy(a[0].y)-4,width:8,height:8,fill:'#7F77DD'},gPlan);el('text',{x:sx(a[0].x)+8,y:sy(a[0].y)-6,class:'ts'},gPlan).textContent=a[1]});
 el('circle',{cx:sx(rel.x),cy:sy(rel.y),r:5,fill:'#378ADD'},gPlan);
 el('text',{x:sx(rel.x)+8,y:sy(rel.y)+16,class:'ts'},gPlan).textContent='largage';
 const cx=sx(0),cy=sy(0);
 el('line',{x1:cx-9,y1:cy,x2:cx+9,y2:cy,stroke:'#D85A30','stroke-width':1.5},gPlan);el('line',{x1:cx,y1:cy-9,x2:cx,y2:cy+9,stroke:'#D85A30','stroke-width':1.5},gPlan);
 lg('Jetson : plan calculé (vent '+p.w+' m/s, avance de '+lead.toFixed(0)+' m), envoyé à l\'ESP32 par la liaison série.','ok');
 R.det.stage='frags';R.det.tries=0;R.det.next=R.T;R.det.txt='Envoi du plan au drone 2…';
}
function pkt(from,to,type,fn,opt){
 const o=opt||{};const lost=R.T<R.cut||Math.random()<R.p.loss;
 const c={plan:'#EF9F27',ack:'#1D9E75',auth:'#7F77DD'}[type];
 const e=el('circle',{r:o.small?2.5:4,fill:c},gPk);
 R.pk.push({from,to,t0:R.T,dur:0.35,lost,fn,e,quiet:o.quiet,label:o.label});
}
function sendFrags(){
 const d=R.det;d.tries++;d.next=R.T+1.5;
 lg('Drone 1 envoie le plan (essai '+d.tries+'/8).','inf');
 for(let i=0;i<2;i++){if(d.acked&(1<<i))continue;
  pkt('d','r','plan',()=>onFrag(i),{label:'fragment '+(i+1)+'/2'});
  pkt('d','g','plan',()=>{R.gnd.mask|=1<<i;gndCheck()},{quiet:true,small:true})}
}
function onFrag(i){
 const r=R.drp;r.mask|=1<<i;
 if(r.mask===3&&!r.nonce&&!r.consumed){r.nonce=1+Math.floor(Math.random()*9e6);r.txt='Plan complet reçu, attend la confirmation du drone 1.';lg('Drone 2 : plan complet reçu, nonce de contrôle généré.','warn')}
 const m=r.mask,n=m===3?r.nonce:0;
 pkt('r','d','ack',()=>{const d=R.det;d.acked|=m;if(n)d.nonce=n;
  if(d.stage==='frags'&&d.acked===3&&d.nonce){lg('Drone 1 : plan livré, envoi de l\'autorisation signée.','ok');d.stage='auth';d.tries=0;d.txt='Envoi de l\'autorisation signée…';sendAuth()}},{label:'accusé'});
}
function sendAuth(){
 const d=R.det;d.tries++;d.next=R.T+1.5;
 pkt('d','r','auth',()=>onAuth(d.nonce),{label:'autorisation'});
}
function onAuth(nonce){
 const r=R.drp;
 if(r.consumed&&nonce===r.consumed){pkt('r','d','ack',()=>{});return}
 if(!r.nonce||nonce!==r.nonce)return;
 r.consumed=r.nonce;r.nonce=0;r.txt='Autorisation valide : mission en cours.';lg('Drone 2 : autorisation valide, mission lancée.','ok');
 pkt('r','d','ack',()=>{R.det.stage='done';R.det.txt='Mission lancée (autorisation acceptée).';lg('Drone 1 : accusé reçu, l\'ESP32 répond OK au Jetson.','ok')},{label:'accusé'});
 pkt('r','g','ack',()=>{R.gnd.txt='Plan en vol, largueur autorisé par le drone 1.';lg('Station sol : entend l\'accusé, affiche « largueur autorisé ».','inf')},{quiet:true,small:true});
 R.mis={leg:0,wp:[R.plan.app,R.plan.rel,R.plan.ext]};
}
function gndCheck(){
 const g=R.gnd;if(g.mask===3&&!g.shown){g.shown=true;g.txt='Plan reçu en écoute, affiché en lecture seule.';
  const p=R.p,pl=R.plan,L=(n,k,q,a)=>{const c=fmt(q);return n+' '+k+'  '+c.lat.toFixed(5)+' '+c.lon.toFixed(5)+' '+a+' m'};
  $('c3b').textContent=[L('0','WAYPOINT',pl.app,p.h),L('1','WAYPOINT',pl.rel,p.h),'2 SERVO     voie 7, 2000 µs',L('3','WAYPOINT',pl.ext,p.h),L('4','ROI impact',pl.imp,0)].join('\n');
  lg('Station sol : plan intercepté en écoute, affiché dans Mission Planner.','inf')}
}
$('go').onclick=startRun;
$('cut').onclick=()=>{if(!R.run)return;R.cut=R.T+6;lg('Coupure radio de 6 s (relief, antenne masquée) : les paquets sont perdus.','warn')};
function step(dt0){
 const sdt=dt0*P().spd;R.T+=sdt;
 R.ang+=15/130*sdt;R.d1={x:130*Math.cos(R.ang),y:130*Math.sin(R.ang),h:-R.ang};
 for(let i=R.ev.length-1;i>=0;i--)if(R.ev[i].t<=R.T){const e=R.ev.splice(i,1)[0];e.fn()}
 const d=R.det;
 if((d.stage==='frags'||d.stage==='auth')&&R.T>=d.next){
  if(d.tries>=8){lg('Drone 1 : pas de réponse après 8 essais, l\'ESP32 répond FAIL au Jetson.','bad');d.txt='Échec après 8 essais.';d.stage='fail'}
  else if(d.stage==='frags')sendFrags();else sendAuth()}
 for(let i=R.pk.length-1;i>=0;i--){const k=R.pk[i],pr=(R.T-k.t0)/k.dur,a=pos(k.from),b=pos(k.to);
  if(k.lost&&pr>0.55){k.e.remove();R.pk.splice(i,1);const x=el('text',{x:sx(a.x+(b.x-a.x)*0.55)-4,y:sy(a.y+(b.y-a.y)*0.55)+4,class:'ts',fill:'#E24B4A'},gPk);x.textContent='✕';R.fx.push({e:x,t:R.T+1.2});
   if(!k.quiet&&k.label)lg('✕ paquet perdu : '+k.label+'.','bad');continue}
  if(pr>=1){k.e.remove();R.pk.splice(i,1);k.fn();continue}
  k.e.setAttribute('cx',sx(a.x+(b.x-a.x)*pr));k.e.setAttribute('cy',sy(a.y+(b.y-a.y)*pr))}
 for(let i=R.fx.length-1;i>=0;i--)if(R.fx[i].t<=R.T){R.fx[i].e.remove();R.fx.splice(i,1)}
 const m=R.mis;
 if(m&&m.leg<3){const tg=m.wp[m.leg],dx=tg.x-R.d2.x,dy=tg.y-R.d2.y,dist=Math.hypot(dx,dy),pa=R.p,sp=m.leg===0?pa.v:pa.v-(pa.w+pa.werr),stp=sp*sdt;
  R.d2.h=Math.atan2(dx,dy);
  if(dist<=stp){R.d2.x=tg.x;R.d2.y=tg.y;m.leg++;
   if(m.leg===2){const Va=pa.v-(pa.w+pa.werr);R.water={x0:tg.x,y0:tg.y,vx:R.plan.u.x*Va,vy:R.plan.u.y*Va,t0:R.T};lg('Drone 2 : point de largage atteint, ouverture de la trappe.','ok');R.drp.txt='Largage en cours.'}
   if(m.leg===3){R.drp.txt='Mission terminée, prêt pour un nouveau plan.';lg('Drone 2 : mission terminée, prêt.','inf')}}
  else{R.d2.x+=dx/dist*stp;R.d2.y+=dy/dist*stp}}
 const w=R.water;
 if(w&&!R.landed){const t=R.T-w.t0,tt=Math.min(t,R.plan.fall),pp={x:w.x0+w.vx*tt,y:w.y0+w.vy*tt};
  wat.setAttribute('cx',sx(pp.x));wat.setAttribute('cy',sy(pp.y));wat.setAttribute('opacity',1);
  wtrail.setAttribute('x1',sx(w.x0));wtrail.setAttribute('y1',sy(w.y0));wtrail.setAttribute('x2',sx(pp.x));wtrail.setAttribute('y2',sy(pp.y));wtrail.setAttribute('opacity',0.5);
  if(t>=R.plan.fall){R.landed=true;const err=Math.hypot(pp.x,pp.y);$('m-err').textContent=err.toFixed(1)+' m';
   const sp=el('circle',{cx:sx(pp.x),cy:sy(pp.y),r:8,fill:'none',stroke:'#378ADD','stroke-width':1.5},gPk);R.fx.push({e:sp,t:R.T+3});
   const okk=err<=20;lg('Impact de l\'eau à '+err.toFixed(1)+' m du feu : '+(okk?'dans la zone cible (20 m).':'hors de la zone cible (20 m).'),okk?'ok':'bad')}}
}
function draw(){
 const a=R.d1,b=R.d2;
 dr1.setAttribute('transform','translate('+sx(a.x)+','+sy(a.y)+') rotate('+(a.h*180/Math.PI)+')');
 dr2.setAttribute('transform','translate('+sx(b.x)+','+sy(b.y)+') rotate('+(b.h*180/Math.PI)+')');
 t1.setAttribute('x',sx(a.x)+10);t1.setAttribute('y',sy(a.y)-8);t2.setAttribute('x',sx(b.x)+10);t2.setAttribute('y',sy(b.y)-8);
 [['d','r'],['d','g'],['r','g']].forEach(k=>{const l=linkEls[k.join('')],p=pos(k[0]),q=pos(k[1]);l.setAttribute('x1',sx(p.x));l.setAttribute('y1',sy(p.y));l.setAttribute('x2',sx(q.x));l.setAttribute('y2',sy(q.y))});
 $('c1').textContent=R.det.txt;$('c2').textContent=R.drp.txt;$('c3').textContent=R.gnd.txt;
}
reset();windArrow();
let last=performance.now();
function loop(now){const dt=Math.min(0.05,(now-last)/1000);last=now;step(dt);draw();requestAnimationFrame(loop)}
requestAnimationFrame(loop);
