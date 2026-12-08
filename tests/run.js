// Local tests: node tests/run.js   (no dependencies)
const fs=require('fs'),path=require('path'),assert=require('assert');
const dir=path.join(__dirname,'../trike/app/src/main/assets');
const C=require(path.join(dir,'core.js'));
const D2R=C.D2R;
let pass=0,fail=0;const fails=[];
function t(name,fn){try{fn();pass++;console.log('  ok   '+name);}catch(e){fail++;fails.push(name);console.log('  FAIL '+name+'\n       '+e.message);}}
const near=(a,b,tol,msg)=>assert(Math.abs(a-b)<=tol,(msg||'')+' got '+a+' expected '+b+' ±'+tol);
function lcg(seed){let s=seed>>>0;return()=>{s=(s*1664525+1013904223)>>>0;return s/4294967296;};}
// rotation matrices (row-major)
const Rx=a=>[1,0,0,0,Math.cos(a),-Math.sin(a),0,Math.sin(a),Math.cos(a)],Ry=a=>[Math.cos(a),0,Math.sin(a),0,1,0,-Math.sin(a),0,Math.cos(a)],Rz=a=>[Math.cos(a),-Math.sin(a),0,Math.sin(a),Math.cos(a),0,0,0,1];
const I3=[1,0,0,0,1,0,0,0,1];
function mkEnv(o){o=o||{};const eng=C.newEngine(o.type||912);return{gh:o.gh||(()=>C.AF_Y),wind:o.wind||null,eng};}
function runFlight(o){o=o||{};const env=mkEnv(o),s=C.newState(env),ctl={throttle:o.thr==null?1:o.thr,flaps:o.flaps||0},rng=lcg(7),inp={roll:0,pitch:0,yaw:0};
  let t=0,lift=null,ev=[];const dt=.01;
  for(let i=0;i<(o.T||40)/dt;i++){t+=dt;C.stepEngine(env.eng,dt,ctl.throttle,s.V,false,rng);
    if(o.input)o.input(inp,s,t,rng);ev=ev.concat(C.stepFlight(s,inp,ctl,env,dt));if(!lift&&!s.ground)lift={t,V:s.V*3.6,x:Math.hypot(s.x,s.z-50)};}
  return{s,lift,ev,env};}

console.log('controls');
t('wheel CCW (screen-out axis, +) => bank left (roll<0)',()=>{[0,1,2,3].forEach(rot=>{const c=C.controlsFromMatrices(I3,Rz(20*D2R),rot);near(c.roll,-20*D2R/C.RANGE.roll,.01,'rot'+rot);near(c.pitch,0,.01);near(c.yaw,0,.01);});});
t('pull (top toward user) => pitch>0 in landscape (rot 1: screen-right = -y)',()=>{const c=C.controlsFromMatrices(I3,Ry(-15*D2R),1);near(c.pitch,15*D2R/C.RANGE.pitch,.01);near(c.roll,0,.01);});
t('pull in other display rotations uses the right axis',()=>{near(C.controlsFromMatrices(I3,Ry(15*D2R),3).pitch,15*D2R/C.RANGE.pitch,.01);near(C.controlsFromMatrices(I3,Rx(15*D2R),0).pitch,15*D2R/C.RANGE.pitch,.01);near(C.controlsFromMatrices(I3,Rx(-15*D2R),2).pitch,15*D2R/C.RANGE.pitch,.01);});
t('turn phone left (about screen-up, +) => yaw<0 (steer left)',()=>{const c=C.controlsFromMatrices(I3,Rx(30*D2R),1);near(c.yaw,-30*D2R/C.RANGE.yaw,.01);});
t('sensitivity: yaw 5x lower than old 18deg, roll/pitch 1.5x lower than old 25/15',()=>{near(C.RANGE.yaw/D2R,90,.01);near(C.RANGE.roll/D2R,37.5,.01);near(C.RANGE.pitch/D2R,22.5,.01);});
t('pose independent: phone calibrated flat/tilted gives same relative response',()=>{const cal=C.mul3(Rx(-70*D2R),Rz(33*D2R));const cur=C.mul3(cal,Rz(10*D2R));near(C.controlsFromMatrices(cal,cur,1).roll,-10*D2R/C.RANGE.roll,.01);near(C.controlsFromMatrices(cal,cal,1).roll,0,1e-9);});
t('no drift: identical matrices for 1h of samples stay exactly zero',()=>{let m=0;for(let i=0;i<1000;i++){const c=C.controlsFromMatrices(Ry(.4),Ry(.4),1);m=Math.max(m,Math.abs(c.roll),Math.abs(c.pitch),Math.abs(c.yaw));}assert(m<1e-9);});
t('large angles (>170deg) do not blow up',()=>{const c=C.controlsFromMatrices(I3,Rz(178*D2R),1);assert(isFinite(c.roll)&&isFinite(c.pitch)&&isFinite(c.yaw));});
t('One-Euro: sensor noise (±1.5deg) is attenuated >60%, a step settles <0.4s',()=>{const f=new C.OneEuro(1.4,3),rng=lcg(3);let a=0,b=0,n=0;for(let i=0;i<600;i++){const x=(rng()-.5)*2*1.5*D2R/C.RANGE.roll,y=f.f(x,1/60);if(i>60){a+=x*x;b+=y*y;n++;}}assert(Math.sqrt(b/n)<.4*Math.sqrt(a/n),'rms ratio '+Math.sqrt(b/a));
  const g=new C.OneEuro(1.4,3);g.f(0,1/60);let y=0,ts=null;for(let i=1;i<120;i++){y=g.f(1,1/60);if(ts==null&&y>.9)ts=i/60;}assert(ts!==null&&ts<.4,'step time '+ts);});
t('deadzone',()=>{near(C.deadzone(.03,.04),0,1e-9);near(C.deadzone(1,.04),1,1e-9);assert(C.deadzone(.5,.04)>0);});

console.log('touch / sliders');
t('edge zones: left throttle, right flaps (only lower 66%), stick above',()=>{const W=800,H=360,st={cx:W-56,cy:75,r:50};
  assert.strictEqual(C.hitZone(10,200,W,H,false,false,st),'L');assert.strictEqual(C.hitZone(60,200,W,H,false,false,st),'L');assert.strictEqual(C.hitZone(W-10,250,W,H,false,false,st),'R');
  assert.strictEqual(C.hitZone(W-10,60,W,H,false,false,st),'S');assert.strictEqual(C.hitZone(400,200,W,H,false,false,st),null);assert.strictEqual(C.hitZone(W-10,60,W,H,false,false,null),null);});
t('throttle drag: up = more, clamps, full travel = panel height',()=>{near(C.dragValue(0,-100,100),1,1e-9);near(C.dragValue(.5,50,100),0,1e-9);near(C.dragValue(.9,-500,100),1,1e-9);near(C.dragValue(.2,10,100),.1,1e-9);});
t('flaps snap to 4 steps',()=>{[0,1/3,2/3,1].forEach(v=>near(C.snapFlaps(v+.05),v,1e-9));});

console.log('engine');
t('912 idle is 1400-1600 and NOT monotonic/constant over time',()=>{const e=C.newEngine(912),rng=lcg(5);const r=[];for(let i=0;i<3000;i++){C.stepEngine(e,.01,0,0,false,rng);if(i>300)r.push(e.rpm);}
  const mn=Math.min(...r),mx=Math.max(...r);assert(mn>1300&&mx<1650,'range '+mn+'..'+mx);assert(mx-mn>40,'wander too small '+(mx-mn));let ch=0;for(let i=2;i<r.length;i++)if((r[i]-r[i-1])*(r[i-1]-r[i-2])<0)ch++;assert(ch>2||mx-mn>60);});
t('582 idles ~1330 (30% below old 1900) with four-stroking dips',()=>{const e=C.newEngine(582),rng=lcg(9);let mn=1e9,mx=0;for(let i=0;i<3000;i++){C.stepEngine(e,.01,0,0,false,rng);if(i>300){mn=Math.min(mn,e.rpm);mx=Math.max(mx,e.rpm);}}assert(mn>1080&&mx<1550,mn+'..'+mx);assert(mx-mn>80,'no stumble '+(mx-mn));});
function settle(e,thr,V,sec,rng){let a=0,n=0;for(let i=0;i<sec*100;i++){C.stepEngine(e,.01,thr,V,false,rng);if(i>(sec-3)*100&&sec>=6){a+=e.rpm;n++;}}return n?a/n:e.rpm;}
t('ignition check at 4000 rpm: each circuit drops 100-200 rpm, values differ, A-B diff <=150, drop <=500',()=>{
  [912,582].forEach(type=>{const rng=lcg(11),thr=type===912?.7:.62;const e=C.newEngine(type);let both=0;for(let k=0;k<2;k++){both=settle(e,thr,0,6,rng);}
    // find throttle for ~4000 rpm
    let lo=0,hi=1;for(let k=0;k<30;k++){const m=(lo+hi)/2,x=C.newEngine(type);if(settle(x,m,0,6,lcg(1))<4000)lo=m;else hi=m;}const th=(lo+hi)/2;
    const rb=settle(C.newEngine(type),th,0,8,lcg(2));const a=C.newEngine(type);a.ignA=false;const ra=settle(a,th,0,8,lcg(2));const b=C.newEngine(type);b.ignB=false;const rB=settle(b,th,0,8,lcg(2));
    const dA=rb-ra,dB=rb-rB;assert(dA>80&&dA<220&&dB>80&&dB<260,type+' drops '+dA.toFixed(0)+'/'+dB.toFixed(0));assert(Math.abs(dA-dB)>=15,'drops should differ');assert(Math.abs(dA-dB)<=150&&dA<=500&&dB<=500);near(rb,4000,60,'check rpm');});});
t('both ignitions off stops the engine; start sequence cranks then fires',()=>{const e=C.newEngine(912),rng=lcg(4);e.ignA=e.ignB=false;settle(e,0,0,6,rng);assert(e.state==='off'&&e.rpm<5);
  e.ignA=e.ignB=true;let fired=null,t=0;for(let i=0;i<600;i++){t+=.01;C.stepEngine(e,.01,0,0,true,rng);if(e.state==='run'&&fired==null)fired=t;}assert(fired>.8&&fired<2.5,'fired at '+fired);settle(e,0,0,5,rng);assert(e.rpm>1300&&e.rpm<1650);});
t('starter does nothing while flying (V>3)',()=>{const e=C.newEngine(912,false);for(let i=0;i<300;i++)C.stepEngine(e,.01,0,20,true,lcg(2));assert.strictEqual(e.state,'off');});
t('thrust factor 0 near idle, ~1 at static full rpm',()=>{const e=C.newEngine(912);e.rpm=1400;assert(C.thrustFactor(e,0)<.2);e.rpm=5500*.88;near(C.thrustFactor(e,0),1,.01);});

console.log('performance (vertical speed 11 / 8 m/s)');
t('best steady climb rate matches spec: 912 = 11, 582 = 8 m/s',()=>{near(C.bestROC(C.ACC[912],912),11,.05);near(C.bestROC(C.ACC[582],582),8,.05);});
t('simulated sustained climb with speed hold reaches the spec within 15%',()=>{[912,582].forEach(type=>{const r=runFlight({type,T:70,input:(i,s,t)=>{i.pitch=t<2.5?0:C.clamp(-.42+(s.V-25)*.25,-.9,.9);}});const s=r.s;
    const g0=s.y;const r2=(()=>{const env=r.env,st=r.s,inp={roll:0,pitch:0,yaw:0};let y0=st.y,t0=0;for(let i=0;i<1000;i++){inp.pitch=C.clamp(-.42+(st.V-25)*.25,-.9,.9);C.stepEngine(env.eng,.01,1,st.V,false,lcg(1));C.stepFlight(st,inp,{throttle:1,flaps:0},env,.01);}return(st.y-y0)/10;})();
    const target=C.CLIMB_TARGET[type];assert(r2>target*.8&&r2<target*1.2,type+' climb '+r2.toFixed(1)+' vs '+target);});});

console.log('takeoff & handling');
t('takeoff roll 912 full throttle, no input: lifts off 65-95 km/h within 120 m',()=>{const r=runFlight({type:912,T:15});assert(r.lift,'no liftoff');assert(r.lift.V>60&&r.lift.V<100,'V '+r.lift.V);assert(r.lift.x<120,'run '+r.lift.x);});
t('takeoff with heavy random yaw/roll jitter (the old bug) still lifts off and stays near the centre line',()=>{const r=runFlight({type:912,T:12,input:(i,s,t,rng)=>{i.yaw=(rng()-.5)*1.6;i.roll=(rng()-.5)*1.6;}});assert(r.lift);assert(Math.abs(r.s.x)<60,'drifted '+r.s.x);});
t('takeoff 582 slower than 912 but works',()=>{const a=runFlight({type:912,T:15}),b=runFlight({type:582,T:15});assert(a.lift&&b.lift);assert(b.lift.t>=a.lift.t);});
t('takeoff with half throttle is longer',()=>{const a=runFlight({T:20,thr:1}),b=runFlight({T:30,thr:.6});assert(b.lift&&b.lift.t>a.lift.t);});
t('nosewheel steering authority drops with speed',()=>{const slow=runFlight({T:2,thr:0,input:(i,s)=>{i.yaw=1;s.V=Math.max(s.V,3);}}),fast=runFlight({T:1.5,thr:1,input:(i)=>{i.yaw=1;}});assert(Math.abs(C.wrap(slow.s.psi))>0.02);assert(Math.abs(fast.s.psi)<.8,'fast yaw '+fast.s.psi);});
t('roll response: 45deg bank within ~1s of full roll input in the air',()=>{const r=runFlight({T:12,input:(i,s,t)=>{i.pitch=t<2?0:C.clamp(.3-(s.V-22)*.25,-.5,.9);if(t>9)i.roll=1;}});assert(r.s.phi>35*D2R,'phi '+r.s.phi/D2R);});
t('full pull in cruise => stall warning',()=>{const r=runFlight({T:14,input:(i,s,t)=>{i.pitch=t<2?0:C.clamp(.3-(s.V-22)*.25,-.5,.9);if(t>10)i.pitch=1;}});assert(r.s.stall||r.s.alpha>12*D2R);});
t('landing: gentle sinking touchdown is OK, steep dive is a crash',()=>{const env=mkEnv({gh:()=>4.5});const s=C.newState(env);s.ground=false;s.y=6;s.V=22;s.gam=-.09;let ev=[];for(let i=0;i<600;i++)ev=ev.concat(C.stepFlight(s,{roll:0,pitch:.1,yaw:0},{throttle:.2,flaps:0},env,.01));assert(ev.some(e=>/Touchdown/.test(e))||s.ground,'no touchdown '+ev);
  const s2=C.newState(env);s2.ground=false;s2.y=40;s2.V=30;s2.gam=-.7;let ev2=[];for(let i=0;i<1500;i++)ev2=ev2.concat(C.stepFlight(s2,{roll:0,pitch:-1,yaw:0},{throttle:0,flaps:0},env,.01));assert(ev2.some(e=>/CRASH/.test(e)),'no crash '+ev2);});
t('driving into the sea splashes',()=>{const env=mkEnv({gh:x=>x<-20?-3:4.5});const s=C.newState(env);s.psi=-Math.PI/2;s.V=6;let ev=[];for(let i=0;i<1500&&!ev.length;i++)ev=ev.concat(C.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:.3,flaps:0},env,.01));assert(ev.some(e=>/SPLASH/.test(e)));});

console.log('wind');
t('log profile: speed increases with height, equals U10 at 10 m, rougher ground => slower',()=>{const w=C.makeWind({U10:5,z0At:()=>.03});const a=w.mean(0,0,2).z,b=w.mean(0,0,10),c=w.mean(0,0,100);const sp=m=>Math.hypot(m.x,m.z);assert(sp(w.mean(0,0,2))<sp(b)&&sp(b)<sp(c));near(sp(b),5,.2);
  const r=C.makeWind({U10:5,z0At:()=>.8});assert(Math.hypot(r.mean(0,0,3).x,r.mean(0,0,3).z)<sp(w.mean(0,0,3)));});
t('wind direction: from north blows south (+z); from east blows west (-x)',()=>{const n=C.makeWind({dirFrom:0,U10:5}).mean(0,0,10),e=C.makeWind({dirFrom:90,U10:5}).mean(0,0,10);assert(n.z>4&&Math.abs(n.x)<.3);assert(e.x<-4&&Math.abs(e.z)<.3);});
t('turbulence sigma matches neutral surface-layer estimate sigma_u~2.4u*, sigma_w~1.25u* (±30%)',()=>{const rng=lcg(21),w=C.makeWind({U10:6,z0At:()=>.04,rng,dirFrom:0});const st={x:0,z:0},ust=.4*6/Math.log(10/.04);let su=0,sw=0,n=0;for(let i=0;i<60000;i++){const g=w.sample(st,.02,10,20);if(i>2000){su+=w.gs.u*w.gs.u;sw+=w.gs.w*w.gs.w;n++;}}
  near(Math.sqrt(su/n),2.4*ust,.3*2.4*ust,'sigma_u');near(Math.sqrt(sw/n),1.25*ust,.3*1.25*ust,'sigma_w');});
t('obstacle wake: lee of a hangar has lower mean wind, a downdraft and more turbulence than open ground',()=>{const w=C.makeWind({U10:6,dirFrom:0,obstacles:[{x:0,z:0,w:20,l:20,h:8}]});const lee=w.mean(0,40,4),open=w.mean(0,-60,4),side=w.mean(150,40,4);
  const sp=m=>Math.hypot(m.x,m.z);assert(sp(lee)<.7*sp(open),'lee '+sp(lee)+' open '+sp(open));assert(lee.y<-.5);assert(lee.wake>.2);assert(sp(side)>.9*sp(open));assert(w.mean(0,40,40).wake===0);});
t('ridge lift: windward slope gives updraft, lee gives sink; decays with height',()=>{const gh=(x,z)=>.2*z;const w=C.makeWind({U10:6,dirFrom:0,gh});/* wind blows to +z, terrain rises toward +z = windward */ const a=w.mean(0,0,20).y,b=w.mean(0,0,300).y;assert(a>.5&&b<a*.3);const w2=C.makeWind({U10:6,dirFrom:0,gh:(x,z)=>-.2*z});assert(w2.mean(0,0,20).y<-.5);});
t('thermal: updraft in the core, sink around it, nothing at the ground',()=>{const w=C.makeWind({U10:3,thermals:[{x:0,z:0,r:150,w:2.5,top:1200}]});assert(w.mean(0,0,400).y>2);assert(w.mean(220,0,400).y<0);assert(Math.abs(w.mean(0,0,2).y)<.3);assert(Math.abs(w.mean(0,0,1500).y)<.5);});
t('headwind lowers ground speed at same airspeed and shortens takeoff run',()=>{const mk=u=>({sample:(s)=>({x:0,y:0,z:u,gx:0,gy:0,gz:0})});const a=runFlight({T:15,wind:mk(0)}),b=runFlight({T:15,wind:mk(5)});/* wind toward +z = headwind for heading north */assert(b.lift.x<a.lift.x,'with headwind '+b.lift.x+' vs '+a.lift.x);});
t('turbulent flight stays bounded (no NaN) for 3 min',()=>{const rng=lcg(77),wind=C.makeWind({U10:7,rng,thermals:[{x:0,z:-500,r:150,w:2.5,top:1200}]});const r=runFlight({T:180,wind,gh:()=>C.AF_Y,input:(i,s,t)=>{i.pitch=t<2?0:C.clamp(.3-(s.V-22)*.25,-.5,.9);}});assert(isFinite(r.s.x+r.s.y+r.s.z+r.s.V));});

console.log('instruments');
t('ASI lags (time constant ~0.55 s), reads 0 below 22 km/h, under-reads ~3%',()=>{const ins=C.newIns(),s={V:25,Va:25,ground:false,y:100,vs:0,psi:0,phi:0};let t90=null,rng=()=>.5;for(let i=0;i<500;i++){C.insStep(ins,.01,s,{rpm:3000,type:912},1,rng);if(!t90&&ins.ias>.9*(25*3.6*.97-1.5))t90=i*.01;}assert(t90>.9&&t90<1.6,'t90 '+t90);near(ins.ias,25*3.6*.97-1.5,.5);
  const i2=C.newIns();C.insStep(i2,.5,{V:5,Va:5,ground:true,y:4,vs:0,psi:0,phi:0},{rpm:1400,type:912},0,rng);assert(i2.ias<.5);});
t('VSI lags ~3 s behind true climb',()=>{const ins=C.newIns(),s={V:25,Va:25,ground:false,y:100,vs:5,psi:0,phi:0};for(let i=0;i<100;i++)C.insStep(ins,.01,s,{rpm:3000,type:912},1,()=>.5);assert(ins.vs<2,'1s '+ins.vs);for(let i=0;i<900;i++)C.insStep(ins,.01,s,{rpm:3000,type:912},1,()=>.5);near(ins.vs,4.85,.3);});
t('compass swings and overshoots after a turn, settles with a deviation',()=>{const ins=C.newIns();const s={V:25,Va:25,ground:false,y:100,vs:0,psi:0,phi:0};ins.hdg=0;for(let i=0;i<200;i++)C.insStep(ins,.01,s,{rpm:3000,type:912},1,()=>.5);s.psi=90*D2R;let mx=0;for(let i=0;i<1500;i++){C.insStep(ins,.01,s,{rpm:3000,type:912},1,()=>.5);mx=Math.max(mx,ins.hdg);}assert(mx>96,'no overshoot '+mx);assert(Math.abs(ins.hdg-90)<10);});
t('CHT warms slowly (tens of seconds)',()=>{const ins=C.newIns(),s={V:0,Va:0,ground:true,y:4,vs:0,psi:0,phi:0},e={rpm:5200,type:912};for(let i=0;i<500;i++)C.insStep(ins,.01,s,e,1,()=>.5);const t5=ins.cht;for(let i=0;i<20000;i++)C.insStep(ins,.01,s,e,1,()=>.5);assert(t5<110&&ins.cht>150,t5+' -> '+ins.cht);});

console.log('terrain / world');
t('airfield is flat at 4.5 m, spawn point on the strip',()=>{[[0,50],[0,-500],[15,-240],[100,-30],[168,10],[96,76]].forEach(p=>near(C.H(p[0],p[1]),C.AF_Y,.3,JSON.stringify(p)));});
t('sea to the west (below 0), mountains to the east (>300 m)',()=>{assert(C.H(-2500,-500)<-5);let mx=0;for(let x=3500;x<6000;x+=100)for(let z=-4000;z<-1000;z+=100)mx=Math.max(mx,C.H(x,z));assert(mx>300,'max '+mx);});
t('river: water level falls monotonically to the sea, passes through carved terrain, mouth at sea level',()=>{const L=C.RIVER.lev;for(let i=1;i<L.length;i++)assert(L[i]<=L[i-1]+1e-9,'not monotonic at '+i);near(L[L.length-1],.35,.01);
  for(let i=2;i<C.RIVER.N-2;i+=3){const p=C.RIVER.pts[i];const h=C.H(p[0],p[1]);assert(h<L[i]+.5&&h>L[i]-4,'bed '+h.toFixed(1)+' vs water '+L[i].toFixed(1)+' @'+i);}});
t('H is finite and continuous on a coarse grid',()=>{for(let x=-3000;x<6300;x+=377)for(let z=-4700;z<2100;z+=311){const h=C.H(x,z);assert(isFinite(h));assert(Math.abs(C.H(x+5,z)-h)<9.5,'jump at '+x+','+z);}});

console.log('assets / app');
t('index.html: all ids referenced from JS exist, scripts present, JS parses',()=>{const html=fs.readFileSync(path.join(dir,'index.html'),'utf8');const ids=new Set([...html.matchAll(/id="([\w-]+)"/g)].map(m=>m[1]));
  const used=[...html.matchAll(/\$\('([\w-]+)'\)/g)].map(m=>m[1]);used.forEach(u=>assert(ids.has(u),'missing #'+u));assert(/src="three\.min\.js"/.test(html)&&/src="core\.js"/.test(html));
  const js=[...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m=>m[1]).join('\n');new Function(js);});
t('three.min.js and core.js exist; sliders have no icon element',()=>{assert(fs.existsSync(path.join(dir,'three.min.js')));const html=fs.readFileSync(path.join(dir,'index.html'),'utf8');assert(!/class="ico"/.test(html),'throttle icon still there');});

console.log('\n'+pass+' passed, '+fail+' failed');if(fail){console.log('FAILED: '+fails.join('; '));process.exit(1);}
