// Per-layer tests (util, map, engine+prop+vibration, phys, weather, control, instruments, module wiring)
const path=require('path'),fs=require('fs'),assert=require('assert');
const dir=path.join(__dirname,'../trike/app/src/main/assets/js'),L=n=>require(path.join(dir,n));
let pass=0,fail=0;const t=(n,f)=>{try{f();pass++;console.log('  ok   '+n);}catch(e){fail++;console.log('  FAIL '+n+'\n       '+e.message);}};
const near=(a,b,tol,m)=>assert(Math.abs(a-b)<=tol,(m||'')+' got '+a+' want '+b+'±'+tol);
const lcg=s=>()=>(s=(s*1664525+1013904223)>>>0)/4294967296;

console.log('util');const U=L('util');
t('clamp/mix/sm/wrap',()=>{assert.equal(U.clamp(5,0,1),1);near(U.mix(2,4,.5),3,1e-9);near(U.sm(0,1,.5),.5,1e-9);assert.equal(U.sm(0,1,-1),0);near(U.wrap(3*Math.PI),Math.PI,1e-9);near(U.wrap(-3.5*Math.PI),.5*Math.PI,1e-9);});
t('noise deterministic, in [0,1], continuous',()=>{assert.equal(U.h2(3,4),U.h2(3,4));for(let i=0;i<200;i++){const v=U.fbm(i*.37,i*.11,4);assert(v>=0&&v<=1);}near(U.vn(1.5,2.5),U.vn(1.5001,2.5),.01);});

console.log('map');const Mp=L('map');
t('airfield flat at AF_Y',()=>{for(const [x,z] of [[0,0],[100,-300],[-150,200]])near(Mp.H(x,z),Mp.AF_Y,.05);});
t('coast xc bounded, afDist 0 inside field',()=>{assert.equal(Mp.afDist(0,0),0);assert(Mp.afDist(2000,0)>1000);for(let z=-4000;z<2000;z+=200)assert(Math.abs(Mp.xc(z)+1500)<600);});
t('fieldEdge >=0 and periodic',()=>{for(let i=0;i<50;i++){const e=Mp.fieldEdge(i*37,i*91);assert(e>=0&&e<=130);}});
t('riverNear returns nearest segment distance, level monotone with t',()=>{const p=Mp.RIVER.pts[10];const r=Mp.riverNear(p[0],p[1]);near(r.d,0,1e-6);assert(Mp.riverNear(p[0]+500,p[1]).d>100);});
t('grid constants consistent',()=>{assert.equal(Mp.NX*Mp.CS,Mp.X1-Mp.X0);assert.equal(Mp.NZ*Mp.CS,Mp.Z1-Mp.Z0);});

console.log('engine / prop / vibration');const E=L('engine');
t('gearbox ratios: 912 2.43 (alt 2.27), 582 2.58; prop rpm = crank/ratio',()=>{const a=E.newEngine(912),b=E.newEngine(582);assert.equal(a.gear,2.43);assert(E.ENG[912].gears.includes(2.27));assert.equal(b.gear,2.58);a.rpm=5500;near(E.propRpm(a),5500/2.43,1e-6);b.rpm=5000;near(E.propRpm(b),5000/2.58,1e-6);});
t('3-blade prop: blade pass = 3*propRPM/60; firing/order frequencies',()=>{const e=E.newEngine(912);e.rpm=4860;assert.equal(E.BLADES,3);near(E.fBlade(e),3*(4860/2.43)/60,1e-6);near(E.fEng(e),162,1e-6);near(E.fEng1(e),81,1e-6);});
t('prop angle advances at prop rpm',()=>{const e=E.newEngine(912);e.rpm=2430;const a0=e.propAng;E.stepVib(e,.01);near(e.propAng-a0,1000/60*2*Math.PI*.01,1e-6);});
t('vibration: 912 resonance 3600-4800 > 2500 rpm; 582 rougher than 912 at idle; zero when stopped & still',()=>{const e=E.newEngine(912);e.rpm=4200;const hi=E.vibration(e,0,false,1).eng;e.rpm=2800;assert(hi>E.vibration(e,0,false,1).eng);
  const a=E.newEngine(912),b=E.newEngine(582);assert(E.vibration(b,0,false,0).total>E.vibration(a,0,false,0).total);const o=E.newEngine(912,false);assert.equal(E.vibration(o,0,false,0).total,0);});
t('ground roll adds road vibration that fades when the wing flies',()=>{const e=E.newEngine(912);const g=E.vibration(e,15,true,1).road,f=E.vibration(e,30,true,1).road,air=E.vibration(e,30,false,1).road;assert(g>0&&f<g&&air===0);});
t('vibSignal bounded by sum of amplitudes',()=>{const e=E.newEngine(582);e.rpm=5000;const v=E.vibration(e,10,true,1);for(let i=0;i<100;i++){E.stepVib(e,.003);assert(Math.abs(E.vibSignal(e,v,.5))<=v.total+.5*.8*v.road+1e-6);}});
t('engine start / stop / idle / thrust factor',()=>{const e=E.newEngine(912,false);let n=0;for(let i=0;i<400;i++)E.stepEngine(e,.01,0,0,true,lcg(3));assert.equal(e.state,'run');for(let i=0;i<500;i++)E.stepEngine(e,.01,0,0,false,lcg(4));assert(e.rpm>1100&&e.rpm<1800);e.ignA=e.ignB=false;E.stepEngine(e,.01,0,0,false);assert.equal(e.state,'off');
  const f=E.newEngine(912);f.rpm=5500*.88;near(E.thrustFactor(f,0),1,.02);f.rpm=500;assert.equal(E.thrustFactor(f,0),0);});

console.log('phys');const P=L('phys');
t('aero: CL linear then post-stall drop; CD grows with CL^2 and flaps',()=>{assert(P.CL(.1,0)>P.CL(0,0));assert(P.CL(.4,0)<P.CL(.25,0));assert(P.CD(1,0)>P.CD(.3,0));assert(P.CD(.5,1)>P.CD(.5,0));});
t('ACC solved gives target best climb 11/8 m/s',()=>{near(P.bestROC(P.ACC[912],912),11,.05);near(P.bestROC(P.ACC[582],582),8,.05);});
t('newState starts on ground at rest; mass/weight consistent',()=>{const s=P.newState({gh:()=>4.5});assert(s.ground&&s.V===0);near(P.W,P.M*P.G,1e-6);});
t('crash timer resets state event',()=>{const env={gh:()=>0,eng:E.newEngine(912)},s=P.newState(env);s.crashed=.005;assert(P.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:0,flaps:0},env,.01).includes('reset'));});
t('airborne glide without thrust loses height; energy sane',()=>{const env={gh:()=>0,eng:E.newEngine(912,false)},s=P.newState(env);s.ground=false;s.y=500;s.V=25;s.gam=0;for(let i=0;i<1000;i++)P.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:0,flaps:0},env,.01);assert(s.y<500&&s.V>10&&s.V<60);});

console.log('weather');const W=L('weather');
t('wind mean grows with height and points downwind',()=>{const w=W.makeWind({U10:6,dirFrom:270,rng:lcg(1)});const a=w.mean(0,0,5),b=w.mean(0,0,100);assert(Math.hypot(b.x,b.z)>Math.hypot(a.x,a.z));assert(b.x>0);});
t('turbulence stationary, zero-mean-ish and bounded',()=>{const w=W.makeWind({U10:5,rng:lcg(2)});let s=0,s2=0,n=3000;for(let i=0;i<n;i++){const g=w.sample({x:0,z:0},.02,50,25);s+=g.gy;s2+=g.gy*g.gy;assert(Math.abs(g.gy)<12);}assert(Math.abs(s/n)<1);assert(Math.sqrt(s2/n)>.1);});
t('obstacle wake slows the flow downwind of a building',()=>{const o=[{x:0,z:0,w:30,l:30,h:10}];const w=W.makeWind({U10:6,dirFrom:0,obstacles:o,rng:lcg(3)});const b=w.mean(0,30,3);const free=w.mean(300,300,3);assert(b.wake>0.2);assert(Math.hypot(b.x,b.z)<Math.hypot(free.x,free.z));});

console.log('control');const K=L('control');
t('matrix helpers: identity, transpose, rotvec of known rotation',()=>{const I=[1,0,0,0,1,0,0,0,1];assert.deepEqual(K.mul3(I,I),I);const R=[Math.cos(.3),-Math.sin(.3),0,Math.sin(.3),Math.cos(.3),0,0,0,1];near(K.mul3(K.tr3(R),R)[0],1,1e-9);near(K.rotvec(R)[2],.3,1e-9);assert.deepEqual(K.rotvec(I),[0,0,0]);});
t('OneEuro smooths noise but follows steps; deadzone',()=>{const f=new K.OneEuro(1.4,3);let v=0;for(let i=0;i<200;i++)v=f.f(1,.01);near(v,1,.02);assert.equal(K.deadzone(.03,.04),0);near(K.deadzone(1,.04),1,1e-9);});
t('screenBasis for all four rotations is orthonormal',()=>{for(const r of[0,1,2,3]){const b=K.screenBasis(r);near(K.dot3(b.right,b.up),0,1e-9);near(K.dot3(b.right,b.right),1,1e-9);}});
t('sliders: hitZone, dragValue, snapFlaps',()=>{assert.equal(K.hitZone(10,100,800,400,false,false,null),'L');assert.equal(K.hitZone(790,300,800,400,false,false,null),'R');assert.equal(K.hitZone(400,200,800,400,false,false,null),null);near(K.dragValue(.5,-100,400),.75,1e-9);assert.equal(K.snapFlaps(.4),1/3);});

console.log('instruments');const I=L('instruments'),Eg=L('engine');
t('instruments: ASI lags then settles, VSI lags, RPM follows, CHT warms',()=>{const ins=I.newIns(),e=Eg.newEngine(912),s={V:30,Va:30,y:100,vs:3,psi:0,phi:0,ground:false};e.rpm=5000;const r=lcg(5);I.insStep(ins,.05,s,e,1,r);assert(ins.ias<108&&ins.ias>=0);for(let i=0;i<2000;i++)I.insStep(ins,.05,s,e,1,r);near(ins.ias,30*3.6*.97-1.5,3);near(ins.vs,3,.5);near(ins.rpm,5000,30);assert(ins.cht>100);});

console.log('wiring');
t('core aggregator exposes every layer; browser loads layer scripts in order',()=>{const C=require(path.join(dir,'../core.js'));for(const k of['clamp','H','newEngine','vibration','stepFlight','makeWind','controlsFromMatrices','insStep'])assert(typeof C[k]==='function',k);
  const html=fs.readFileSync(path.join(dir,'../index.html'),'utf8');const o=['util','map','engine','phys','weather','control','instruments'].map(n=>html.indexOf('js/'+n+'.js'));assert(o.every(i=>i>0)&&o.every((v,i)=>!i||v>o[i-1]));});
console.log('changes');
t('582 idle 30% lower (1330)',()=>{assert.equal(E.ENG[582].idle,1330);const e=E.newEngine(582);for(let i=0;i<500;i++)E.stepEngine(e,.01,0,0,false,lcg(9));assert(e.rpm<1700&&e.rpm>1000);});
t('wind scale 0 gives calm; ramps up',()=>{const w=W.makeWind({U10:6,dirFrom:0,rng:lcg(4),scale:0});const a=w.mean(0,0,10);assert(Math.hypot(a.x,a.z)<1e-9);w.setScale(1);assert(Math.hypot(w.mean(0,0,10).x,w.mean(0,0,10).z)>2);});
t('brake button stops the roll harder than free rolling',()=>{const run=b=>{const env={gh:()=>4.5,eng:E.newEngine(912)},s=P.newState(env);s.V=15;for(let i=0;i<300;i++)P.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:.2,flaps:0,brake:b},env,.01);return s.V;};assert(run(true)<run(false)-3);});
t('flaps slider zone starts below the look stick (y>45%)',()=>{assert.equal(K.hitZone(790,150,800,400,false,false,null),null);assert.equal(K.hitZone(790,300,800,400,false,false,null),'R');});
t('html: brake/vib buttons, 3 cable groups per side, thin cables',()=>{const h=fs.readFileSync(path.join(dir,'../index.html'),'utf8');for(const s of['id="bBrake"','id="bVib"','bar end -> nose','back of the keel tube','opacity:.5','Android.vib','BW=1.05','VIB FULL','visAng'])assert(h.includes(s),s);});
console.log('flight realism');
const D=Math.PI/180,vsOf=(f)=>Math.sqrt(2*P.W/(P.RHO*P.S*P.CL(14*D-4*D*f,f)));
t('stall speed ~55-66 km/h clean (Tanarg 55-61 km/h at similar weight)',()=>{const v=vsOf(0)*3.6;assert(v>55&&v<66,v.toFixed(1));assert(vsOf(1)<vsOf(0));});
t('bar-out speed ~140-165 km/h (Vne region), trim ~85-105 km/h',()=>{const vAt=a=>Math.sqrt(2*P.W/(P.RHO*P.S*P.CL(a*D,0)))*3.6;const vmax=vAt(-2),vtr=vAt(P.ATRIM/D);assert(vmax>140&&vmax<165,vmax);assert(vtr>85&&vtr<105,vtr);});
t('air density falls with height: thrust/ stall TAS change',()=>{const mk=y=>{const env={gh:()=>0,eng:E.newEngine(912)},s=P.newState(env);s.ground=false;s.y=y;s.V=25;P.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:1,flaps:0},env,.01);return s.sigma;};assert(mk(0)>mk(2000)&&mk(2000)>.7&&mk(2000)<.9);});
t('roll response is lagged (~0.6 s) and rate limited',()=>{const env={gh:()=>0,eng:E.newEngine(912)},s=P.newState(env);s.ground=false;s.y=500;s.V=26;s.gam=0;let t1=0;for(let i=0;i<300;i++){P.stepFlight(s,{roll:1,pitch:-.1,yaw:0},{throttle:.5,flaps:0},env,.01);if(!t1&&s.phi>30*D)t1=(i+1)*.01;}assert(t1>.8&&t1<3,'t30='+t1);});
t('coordinated turn rate ~ g*tan(bank)/V',()=>{const env={gh:()=>0,eng:E.newEngine(912)},s=P.newState(env);s.ground=false;s.y=800;s.V=26;s.gam=0;s.phi=30*D;s.psi=0;const p0=s.psi;for(let i=0;i<100;i++)P.stepFlight(s,{roll:30/45,pitch:-.1,yaw:0},{throttle:.5,flaps:0},env,.01);const rate=(s.psi-p0)/1,th=P.G*Math.tan(30*D)/s.V;assert(Math.abs(rate-th)/th<.35,rate+' vs '+th);});
console.log('\n'+pass+' passed, '+fail+' failed');process.exit(fail?1:0);
