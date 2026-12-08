/* layer: engine */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {clamp}=req('util');
/* ===================== engines (Rotax 912 / 582) ===================== */
/* idle 912: 1400 rpm min (SL-912-016, setting 1400-1800); ignition check at 4000 rpm: drop <=500, A/B difference <=150 (OM 912).
   582 numbers from the OM-582 (idle ~1900-2000, 2-stroke "four-stroking" at idle). Drops chosen ~110/150 rpm at 4000. */
const ENG={912:{idle:1400,full:5500,max:5800,gear:2.43,gears:[2.27,2.43],cyl:4,dropA:110,dropB:150,stat:.88,redline:5800},
           582:{idle:1330,full:6300,max:6800,gear:2.58,gears:[2.24,2.58,2.62],cyl:2,dropA:120,dropB:160,stat:.88,redline:6800}};
function newEngine(type,run){return{type,state:run===false?'off':'run',rpm:run===false?0:ENG[type].idle,ignA:true,ignB:true,t:0,crankT:0,fireAt:1.2,hunt:0,huntT:3,stumble:0,stumbleT:1,rough:0,ph:[Math.random()*6,Math.random()*6,Math.random()*6],gear:ENG[type].gear,propAng:0,aEng:0,aEng1:0,aBlade:0,aRoad:0};}
function stepEngine(e,dt,thr,V,starter,rng){rng=rng||Math.random;const p=ENG[e.type];e.t+=dt;const ign=e.ignA||e.ignB;
  if(e.state==='run'&&!ign)e.state='off';
  if(e.state==='off'){e.rpm=Math.max(0,e.rpm-(e.rpm*1.6+120)*dt);e.rough=0;if(starter&&ign&&V<3&&e.rpm<400){e.state='crank';e.crankT=0;e.fireAt=.9+rng()*1.3;}return e;}
  if(e.state==='crank'){e.crankT+=dt;if(!starter){e.state='off';return e;}e.rpm+=(250+rng()*30-e.rpm)*Math.min(1,dt*5);e.rough=1;
    if(e.crankT>e.fireAt&&ign){e.state='run';e.rpm=Math.max(e.rpm,500);}return e;}
  // run: idle that wanders (non-monotonic), occasional hunting; 582 four-strokes at idle
  const t=e.t,ph=e.ph;let wander=30*Math.sin(.7*t+ph[0])+21*Math.sin(1.9*t+ph[1])+11*Math.sin(4.3*t+ph[2]);
  e.huntT-=dt;if(e.huntT<=0){e.hunt=(rng()-.5)*130;e.huntT=2+rng()*5;}e.hunt*=Math.exp(-dt*1.1);wander+=e.hunt;
  let idle=p.idle,stumbleDip=0;
  if(e.type===582&&thr<.15){e.stumbleT-=dt;if(e.stumbleT<=0){e.stumble=.18;e.stumbleT=.5+rng()*1.4;e.dip=90+rng()*100;}if(e.stumble>0){e.stumble-=dt;stumbleDip=(e.dip||120)*Math.sin(Math.PI*clamp(1-e.stumble/.18,0,1));}wander*=1.8;}
  const fullHere=p.full*(p.stat+(1-p.stat)*Math.min(V/25,1));
  let target=idle+wander*(1-thr)+(fullHere-idle)*Math.pow(thr,.9)-stumbleDip;
  const single=!(e.ignA&&e.ignB);e.rough=single?.4:0;
  if(single){const drop=e.ignA?p.dropB:p.dropA;           // switch A off -> circuit B runs: its own drop value
    target-=drop*clamp((target-1400)/(4000-1400),0,1.25)+(target<2500?30:0);}
  const k=target>e.rpm?(thr>.05?2.6:3):1.6;e.rpm+=(target-e.rpm)*Math.min(1,dt*k);
  e.rough=Math.max(e.rough,e.type===582&&thr<.15?.6:(thr<.15?.25:0));
  return e;}
/* thrust factor from rpm (prop load): 0 at ~idle, 1 at static full rpm */
function thrustFactor(e,V){const p=ENG[e.type],lo=p.idle*.85,hi=p.full*p.stat;return Math.pow(clamp((e.rpm-lo)/(hi-lo),0,1.3),1.3);}
/* ---- prop reduction + vibration ----
   prop rpm = crank rpm / gearbox ratio (912: 2.27 or 2.43; 582 box B/C: 2.58/2.62, 2.24 alt). 3-blade prop.
   912 (4-cyl 4-stroke, boxer): dominant 2nd order = 2 firings/rev -> f = rpm/30 Hz; 1st-order rocking small; SL-912-010 resonance 3600-4800 rpm.
   582 (2-cyl 2-stroke): 2 firings/rev -> rpm/30 Hz plus strong 1st order rpm/60; rougher overall, esp. at idle (four-stroking).
   Prop blade-pass = 3 * propRPM/60 Hz, amplitude grows with load. Ground roll adds speed-dependent road/grass roughness. */
const BLADES=3;
const propRpm=e=>e.rpm/e.gear;
const fEng=e=>e.rpm/30, fEng1=e=>e.rpm/60, fBlade=e=>BLADES*propRpm(e)/60;
function vibration(e,V,ground,thr){const is=e.type===912,r=e.rpm,x=clamp(r/5500,0,1.2);
  if(e.state==='off'&&r<50)return{eng:0,eng1:0,blade:0,road:ground?Math.min(V/12,1)*.35:0,total:ground?Math.min(V/12,1)*.35:0};
  const idleShake=Math.exp(-Math.pow((r-1000)/1100,2))*(is?.5:1.4);              // firing pulses far apart at low rpm
  const reson=is?.35*Math.exp(-Math.pow((r-4200)/450,2)):.25*Math.exp(-Math.pow((r-5200)/600,2));
  let eng=(is?.18:.30)*x*x+idleShake+reson+e.rough*.4;
  const eng1=(is?.05:.22)*x+(is?0:.15*idleShake);
  const load=clamp(thr,0,1)*(1-clamp(V/60,0,.5));
  const blade=.10+.30*x*load+.08*x;
  const road=ground?Math.min(V/14,1)*(.55-.25*clamp((V-22)/10,0,1)):0;      // rolling roughness fades as the wing takes weight
  const fl=1;                                   // airborne: pod hangs on the wing, much smoother
  eng*=fl;const eng1f=eng1*fl,bladef=blade*fl;return{eng,eng1:eng1f,blade:bladef,road,total:eng+eng1f+bladef+road};}
function stepVib(e,dt){e.propAng=(e.propAng+propRpm(e)*6.2831853/60*dt)%(6.2831853);
  e.aEng=(e.aEng+fEng(e)*6.2831853*dt)%(6.2831853);e.aEng1=(e.aEng1+fEng1(e)*6.2831853*dt)%(6.2831853);
  e.aBlade=(e.aBlade+fBlade(e)*6.2831853*dt)%(6.2831853);e.aRoad=(e.aRoad+9*6.2831853*dt)%(6.2831853);return e;}
/* instantaneous displacement signal (unit-ish) used by camera/model/audio */
function vibSignal(e,v,rnd){return v.eng*Math.sin(e.aEng)+v.eng1*Math.sin(e.aEng1+1.3)+v.blade*Math.sin(e.aBlade+.7)+v.road*(Math.sin(e.aRoad)*.6+(rnd||0)*.8);}

const EXP={ENG,newEngine,stepEngine,thrustFactor,BLADES,propRpm,fEng,fEng1,fBlade,vibration,stepVib,vibSignal};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
