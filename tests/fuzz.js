// Autopilot flights + random-input fuzz: finite numbers, plausible ranges, no spurious crashes
const path=require('path');const C=require(path.join(__dirname,'../trike/app/src/main/assets/core.js'));const D=C.D2R;
const lcg=s=>()=>(s=(s*1664525+1013904223)>>>0)/4294967296;
function fly(o){const rng=lcg(o.seed||1),gh=o.gh||(()=>C.AF_Y),wind=C.makeWind({U10:o.U10==null?4.5:o.U10,dirFrom:o.dir==null?340:o.dir,gh,rng,scale:1});
  const eng=C.newEngine(o.type||912),env={gh,wind,eng},s=C.newState(env),inp={roll:0,pitch:0,yaw:0},ctl={throttle:1,flaps:0},log={ev:[],bad:[],maxV:0,minVa:1e9,maxAlt:0,maxVS:0,minVS:0,liftT:null};
  const dt=.01;let t=0,phase='roll';
  for(let i=0;i<(o.T||240)/dt;i++){t+=dt;
    if(o.rand){inp.roll=Math.sin(t*.7+1)*.8*rng();inp.pitch=(rng()-.5)*1.6;inp.yaw=(rng()-.5)*1.6;ctl.throttle=rng();ctl.flaps=Math.round(rng()*3)/3;}
    else{ // simple autopilot: roll, rotate at 22 m/s, climb at 25 m/s to 300 m AGL, level, then descend and land into wind
      const agl=s.y-s.gnd;inp.yaw=0;inp.roll=0;
      if(phase==='roll'){ctl.throttle=1;inp.pitch=-.1;if(!s.ground)phase='climb';}
      else if(phase==='climb'){ctl.throttle=1;inp.pitch=Math.max(-.9,Math.min(.9,-.42+(s.V-25)*.25));if(agl>250)phase='cruise';}
      else if(phase==='cruise'){ctl.throttle=.55;inp.pitch=Math.max(-.9,Math.min(.9,-.2+(s.V-27)*.3));if(t>(o.cruise||60))phase='descend';}
      else if(phase==='descend'){ctl.throttle=.12;ctl.flaps=.33;inp.pitch=Math.max(-.9,Math.min(.9,-.15+(s.V-23)*.3));if(agl<14)phase='flare';}
      else if(phase==='flare'){ctl.throttle=0;const tv=-Math.max(.5,agl*.25);inp.pitch=Math.max(-.5,Math.min(.9,.1+(tv-s.vs)*.35));}
    }
    C.stepEngine(env.eng,dt,ctl.throttle,s.V,false,rng);const ev=C.stepFlight(s,inp,ctl,env,dt);log.ev.push(...ev);
    for(const k of['x','y','z','V','Va','gs','psi','phi','gam','alpha','vs'])if(!isFinite(s[k]))log.bad.push(k+'@'+t.toFixed(1));
    if(log.bad.length)break;
    log.maxV=Math.max(log.maxV,s.V);if(!s.ground)log.minVa=Math.min(log.minVa,s.Va);log.maxAlt=Math.max(log.maxAlt,s.y-s.gnd);log.maxVS=Math.max(log.maxVS,s.vs);log.minVS=Math.min(log.minVS,s.vs);
    if(!s.ground&&log.liftT==null)log.liftT=t;
    if(s.crashed>0&&!o.rand)break;if(phase==='flare'&&s.ground&&s.V<3&&!o.rand)break;}
  log.s=s;log.phase=phase;log.t=t;return log;}
module.exports={fly};
if(require.main===module){for(const type of[912,582])for(const U10 of[0,4.5,8])for(const seed of[1,2,3]){const r=fly({type,U10,seed});console.log(type,U10,seed,'phase',r.phase,'t',r.t.toFixed(0),'maxV',(r.maxV*3.6).toFixed(0),'maxAlt',r.maxAlt.toFixed(0),'vs',r.minVS.toFixed(1),r.maxVS.toFixed(1),'ev',r.ev.slice(0,6).join('|')+(r.ev.length>6?'…'+r.ev.length:''),r.bad.join(','));}}
