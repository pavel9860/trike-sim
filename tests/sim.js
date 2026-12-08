// Whole-flight regression tests (autopilot + random fuzz). Run: node tests/sim.js
const assert=require('assert'),path=require('path');const {fly}=require('./fuzz.js');const C=require(path.join(__dirname,'../trike/app/src/main/assets/core.js'));
let pass=0,fail=0;const t=(n,f)=>{try{f();pass++;console.log('  ok   '+n);}catch(e){fail++;console.log('  FAIL '+n+'\n       '+e.message);}};
console.log('flights');
for(const type of[912,582])for(const U10 of[0,4.5,8])t(type+' autopilot U10='+U10+': takeoff, climb, circuit, safe landing, no NaN, no touchdown chatter',()=>{
  for(const seed of[1,2,3]){const r=fly({type,U10,seed});assert.equal(r.bad.length,0,'NaN '+r.bad);assert(r.liftT!=null&&r.liftT<20,'liftoff '+r.liftT);
    assert(r.maxAlt>200,'alt '+r.maxAlt);assert(!r.ev.some(e=>/CRASH|SPLASH/.test(e)),'seed '+seed+' '+r.ev.join('|'));
    assert(r.ev.filter(e=>e==='liftoff').length<=3,'bounce chatter '+r.ev.length);assert(r.maxV*3.6<140,'overspeed '+r.maxV*3.6);assert(r.maxVS<24&&r.minVS>-13,'vs '+r.minVS+'..'+r.maxVS);}});
t('random control fuzz (both engines, gusty): always finite, bounded speed/altitude',()=>{for(const type of[912,582])for(let seed=1;seed<=6;seed++){const r=fly({type,seed,U10:6,rand:true,T:200,gh:(x,z)=>C.H(x,z)});assert.equal(r.bad.length,0,type+' seed '+seed+' NaN '+r.bad);assert(r.s.V<80,'V '+r.s.V);assert(r.s.y<4000&&r.s.y>-50,'y '+r.s.y);}});
t('mass flight on real terrain never produces NaN or sub-sea positions while flying',()=>{const r=fly({seed:9,U10:5,gh:(x,z)=>C.H(x,z),T:120});assert.equal(r.bad.length,0);});
console.log('numbers');
t('max lift-to-drag 8-10 at 75-90 km/h (trike literature)',()=>{let b=0,bv=0;for(let V=18;V<45;V+=.5){const cl=C.W/(.5*C.RHO*V*V*C.S),ld=cl/C.CD(cl,0);if(ld>b){b=ld;bv=V;}}assert(b>8&&b<10.5,b);assert(bv*3.6>72&&bv*3.6<92,bv*3.6);});
t('HUD speed on the ground at rest is ~0 without wind',()=>{const env={gh:()=>4.5,eng:C.newEngine(912,false)},s=C.newState(env);for(let i=0;i<100;i++)C.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:0,flaps:0},env,.01);assert(s.V<.01&&s.Va<.01&&s.gs<.01);});
t('brake + idle stops a rolling trike within 60 m from 12 m/s',()=>{const env={gh:()=>4.5,eng:C.newEngine(912)},s=C.newState(env);s.V=12;let d=0;for(let i=0;i<2000&&s.V>.05;i++){C.stepFlight(s,{roll:0,pitch:0,yaw:0},{throttle:0,flaps:0,brake:true},env,.01);d+=s.V*.01;}assert(s.V<.1&&d<60,d);});
console.log('\n'+pass+' passed, '+fail+' failed');process.exit(fail?1:0);
