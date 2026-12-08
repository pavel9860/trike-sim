/* layer: instruments */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {D2R,clamp,mix,sm,wrap,h2,vn,fbm}=req('util');
function newIns(){return{ias:0,altFt:0,vs:0,hdg:0,hv:0,rpm:1400,cht:70,egt:300,oilT:50,oilP:3.5};}
function insStep(ins,dt,s,eng,thr,rng){rng=rng||Math.random;const kn=t=>1-Math.exp(-dt/t);
  const kmh=(s.ground?Math.max(0,s.V):s.Va||s.V)*3.6*Math.sqrt(s.sigma||1),pit=kmh<22?0:kmh*.97-1.5;
  ins.ias+=(Math.max(0,pit)-ins.ias)*kn(.55)+(rng()-.5)*.35*(kmh>25);
  ins.altFt+=(s.y*3.281-18-ins.altFt)*kn(.8);
  ins.vs+=((s.vs||0)-.15-ins.vs)*kn(2.8);
  const hdg=((s.psi/D2R)%360+360)%360;
  const tar=hdg+4*Math.sin(hdg*D2R*2+.6)+2-(s.ground?0:.25*(s.phi/D2R)*Math.cos(hdg*D2R))+(rng()-.5)*.6;
  const w0=2.6,z=.28,acc=w0*w0*wrap((tar-ins.hdg)*D2R)/D2R-2*z*w0*ins.hv;ins.hv+=acc*dt;ins.hdg+=ins.hv*dt;
  ins.rpm+=(eng.rpm-ins.rpm)*kn(.25)+(rng()-.5)*10;
  const is=eng.type===912,load=clamp((eng.rpm-1400)/4200,0,1),air=Math.min(1,(s.Va||0)/30);
  ins.cht+=((is?(60+125*Math.pow(load,1.3)-28*air*load):(48+40*load-8*air))-ins.cht)*kn(is?35:50);
  ins.egt+=((is?(330+520*load):(380+330*load))-ins.egt)*kn(4);
  ins.oilT+=((is?(55+55*load):(40+20*load))-ins.oilT)*kn(60);
  ins.oilP+=((eng.rpm<1200?.8:2+2.2*load)-ins.oilP)*kn(1.5);
  return ins;}
const EXP={newIns,insStep};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
