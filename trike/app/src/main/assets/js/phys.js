/* layer: phys (aero, climb tuning, flight step) */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {D2R,clamp,wrap}=req('util');
const {X0,X1,Z0,Z1}=req('map');
const {ENG,thrustFactor}=req('engine');
/* ===================== aerodynamics / flight ===================== */
const M=470,G=9.81,W=M*G,S=16,RHO=1.225,ATRIM=4*D2R,CD0=.05,KI=.0576,VT=68;
const PDAMP=.3;
function CL(a,f){const cl0=.42+.45*f,as=(14-4*f)*D2R,cla=4.5;
  if(a<=as)return Math.max(cl0+cla*a,-0.8);return Math.max(cl0+cla*as-(a-as)*4.0,0.55);}
const CD=(cl,f)=>CD0+.045*f+KI*cl*cl;
/* best steady climb rate for a given static acceleration (m/s^2) */
function bestROC(acc,type){let best=0;const p=ENG[type||912];
  for(let V=14;V<=48;V+=.5){const q=.5*RHO*V*V*S,rpmV=p.full*(p.stat+(1-p.stat)*Math.min(V/25,1)),fac=Math.pow(clamp((rpmV-p.idle*.85)/(p.full*p.stat-p.idle*.85),0,1.3),1.3);
    const Tt=M*acc*fac*Math.max(0,1-V/VT);let lo=0,hi=1.3;
    for(let it=0;it<40;it++){const g=(lo+hi)/2,cl=W*Math.cos(g)/q,f=Tt-q*(CD0+KI*cl*cl)-W*Math.sin(g);if(f>0)lo=g;else hi=g;}
    const cl=W*Math.cos(lo)/q;if(cl>CL(14*D2R,0))continue;best=Math.max(best,V*Math.sin(lo));}
  return best;}
function solveAcc(type,target){let lo=1,hi=30;for(let i=0;i<50;i++){const m=(lo+hi)/2;if(bestROC(m,type)<target)lo=m;else hi=m;}return(lo+hi)/2;}
const CLIMB_TARGET={912:11,582:8};            // vertical speed targets, m/s (user spec)
const ACC={912:solveAcc(912,11),582:solveAcc(582,8)};
/* ===================== flight step ===================== */
function newState(env){const y=env.gh(0,50);return{x:0,y,z:50,psi:0,gam:0,phi:0,alpha:ATRIM,V:0,ground:true,crashed:0,brake:false,stall:false,vs:0,gnd:y,Va:0,gs:0};}
function stepFlight(s,inp,ctl,env,dt){
  const ev=[];if(s.crashed>0){s.crashed-=dt;if(s.crashed<=0)ev.push('reset');return ev;}
  const g0=env.gh(s.x,s.z);s.gnd=g0;const agl=Math.max(0,s.y-g0);
  const wd=env.wind?env.wind.sample(s,dt,agl,s.V):{x:0,y:0,z:0,gx:0,gy:0,gz:0};
  const hx=Math.sin(s.psi),hz=-Math.cos(s.psi),wAlong=wd.x*hx+wd.z*hz,wLat=wd.gx*Math.cos(s.psi)+wd.gz*Math.sin(s.psi);
  const Va=s.ground?Math.max(0,s.V-wAlong):s.V;s.Va=Va;
  const f=ctl.flaps,thr=ctl.throttle,Vq=Math.max(0,s.ground?Va:Va-(wd.gx*hx+wd.gz*hz));
  const Tpre=M*ACC[env.eng.type]*thrustFactor(env.eng,Va)*Math.max(0,1-Va/VT)*Math.pow(Math.exp(-s.y/9300),.9);
  const acmd=ATRIM+(inp.pitch>=0?inp.pitch*10:inp.pitch*6)*D2R+(s.ground?0:2.5*D2R*Tpre/W);   // power-pitch coupling: thrust line below the hang point raises the nose
  s.alpha+=(acmd-s.alpha)*Math.min(1,dt/.14);
  const aEff=s.alpha+(s.ground?0:clamp(wd.y/Math.max(Va,10),-.25,.25)-PDAMP*(s.gd||0));   // pitch-rate damping (wing/trike pendulum + tail-less sweep) damps the phugoid
  const sig=Math.exp(-s.y/9300);s.sigma=sig;const q=.5*RHO*sig*Vq*Vq,cl=CL(aEff,f);const ge=(()=>{const hb=Math.max(agl+2.5,.5),k=16*hb/10.2;return k*k/(1+k*k);})(),cd=CD0+.045*f+KI*ge*cl*cl;
  s.stall=aEff>(14-4*f)*D2R+.01;
  const L=q*S*cl,Dg=q*S*cd,T=Tpre;
  if(s.ground){
    s.brake=!!ctl.brake||(thr<.03&&env.eng.rpm<ENG[env.eng.type].idle*1.15);
    const mu=ctl.brake?.55:(s.brake?.35:.065),Lw=Math.min(L,W);
    s.V=Math.max(0,s.V+((T-Dg-mu*(W-Lw))/M)*dt);
    const steer=inp.yaw*35*D2R/(1+Math.pow(s.V/5,2));let yr=s.V*Math.tan(steer)/1.9;const yMax=3/Math.max(s.V,3);yr=clamp(yr,-yMax,yMax);s.psi+=yr*dt;
    s.phi*=(1-Math.min(1,dt*6));s.gam=0;s.y=g0;s.vs=0;
    if(g0<.2){s.crashed=3;ev.push('SPLASH – drove into the sea');return ev;}
    s.tdT=Math.max(0,(s.tdT||0)-dt);
    if(L>W*(s.tdT>0?1.12:1)&&Va>8&&s.tdT<=0){s.ground=false;s.V=Va;s.gam=.02;ev.push('liftoff');}
    else{s.x+=s.V*hx*dt;s.z+=s.V*hz*dt;}
    s.gs=s.V;return ev;
  }
  {
    const phiC=inp.roll*45*D2R;s.phi+=clamp((phiC-s.phi)/.6,-32*D2R,32*D2R)*dt+.04*wLat*dt;   // heavy wing: ~0.6 s lag, <=32 deg/s
    const Vg=Math.max(s.V,8);
    let gd=(L*Math.cos(s.phi)-W*Math.cos(s.gam))/(M*Vg);gd=clamp(gd,-1.8,1.8);s.gd=gd;
    s.gam=clamp(s.gam+gd*dt,-1.4,1.4);
    s.V=Math.max(3,s.V+((T-Dg)/M-G*Math.sin(s.gam))*dt);
    s.psi+=(L*Math.sin(s.phi))/(M*Vg*Math.max(.3,Math.cos(s.gam)))*dt;
    const vy=s.V*Math.sin(s.gam)+wd.y;s.vs=vy;s.y+=vy*dt;
    s.x+=(s.V*Math.cos(s.gam)*Math.sin(s.psi)+wd.x)*dt;s.z+=(-s.V*Math.cos(s.gam)*Math.cos(s.psi)+wd.z)*dt;
    s.gs=Math.hypot(s.V*Math.cos(s.gam)*Math.sin(s.psi)+wd.x,-s.V*Math.cos(s.gam)*Math.cos(s.psi)+wd.z);
    const g1=env.gh(s.x,s.z);
    if(s.y<=g1){const sink=-s.vs;
      if(g1<.3){s.crashed=3;ev.push('SPLASH – ditched in the sea');}
      else if(sink>3.2||Math.abs(s.phi)>20*D2R||s.V>38||s.gam<-.28){s.crashed=3;ev.push('CRASH  sink '+sink.toFixed(1)+' m/s');}
      else{s.ground=true;s.tdT=.8;s.y=g1;s.V=Math.max(0,s.V+wAlong);s.gam=0;s.phi=0;ev.push('Touchdown '+sink.toFixed(1)+' m/s');}}
  }
  if(s.x<X0+100||s.x>X1-100||s.z<Z0+100||s.z>Z1-100)s.psi=wrap(s.psi+dt*.8);
  return ev;}
const EXP={M,G,W,S,RHO,ATRIM,CD0,KI,VT,CL,CD,bestROC,solveAcc,CLIMB_TARGET,ACC,newState,stepFlight};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
