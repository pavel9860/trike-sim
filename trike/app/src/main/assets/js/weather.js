/* layer: weather */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {D2R,clamp,mix,sm,wrap,h2,vn,fbm}=req('util');
function makeWind(o){o=o||{};
  const dirFrom=(o.dirFrom==null?340:o.dirFrom)*D2R,U10=o.U10==null?4.5:o.U10,z0f=o.z0At||(()=>.04),obs=o.obstacles||[],th=o.thermals||[],gh=o.gh||(()=>0),rng=o.rng||Math.random;
  const bx=-Math.sin(dirFrom),bz=Math.cos(dirFrom);                       // unit vector the air moves toward (x east, z south)
  const gs={u:0,v:0,w:0};let sc=o.scale==null?1:o.scale;const setScale=v=>{sc=v;};
  const randn=()=>{let a=0;for(let i=0;i<6;i++)a+=rng();return(a-3)/Math.sqrt(.5);};
  const prof=(agl,z0)=>Math.log(Math.max(agl,2*z0+.4)/z0)/Math.log(10/z0);
  function mean(x,z,agl){
    const z0=z0f(x,z),f=prof(agl,z0)*U10*sc,ang=clamp(agl*.08,0,25)*D2R,c=Math.cos(ang),s=Math.sin(ang);
    const dx=bx*c-bz*s,dz=bx*s+bz*c;let ux=dx*f,uz=dz*f,uy=0,wake=0;
    for(const b of obs){const rx=x-b.x,rz=z-b.z,sA=rx*bx+rz*bz,nA=-rx*bz+rz*bx,ext=Math.max(b.w,b.l)/2,sd=sA-ext,H=b.h;
      if(sd<0||sd>12*H||agl>1.6*H)continue;const half=ext+.15*sd;if(Math.abs(nA)>half)continue;
      const k=(1-sm(.6,1,Math.abs(nA)/half))*(1-sd/(12*H))*(1-sm(.8,1.6,agl/H));if(k<=0)continue;wake=Math.max(wake,k);
      ux*=1-.55*k;uz*=1-.55*k;if(sd<3*H&&agl<H){ux-=bx*U10*.25*k;uz-=bz*U10*.25*k;}if(sd<4*H)uy-=.3*U10*k;}
    const ds=45,dh=(gh(x+bx*ds,z+bz*ds)-gh(x-bx*ds,z-bz*ds))/(2*ds);uy+=clamp(f*dh*Math.exp(-agl/130),-4,4);
    for(const t of th){const r=Math.hypot(x-t.x,z-t.z),core=t.w*Math.exp(-(r/t.r)*(r/t.r)),sink=-.35*t.w*Math.exp(-Math.pow((r-1.5*t.r)/(.45*t.r),2));uy+=(core+sink)*sm(5,150,agl)*(1-sm(t.top-300,t.top,agl));}
    return{x:ux,y:uy,z:uz,wake,z0,dx,dz};}
  function sample(st,dt,agl,Va){
    const m=mean(st.x,st.z,agl),ust=.4*U10*sc/Math.log(10/m.z0),amp=(1+2.2*m.wake)*(agl>250?.7:1);
    const su=2.4*ust*amp,sv=1.9*ust*amp,sw=1.25*ust*amp,L=clamp(agl*1.5+10,20,150),tau=Math.max(.3,L/Math.max(Va||0,5));
    const a=Math.sqrt(2*dt/tau);gs.u+=-gs.u/tau*dt+su*a*randn();gs.v+=-gs.v/tau*dt+sv*a*randn();gs.w+=-gs.w/tau*dt+sw*a*randn();
    const gx=gs.u*m.dx-gs.v*m.dz,gz=gs.u*m.dz+gs.v*m.dx;
    return{x:m.x+gx,y:m.y+gs.w,z:m.z+gz,gx,gy:gs.w,gz,mean:m,sigma:{u:su,v:sv,w:sw}};}
  return{sample,mean,gs,U10,dirFrom,blow:[bx,bz],setScale,get scale(){return sc;}};}
const EXP={makeWind};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
