/* layer: map */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {D2R,clamp,mix,sm,wrap,h2,vn,fbm}=req('util');
const X0=-3200,X1=6400,Z0=-4800,Z1=2200,CS=50,NX=(X1-X0)/CS,NZ=(Z1-Z0)/CS,AF_Y=4.5;
const xc=z=>-1500+350*Math.sin(z/900)+180*Math.sin(z/310+1);       // coastline x (sea to the west)
const afDist=(x,z)=>Math.hypot(Math.max(Math.abs(x)-230,0),Math.max(-760-z,z-260,0));
function Hbase(x,z){
  const d=x-xc(z);
  let h=-14+16.5*sm(-320,160,d);
  h+=sm(300,5000,d)*2+(fbm(x/400,z/400,3)-.45)*7*sm(100,600,d)+(fbm(x/950+11,z/950,3)-.42)*70*sm(450,1400,d)*(1-sm(3500,5200,d));   // Tuscan rolling hills (colline), 40-70 m
  h+=sm(1200,3000,d)*(.3+.7*fbm(x/2500+5,z/2500,2))*260*(fbm(x/1100,z/1100,4)-.15);
  const rv_=fbm(x/2300+40,z/2300,4)*2-1,r=1-Math.sqrt(rv_*rv_+.04);
  h+=sm(3800,7200,d)*(1.0-.85*sm(4800,6200,x))*(1150*r*r+200*fbm(x/600,z/600,3));
  return h;
}
/* river: meanders from the mountains (east) to the sea (west); water level falls monotonically */
const RIVER=(function(){const N=40,pts=[],lev=[];
  for(let i=0;i<=N;i++){const t=i/N,z=-3800+2400*t,x=mix(3200,xc(-1400),t)+240*Math.sin(t*13)+110*Math.sin(t*29+1)*(1-t);pts.push([x,z]);}
  const y0=Math.max(40,Hbase(pts[0][0],pts[0][1])*.7);
  for(let i=0;i<=N;i++)lev.push(.35+y0*Math.pow(1-i/N,1.9));
  return{pts,lev,N};})();
function riverNear(x,z){let bd=1e9,bt=0;const P=RIVER.pts;
  for(let i=0;i<RIVER.N;i++){const ax=P[i][0],az=P[i][1],bx=P[i+1][0],bz=P[i+1][1],dx=bx-ax,dz=bz-az,l2=dx*dx+dz*dz;let u=((x-ax)*dx+(z-az)*dz)/l2;u=clamp(u,0,1);
    const d=Math.hypot(x-(ax+dx*u),z-(az+dz*u));if(d<bd){bd=d;bt=i+u;}}
  const i=Math.min(RIVER.N-1,Math.floor(bt)),u=bt-i;return{d:bd,y:mix(RIVER.lev[i],RIVER.lev[i+1],u),t:bt/RIVER.N};}
function H(x,z){
  let h=Hbase(x,z);
  const w=1-sm(0,320,afDist(x,z));h=h*(1-w)+AF_Y*w;
  const rv=riverNear(x,z);if(rv.d<230){const k=1-sm(45,230,rv.d),target=rv.y+(rv.d<45?-2.5:-2.5+(rv.d-45)*.08);h=mix(h,target,k);}
  const e=Math.min(sm(0,700,x-X0),sm(0,1300,X1-x),sm(0,700,z-Z0),sm(0,700,Z1-z));
  return h*e-30*(1-e);
}
const FCA=Math.cos(.35),FSA=Math.sin(.35);
function fieldEdge(x,z){const fx=x*FCA+z*FSA,fz=-x*FSA+z*FCA,lx=fx-Math.floor(fx/260)*260,lz=fz-Math.floor(fz/190)*190;return Math.min(lx,260-lx,lz,190-lz);}
const EXP={X0,X1,Z0,Z1,CS,NX,NZ,AF_Y,xc,afDist,Hbase,H,RIVER,riverNear,fieldEdge};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
