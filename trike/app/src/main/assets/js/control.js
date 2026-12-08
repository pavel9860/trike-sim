/* layer: control */
(function(root){'use strict';
const TS=root.TS=root.TS||{};const req=n=>typeof require!=='undefined'?require('./'+n):TS;
const {D2R,clamp,mix,sm,wrap,h2,vn,fbm}=req('util');
const mul3=(A,B)=>{const C=new Array(9);for(let i=0;i<3;i++)for(let j=0;j<3;j++)C[i*3+j]=A[i*3]*B[j]+A[i*3+1]*B[3+j]+A[i*3+2]*B[6+j];return C;};
const tr3=A=>[A[0],A[3],A[6],A[1],A[4],A[7],A[2],A[5],A[8]];
function rotvec(R){const c=clamp((R[0]+R[4]+R[8]-1)/2,-1,1),a=Math.acos(c);let x=R[7]-R[5],y=R[2]-R[6],z=R[3]-R[1];const n=Math.hypot(x,y,z);
  if(n<1e-7)return[0,0,0];if(a>Math.PI-1e-3){/* near 180deg: axis from diagonal */ x=Math.sqrt(Math.max(0,(R[0]+1)/2))*Math.sign(x||1);y=Math.sqrt(Math.max(0,(R[4]+1)/2))*Math.sign(y||1);z=Math.sqrt(Math.max(0,(R[8]+1)/2))*Math.sign(z||1);return[x*a,y*a,z*a];}
  const k=a/n;return[x*k,y*k,z*k];}
function screenBasis(rot){const r={0:[[1,0,0],[0,1,0]],1:[[0,-1,0],[1,0,0]],2:[[-1,0,0],[0,-1,0]],3:[[0,1,0],[-1,0,0]]}[rot]||[[1,0,0],[0,1,0]];return{right:r[0],up:r[1],out:[0,0,1]};}
const dot3=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const RANGE={roll:37.5*D2R,pitch:22.5*D2R,yaw:90*D2R};
/* pose-independent: rotation of the phone relative to the calibration pose, in the calibration device axes. wheel/pitch/yaw about screen axes */
function controlsFromMatrices(Rcal,Rcur,rot){const w=rotvec(mul3(tr3(Rcal),Rcur)),B=screenBasis(rot);
  const wr=dot3(w,B.right),wu=dot3(w,B.up),wo=dot3(w,B.out);
  return{roll:-wo/RANGE.roll,pitch:wr/RANGE.pitch,yaw:-wu/RANGE.yaw,raw:{wheel:wo,pitch:wr,yaw:wu}};}
class OneEuro{constructor(fc,beta){this.fc=fc;this.beta=beta;this.p=null;this.d=0;}
  reset(){this.p=null;this.d=0;}
  f(x,dt){if(this.p===null){this.p=x;return x;}const al=c=>1/(1+1/(2*Math.PI*c)/dt);const dx=(x-this.p)/dt;this.d+=(dx-this.d)*al(1);this.p+=(x-this.p)*al(this.fc+this.beta*Math.abs(this.d));return this.p;}}
const deadzone=(v,z)=>Math.abs(v)<z?0:Math.sign(v)*(Math.abs(v)-z)/(1-z);

/* ===================== UI logic ===================== */
function hitZone(x,y,w,h,openL,openR,stick){
  if(stick&&Math.hypot(x-stick.cx,y-stick.cy)<stick.r)return'S';
  if(x<(openL?110:70))return'L';
  if(x>w-(openR?110:70)&&y>h*.45)return'R';return null;}
const dragValue=(raw,dy,h)=>clamp(raw-dy/h,0,1);
const snapFlaps=v=>Math.round(v*3)/3;
const EXP={mul3,tr3,rotvec,screenBasis,dot3,controlsFromMatrices,RANGE,OneEuro,deadzone,hitZone,dragValue,snapFlaps};
if(typeof module!=='undefined'&&module.exports)module.exports=EXP;else Object.assign(TS,EXP);
})(typeof window!=='undefined'?window:globalThis);
