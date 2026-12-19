// Run from the project directory with node --test tests/arm.test.cjs
const assert=require('node:assert/strict');
const {test}=require('node:test');
const K=require('../js/six/arm');
const E=require('../js/six/export');
global.THREE=require('../vendor/three.min.js');
const Assembly=require('../js/six/model');
const arm=new K();
const xyz=K.xyz;
const plan=name=>arm.plan(...K.presets[name].slice(1));
const round=(arr)=>arr.map(x=>Math.abs(x)<1e-7 ? 0 : +x.toFixed(7));
const close=(a,b,eps=1e-6)=>assert(Math.abs(a-b)<eps,a+' != '+b);

test('Home leaves the TCP horizontal and clear of the table',()=>{
  const {tcp}=arm.computeFK(arm.zero);
  assert.deepEqual(round(xyz(tcp)),[530,0,750]);
  close(tcp.rotationMatrix[0][2],1);
  const p=plan('transfer');
  assert.deepEqual(arm.sample(p,0).q,arm.zero);
  assert.deepEqual(round(arm.sample(p,p.lead).q),round(p.start.q));
});
for (const name in K.presets) test(name+' matches FK, world mesh and joint stops throughout',()=>{
  const p=plan(name);
  const mesh=new Assembly(new THREE.Scene(),arm);
  assert.equal(p.frames.length,241);
  let previous=-1;
  for(const f of p.frames) {
    assert(f.t>previous);previous=f.t;
    assert([...f.q,...f.velocity,...f.acceleration,f.speed,f.w].every(Number.isFinite));
    const fk=arm.check(f.q,f.tcp,name);
    mesh.update(fk);
    const pos=mesh.tip.getWorldPosition(new THREE.Vector3());
    assert(pos.distanceTo(fk.tcp)<1e-7);
    const axis=new THREE.Vector3(0,0,1).applyQuaternion(mesh.tip.getWorldQuaternion(new THREE.Quaternion()));
    fk.tcp.rotationMatrix.forEach((v,i)=>close(v[2],axis.getComponent(i)));
  }
  for(const [target,f] of [[p.A,p.frames[p.split]],[p.B,p.frames.at(-1)]]) {
    arm.check(f.q,target,name);
  }
});
test('LIN stays on the seam between samples and PTP visibly departs',()=>{
  const p=plan('weld');
  for(let i=0;i<790;i++){
    const f=arm.sample(p,p.lead+p.seconds*i/790);
    const tcp=arm.computeFK(f.q).tcp;
    close(tcp.x,350); close(tcp.z,250);
  }
  const ptp=arm.plan(p.a,p.b);
  assert(ptp.deviation>80);close(p.deviation,0);
});
test('Reject impossible, invalid and below-ground poses, including an invalid intermediate LIN point',()=>{
  const [,a,b]=K.presets.transfer;
  for(const x of [2000,NaN,Infinity])assert.throws(()=>arm.plan(a,[x,...b.slice(1)]));
  assert.throws(()=>arm.plan(a,[350,0,-10,180,0,0]));
  assert.throws(()=>arm.plan(a,b,'joint-cubic',0));
  const m=[90,0,200,180,0,0],n=[-90,0,200,180,0,0];
  arm.solve(K.pose(m),arm.zero,'A');arm.solve(K.pose(n),arm.zero,'B');
  assert.throws(()=>arm.plan(m,n,'cartesian-linear'),/A → B/);
});
test('All usable alternative IK branches preserve the requested pose',()=>{
  const p=plan('transfer');
  let count=0;
  for(const [i,s] of p.start.ik.solutions.entries()) {
    if(s.withinLimits) {
      arm.check(s.q,p.A,'A');
      const chosen=arm.solve(p.A,arm.zero,'A',i);
      assert.equal(chosen.index,i);count++;
    }
  }
  assert(count>=2);
});
test('Payload torque equals J-transpose gravity and J1 is unaffected',()=>{
  const f=plan('transfer').frames[114];
  const e=arm.loads(f.q),empty=arm.loads(f.q,arm.zero,arm.zero,0);
  const J=arm.computeJacobian(f.q).J;
  e.torque.forEach((tau,j)=>close(tau-empty.torque[j],3*9.81*J[2][j]));
  close(e.torque[0],0);
  assert(arm.loads(f.q,f.velocity,f.acceleration).kinetic>0);
});
test('Generated servo commands, driver selection, calibration and rejection',()=>{
  const p=plan('transfer'),h=E.defaults();
  const src=E.arduino(arm,p,h);
  assert(src.includes('#include <Servo.h>\nServo motors'));
  const rows=src.split('PROGMEM = {\n')[1].split('\n};')[0].split(',\n');
  assert.equal(rows.length,p.frames.length);
  for(const [i,row] of rows.entries()){
    const q=row.match(/-?\d+/g).map(v=>Number(v)/50*K.rad);
    q.forEach((val,j)=>close(val,p.frames[i].q[j],.01001*K.rad));
    assert(K.distance(arm.computeFK(q).tcp,p.frames[i].tcp)<.5);
  }
  h.pins[0]=5;assert.throws(()=>E.arduino(arm,p,h));
  h.driver='pca';assert(E.arduino(arm,p,h).includes('Adafruit_PWMServoDriver'));
  h.channels[1]=0;assert.throws(()=>E.arduino(arm,p,h));
  h.channels[1]=1;h.min[1]=85;assert.throws(()=>E.arduino(arm,p,h),/J2/);
});
test('Pure J6 spin leaves position unchanged',()=>{
  const q=plan('transfer').start.q, rotated=[...q];rotated[5]+=1;
  close(K.distance(arm.computeFK(q).tcp,arm.computeFK(rotated).tcp),0);
});
test('Generated default files match the sample in the application',()=>require('./examples.cjs'));
