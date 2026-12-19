const {test}=require('node:test');
const assert=require('node:assert/strict');
const SixAxis=require('../js/six/arm');
const SixExport=require('../js/six/export');
const TorquePanel=require('../js/six/torque-panel');
const near=(a,b,eps=1e-6)=>assert(Math.abs(a-b)<eps,a+' != '+b);
const path=(a,k='transfer')=>a.plan(...SixAxis.presets[k].slice(1));
const dot=(a,b)=>a.reduce((sum,val,j)=>sum+val*b[j],0);

test('Gravity moment at HOME agrees with a free-body calculation',()=>{
  const a=new SixAxis(),d=a.dynamics,q=a.zero;
  const hold=a.loads(q),empty=a.loads(q,q,q,0);
  const moment=9.81*(9*.19+4.2*.30+2.8*.43+1.6*.49);
  near(empty.torque[1],moment);near(empty.lagrange[1],moment);
  near(hold.torque[1],moment+3*9.81*.53);near(hold.torque[0],0);
  near(hold.kinetic,0);near(hold.forces[0][2],53.1*9.81);
  d.configure({...d.model,gravity:0});
  const drift=a.loads([.2,-.5,.1,-1,.9,.1]);
  drift.torque.concat(drift.lagrange).forEach(x=>near(x,0));
  near(drift.potential,0);
});

test('All 1,446 scenario samples agree across independent inverse dynamics solvers',()=>{
  const a=new SixAxis(),d=a.dynamics;
  for(const key in SixAxis.presets){
    const plan=path(a,key),r=d.series(plan);
    assert.equal(r.samples.length,241);
    assert(r.error<1e-6,key+' '+r.error);
    for(const s of r.samples){
      for(let i=0;i<6;i++){
        near(s.torque[i],s.inertial[i]+s.velocityTerms[i]+s.gravity[i]);
        near(s.motor[i],s.torque[i]);
        assert(s.kinetic>=-1e-9);
      }
    }
    for(const [i,stat] of r.stats.entries()){
      assert(stat.max>=stat.rms-1e-12);
      near(Math.abs(r.samples.find(s=>s.t===stat.t).torque[i]),stat.max);
    }
    if(key==='transfer'){near(r.stats[1].max,149.5300814);near(r.stats[1].rms,109.2642873);}
  }
});

test('Anisotropic links, noncentral COM, arbitrary poses and energy balance',()=>{
  const a=new SixAxis([300,470,310,110]),d=a.dynamics;
  d.configure({payload:7,gravity:9.7,links:d.model.links.map((l,i)=>({
    ...l,com:[.02*i,-.04,.09],ratio:i+1,inertia:[.012,.016,.023]
  }))});
  for(let k=1;k<=24;k++){
    const q=a.zero.map((_,i)=>Math.cos(i*5+k)),v=a.zero.map((_,i)=>3*Math.sin(k+2*i)),
      acc=a.zero.map((_,i)=>5*Math.cos(4*k+i));
    const r=a.loads(q,v,acc),rev=a.loads(q,v.map(x=>-x),acc);
    assert(r.difference<1e-6);
    r.M.forEach((row,i)=>{
      row.forEach((m,j)=>near(m,r.M[j][i]));
      near(r.motor[i]*(i+1),r.torque[i]);
      near(r.torque[i],rev.torque[i]);
    });
    const energy=t=>{
      const {potential,M}=d.energyModel(q.map((x,i)=>x+t*v[i]+.5*t*t*acc[i]));
      const speed=v.map((x,i)=>x+t*acc[i]);
      return potential+.5*dot(speed,M.map(row=>dot(row,speed)));
    };
    near((energy(1e-5)-energy(-1e-5))/2e-5,dot(v,r.torque),1e-5);
    near(energy(0),r.kinetic+r.potential);
  }
});

test('Halving path time doubles rates, quadruples dynamic terms and leaves gravity unchanged',()=>{
  const a=new SixAxis(),[,start,end]=SixAxis.presets.transfer;
  for(const mode in SixAxis.modes){
    const [slow,fast]=[4,2].map(s=>a.plan(start,end,mode,s));
    for(const index of [97,116,160,213]){
      const f=slow.frames[index],g=fast.frames[index];
      const r=a.loads(f.q,f.velocity,f.acceleration),s=a.loads(g.q,g.velocity,g.acceleration);
      g.q.forEach((x,j)=>{
        near(x,f.q[j]);near(g.velocity[j],2*f.velocity[j]);near(g.acceleration[j],4*f.acceleration[j]);
        near(s.gravity[j],r.gravity[j]);near(s.velocityTerms[j],4*r.velocityTerms[j]);near(s.inertial[j],4*r.inertial[j]);
      });
    }
  }
});

test('Invalid model changes cannot corrupt a cached report. Ratios only affect the motor side',()=>{
  const a=new SixAxis(),d=a.dynamics,p=path(a),r=d.series(p);
  for(const bad of [{payload:-1},{gravity:NaN},{links:[]},...[
    {mass:0},{inertia:[1,2,5]},{com:[0,0,NaN]},{ratio:0}
  ].map(obj=>({links:d.model.links.map(l=>({...l,...obj}))}))])
    assert.throws(()=>d.configure({...d.model,...bad}));
  assert.equal(d.series(p),r);
  d.configure({...d.model,links:d.model.links.map(l=>({...l,ratio:35}))});
  const newReport=d.series(p);
  assert.notEqual(newReport,r);
  near(newReport.stats[1].max,r.stats[1].max);
  near(newReport.stats[1].motorRms,r.stats[1].rms/35);
  assert.match(SixExport.matlab(a,p),/oran = \[35 35 35 35 35 35\]/);
  d.newtonEuler=()=>{throw Error('Euler–Lagrange must not call Newton–Euler');};
  near(a.computeEulerLagrange(a.zero).tau_vector[1],64.23588);
});

test('PID lesson is an isolated angular plant with a constant load step',()=>{
  const [p,pd,pid]=[0,1,2].map(mode=>TorquePanel.response(mode,true));
  const max=trace=>Math.max(...trace.map(f=>f.y));
  assert(max(p)>max(pd)+5);near(pd.at(-1).y,10-.5/25*180/Math.PI,1e-5);
  near(pid.at(-1).y,10,.001);
  near(TorquePanel.response(1,false).at(-1).y,10,.001);
});
