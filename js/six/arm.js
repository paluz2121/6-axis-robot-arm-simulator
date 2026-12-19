/* Mechanical joint angles in radians. All Cartesian distances are mm. */
const ArmEngine = typeof module !== 'undefined' ? require('../robot-kinematics.js') : RobotKinematics;

const SixDynamics = typeof module !== 'undefined' ? require('./dynamics.js') : RigidDynamics;

class SixAxis extends ArmEngine {
  static rad = Math.PI / 180;
  static names = ['Taban', 'Omuz', 'Dirsek', 'Ön kol', 'Bilek', 'Flanş'];
  static modes = {
    'joint-quintic': 'Eklem · 5. derece', 'cartesian-linear': 'Doğrusal · LIN',
    'joint-cubic': 'Eklem · 3. derece', 'joint-trapezoidal': 'Eklem · Yamuk hız'
  };
  static presets = {
    transfer: ['Parça taşıma', [430,-175,330,180,0,0], [585,360,130,180,0,0], 'joint-quintic', 4],
    weld: ['Doğrusal kaynak', [350,-250,250,180,0,0], [350,250,250,180,0,0], 'cartesian-linear', 5],
    orient: ['Sabit uçta dönüş', [450,40,310,180,0,0], [450,40,310,150,25,80], 'cartesian-linear', 4],
    wrist: ['Bilek tekilliği', [450,0,350,180,0,0], [530,0,750,0,90,0], 'joint-quintic', 4],
    edge: ['Erişim sınırı', [460,-100,320,180,0,0], [780,0,200,180,0,0], 'joint-quintic', 4],
    shoulder: ['Omuz tekilliği', [290,0,460,180,0,0], [0,0,450,180,0,0], 'joint-quintic', 4]
  };
  constructor(dim = [350,400,380,150]) {
    super();
    this.dim = [...dim];
    [this.dh[0].d,this.dh[1].a,this.dh[3].d,this.dh[5].d] = dim;
    this.dh[1].thetaOffset = Math.PI/2;
    this.zero = Array(6).fill(0);
    this.dynamics = new SixDynamics(this);
  }
  static xyz(p) { return [p.x,p.y,p.z]; }
  static distance(p,b) { return Math.hypot(p.x-b.x, p.y-b.y, p.z-b.z); }
  static pose(values) {
    if (values.length !== 6 || !values.every(Number.isFinite)) throw Error('Tüm konum ve açı alanlarını doldur.');
    const [x,y,z,roll,pitch,yaw] = values;
    const r = SixAxis.rad;
    return {x,y,z,roll:roll*r,pitch:pitch*r,yaw:yaw*r};
  }
  static rotation(p) {
    return p.rotationMatrix || ArmEngine.eulerZYXToRotationMatrix(p.roll,p.pitch,p.yaw);
  }
  check(q, target, label) {
    const at = q.findIndex((v,i)=>!Number.isFinite(v) || v/SixAxis.rad < this.dh[i].minDeg-1e-6 ||
      v/SixAxis.rad > this.dh[i].maxDeg+1e-6);
    if(at !== -1) throw Error(label + ' · J' + (at+1) + ' sınırı aşıldı.');
    const fk = this.computeFK(q);
    if (target) {
      const rot = SixAxis.rotation(target);
      const error = Math.max(...rot.flatMap((row,i)=>row.map((v,j)=>Math.abs(v-fk.tcp.rotationMatrix[i][j]))));
      if (error > 1e-6 || SixAxis.distance(fk.tcp,target) > 0.001)
        throw Error(label + ' · Hedef konum veya yönelim doğrulanamadı.');
    }
    if(fk.cumulative.slice(1).some(t=>t[2][3] < -0.0001))
      throw Error(label + ' · Kol veya takım zeminin altına iniyor.');
    return fk;
  }
  solve(p, ref, label, index = null) {
    const ik = this.computeIK(p,ref);
    if (!ik.isReachable) throw Error(label + ' · Bilek merkezi erişim alanının dışında.');
    const choice = ik.solutions[index ?? ik.bestIndex];
    if (!choice?.withinLimits) throw Error(label + ' · Bu duruş için eklem sınırlarını kontrol et.');
    this.check(choice.q,p,label);
    return {ik, q:choice.q, index: index ?? ik.bestIndex};
  }
  plan(a,b,mode='joint-quintic',seconds=4,branch=null) {
    if(!Object.hasOwn(SixAxis.modes,mode) || !(seconds>=1 && seconds<=15)) throw Error('Süre 1–15 saniye arasında olmalı.');
    const A=SixAxis.pose(a), B=SixAxis.pose(b);
    const start=this.solve(A,this.zero,'A',branch);
    const end=this.solve(B,start.q,'B');
    const count=160, split=80, lead=2.5;
    const segment=this.generateTrajectory(start.q,end.q,A,B,seconds,count+1,mode);
    const jointPath=this.generateTrajectory(this.zero,start.q,this.computeFK(this.zero).tcp,A,lead,split+1,'joint-quintic');
    const frames=[];
    const push=(seg,i,time,label,expected)=>{
      const q=seg.qSamples[i];
      const fk=this.check(q,expected,label);
      const prev=frames.at(-1);
      if(prev && q.some((v,j)=>Math.abs(v-prev.q[j])>15*SixAxis.rad))
        throw Error(label+' · Ani eklem geçişi var. Hedefi veya çözüm dalını değiştir.');
      const velocity=seg.qDotSamples[i], acceleration=seg.qDoubleDotSamples[i];
      const jac=this.computeJacobian(q);
      const speed=1000*Math.hypot(...jac.J.slice(0,3).map(row=>row.reduce((s,val,j)=>s+val*velocity[j],0)));
      frames.push({q,t:time,tcp:fk.tcp,velocity,acceleration,speed,w:jac.manipulability});
    };
    for(let i=0;i<split;i++) push(jointPath,i,jointPath.timeSamples[i],'HOME → A');
    const linear=mode==='cartesian-linear';
    const quats=[A,B].map(p=>ArmEngine.rotationMatrixToQuaternion(SixAxis.rotation(p)));
    for(let i=0;i<=count;i++) {
      const t=i/count, s=t**3*(10-15*t+6*t*t);
      let expected=i===0 ? A : i===count ? B : null;
      if(linear) {
        const rotationMatrix=ArmEngine.quaternionToRotationMatrix(ArmEngine.slerpQuaternion(...quats,s));
        expected={...segment.tcpSamples[i],rotationMatrix};
        // Differentiate continuous joint samples, with zero end rates.
        segment.qDotSamples[i]=segment.qSamples[i].map((_,j)=>i && i<count ?
          (segment.qSamples[i+1][j]-segment.qSamples[i-1][j])/(2*segment.dt) : 0);
        segment.qDoubleDotSamples[i]=segment.qSamples[i].map((q,j)=>i && i<count ?
          (segment.qSamples[i+1][j]+segment.qSamples[i-1][j]-2*q)/segment.dt**2 : 0);
      }
      push(segment,i,lead+segment.timeSamples[i],'A → B · %'+Math.round(t*100),expected);
    }
    const ab=SixAxis.xyz(B).map((v,j)=>v-a[j]);
    let length=0,deviation=0;
    for(let i=split+1;i<frames.length;i++) {
      const p=frames[i].tcp;
      length+=SixAxis.distance(p,frames[i-1].tcp);
      const ap=SixAxis.xyz(p).map((v,j)=>v-a[j]);
      const s=Math.max(0,Math.min(1,ArmEngine.dot(ap,ab)/(ArmEngine.dot(ab,ab)||1)));
      deviation=Math.max(deviation,Math.hypot(...ap.map((x,j)=>x-s*ab[j])));
    }
    return {quats,a:[...a],b:[...b],A,B,start,frames,mode,lead,split,seconds,duration:lead+seconds,length,deviation};
  }
  sample(plan,time) {
    const {split,frames,lead,seconds}=plan;
    const u=time<lead ? split*Math.max(0,time)/lead : split+(frames.length-1-split)*Math.min(1,(time-lead)/seconds);
    const i=Math.floor(u), a=frames[i],b=frames[i+1]||a;
    const lerp=(x,y)=>x+(y-x)*(u-i);
    const out={t:time,speed:lerp(a.speed,b.speed)};
    for(const k of ['q','velocity','acceleration']) out[k]=a[k].map((x,j)=>lerp(x,b[k][j]));
    // Between samples the tip of a joint interpolation would bow off a LIN path.
    if(plan.mode==='cartesian-linear' && time>lead && time<plan.duration) {
      const t=(time-lead)/seconds,s=t**3*(10-15*t+6*t*t);
      const [x,y,z]=plan.a.slice(0,3).map((a,j)=>a+s*(plan.b[j]-a));
      const rotationMatrix=ArmEngine.quaternionToRotationMatrix(ArmEngine.slerpQuaternion(...plan.quats,s));
      const ik=this.computeIK({x,y,z,rotationMatrix},out.q);
      if(ik.bestSolution.withinLimits && ik.bestSolution.q.every((v,j)=>Math.abs(v-out.q[j])<.05))
        out.q=ik.bestSolution.q;
    }
    return out;
  }

  projectLoads({torque,axes,forces,moments}) {
    const project=arr=>arr.map((p,i)=>{
      const z=ArmEngine.dot(p,axes[i]);
      return [Math.sqrt(Math.max(0,ArmEngine.dot(p,p)-z*z)),0,z];
    });
    return this.computeStructuralStrength(torque,project(forces),project(moments));
  }
  loads(q,v=this.zero,acc=this.zero,payload) {
    const result=this.dynamics.solve(q,v,acc,payload);
    return {...result,stress:this.projectLoads(result)};
  }
  computeNewtonEulerDynamics(q=this.q,v=this.zero,acc=this.zero,payload) {
    const ne=this.dynamics.newtonEuler(q,v,acc,payload);
    return {...ne,torques:ne.torque,linkForces:ne.forces,linkMoments:ne.moments,structuralAnalysis:this.projectLoads(ne)};
  }
  computeEulerLagrange(q=this.q,v=this.zero,acc=this.zero,payload) {
    const el=this.dynamics.eulerLagrange(q,v,acc,payload);
    return {...el,G_vector:el.gravity,tau_vector:el.torque,kineticEnergyJ:el.kinetic,
      potentialEnergyJ:el.potential,lagrangianJ:el.kinetic-el.potential};
  }
}
if (typeof module!=='undefined') module.exports=SixAxis;
