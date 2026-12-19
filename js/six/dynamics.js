/* Six revolute joints. World axes, radians and SI throughout. The local
 * COM and diagonal centroidal tensor are expressed in DH frame i (1..6).
 * The two solvers share a rigid-body model, not a torque calculation. */
class RigidDynamics {
  constructor(arm) {
    this.arm=arm;
    const [d,a,b]=arm.dim.map(x=>x/1000);
    const centers=[[0,-d/2,0],[-a/2,0,0],[0,0,b/2],[0,.08,0],[0,0,.05],[0,0,-.04]];
    this.defaults={payload:3,gravity:9.81,links:arm.linkDynamics.map(({mass,Izz},i)=>({
      mass, com:centers[i], inertia:[Izz,Izz,Izz], ratio:1
    }))};
    this.configure(this.defaults);
  }
  configure({payload,gravity,links}) {
    const bounded=(x,lo,hi)=>Number.isFinite(x)&&x>=lo&&x<=hi;
    if(!bounded(payload,0,1000)||!bounded(gravity,0,100)||links.length!==6)
      throw Error('Yük, yerçekimi ve altı bağlantıyı kontrol et.');
    const checked=links.map(({mass,com,inertia,ratio},i)=>{
      if(!bounded(mass,1e-6,1000)||!bounded(ratio,1,10000)||com.length!==3||
         !com.every(x=>bounded(x,-5,5))||inertia.length!==3||!inertia.every(x=>bounded(x,1e-9,1e4)))
        throw Error('J'+(i+1)+' · Kütle, merkez, atalet ve oranı kontrol et.');
      if(2*Math.max(...inertia)>inertia.reduce((s,x)=>s+x,0)+1e-12)
        throw Error('J'+(i+1)+' · En büyük atalet, diğer ikisinin toplamını aşamaz.');
      return Object.freeze({mass,com:Object.freeze([...com]),inertia:Object.freeze([...inertia]),ratio});
    });
    this.model=Object.freeze({payload,gravity,links:Object.freeze(checked)});
  }
  // World inertia applied to a vector, using the rotated principal axes.
  static dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
  static add(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}
  static sub(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}
  static scale(a,s){return [a[0]*s,a[1]*s,a[2]*s];}
  static cross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
  geometry(q) {
    const {add,dot,scale}=RigidDynamics;
    const chain=this.arm.computeFK(q).cumulative;
    const col=(m,j)=>[m[0][j],m[1][j],m[2][j]];
    const p=chain.map(t=>scale(col(t,3),.001)), z=chain.map(t=>col(t,2));
    const bodies=this.model.links.map(({com,inertia,mass},i)=>{
      const axes=[0,1,2].map(j=>col(chain[i+1],j));
      const rotate=v=>add(add(scale(axes[0],v[0]),scale(axes[1],v[1])),scale(axes[2],v[2]));
      const I=v=>rotate(axes.map((axis,j)=>inertia[j]*dot(axis,v)));
      return {c:add(p[i+1],rotate(com)),I,mass};
    });
    return {p,z,bodies};
  }
  newtonEuler(q,v,acc,payload=this.model.payload) {
    const {add,sub,dot,scale,cross}=RigidDynamics;
    const {p,z,bodies}=this.geometry(q);
    let w=[0,0,0],alpha=[0,0,0],ao=[0,0,this.model.gravity];
    const at=r=>add(ao,add(cross(alpha,r),cross(w,cross(w,r))));
    const F=[],N=[],forces=[],moments=[],torque=[];
    for(let i=0;i<6;i++){
      const {I,c,mass}=bodies[i],spin=scale(z[i],v[i]);
      alpha=add(alpha,add(scale(z[i],acc[i]),cross(w,spin)));
      w=add(w,spin);
      F[i]=scale(at(sub(c,p[i])),mass);
      N[i]=add(I(alpha),cross(w,I(w)));
      ao=at(sub(p[i+1],p[i]));
    }
    let f=scale(ao,payload),n=[0,0,0];
    for(let i=5;i>=0;i--){
      n=add(add(n,cross(sub(p[i+1],p[i]),f)),add(N[i],cross(sub(bodies[i].c,p[i]),F[i])));
      f=add(f,F[i]);
      forces[i]=f;moments[i]=n;torque[i]=dot(n,z[i]);
    }
    return {torque,forces,moments,axes:z};
  }
  // K = v' M v / 2, V = sum(m g h). Include the point load only once.
  energyModel(q,payload=this.model.payload) {
    const {sub,dot,cross}=RigidDynamics,{p,z,bodies}=this.geometry(q);
    const M=Array.from({length:6},()=>Array(6).fill(0));
    let potential=0;
    bodies.push({c:p[6],mass:payload});
    bodies.forEach(({mass,c,I},i)=>{
      potential+=mass*this.model.gravity*c[2];
      const J=[],last=Math.min(i,5);
      for(let j=0;j<=last;j++){
        J.push(cross(z[j],sub(c,p[j])));
        const Iz=I&&I(z[j]);
        for(let k=0;k<=j;k++){
          M[j][k]+=mass*dot(J[j],J[k])+(Iz?dot(Iz,z[k]):0);
          M[k][j]=M[j][k];
        }
      }
    });
    return {M,potential};
  }
  eulerLagrange(q,v,acc,payload=this.model.payload) {
    const {M,potential}=this.energyModel(q,payload);
    const h=1e-5,gravity=[],dM=[];
    for(let k=0;k<6;k++){
      const a=q.slice(),b=q.slice();a[k]+=h;b[k]-=h;
      const hi=this.energyModel(a,payload),lo=this.energyModel(b,payload);
      gravity[k]=(hi.potential-lo.potential)/(2*h);
      dM[k]=hi.M.map((row,i)=>row.map((x,j)=>(x-lo.M[i][j])/(2*h)));
    }
    const inertial=[],velocityTerms=[],torque=[];
    let kinetic=0;
    for(let i=0;i<6;i++){
      let ma=0,cv=0;
      for(let j=0;j<6;j++){
        ma+=M[i][j]*acc[j];kinetic+=.5*M[i][j]*v[i]*v[j];
        for(let k=0;k<6;k++)
          cv+=.5*(dM[k][i][j]+dM[j][i][k]-dM[i][j][k])*v[j]*v[k];
      }
      inertial[i]=ma;velocityTerms[i]=cv;torque[i]=ma+cv+gravity[i];
    }
    return {M,kinetic,potential,gravity,inertial,velocityTerms,torque};
  }
  solve(q,v,acc,payload=this.model.payload) {
    const ne=this.newtonEuler(q,v,acc,payload),el=this.eulerLagrange(q,v,acc,payload);
    const motor=ne.torque.map((x,i)=>x/this.model.links[i].ratio);
    const difference=Math.max(...ne.torque.map((x,i)=>Math.abs(x-el.torque[i])));
    return {...el,...ne,lagrange:el.torque,motor,difference};
  }
  series(plan) {
    if(this.cache?.plan===plan&&this.cache.model===this.model)return this.cache;
    const samples=plan.frames.map(({q,velocity,acceleration,t})=>({t,...this.solve(q,velocity,acceleration)}));
    const stats=this.model.links.map(({ratio},i)=>{
      let integral=0,peak=samples[0];
      for(let k=1;k<samples.length;k++){
        const a=samples[k-1],b=samples[k];
        integral+=(b.t-a.t)*(a.torque[i]**2+b.torque[i]**2)/2;
        if(Math.abs(b.torque[i])>Math.abs(peak.torque[i]))peak=b;
      }
      const max=Math.abs(peak.torque[i]),rms=Math.sqrt(integral/plan.duration);
      return {max,rms,t:peak.t,motorMax:max/ratio,motorRms:rms/ratio};
    });
    return this.cache={plan,model:this.model,samples,stats,error:Math.max(...samples.map(s=>s.difference))};
  }
}
if(typeof module!=='undefined')module.exports=RigidDynamics;
