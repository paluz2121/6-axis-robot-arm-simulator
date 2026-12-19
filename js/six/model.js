/* Geometry is in DH coordinates (millimetres, world Z up).
 * The assembly has no second set of angle conventions. Each part is attached
 * to a solved frame or to a pair of solved joint centres. */
class ArmAssembly {
  constructor(scene,arm,ghost=false) {
    this.arm=arm;
    this.ghost=ghost;
    this.root=new THREE.Group();
    scene.add(this.root);
    const [h,a,l,d]=arm.dim;
    const material=(color,metalness=.3,roughness=.34)=>new THREE.MeshStandardMaterial({color,metalness,roughness});
    const enamel=material(0xff7103,.15,.3),edge=material(0xff9514,.18,.3),
      amber=material(0xb63702),body=material(0x171d24,.58,.38),black=material(0x080a0c,.35,.42),
      rubber=material(0x07090c,.05,.65),steel=material(0x727e8c,.73,.24),nickel=material(0xe0e4e5,.7,.27),
      dark=material(0x333c4c,.65,.35),copper=material(0xc67842,.52,.31);
    const glow=new THREE.MeshBasicMaterial({color:0x66ffd8});
    const ghostMat=new THREE.MeshBasicMaterial({color:0x75cee8,transparent:true,opacity:.115,depthWrite:false});
    this.groups=[];
    const group=(id)=>{
      const g=new THREE.Group();
      g.userData.joint=id;
      this.root.add(g);
      this.groups.push(g);
      return g;
    };
    const mesh=(g,geo,mat,x=0,y=0,z=0)=>{
      const m=new THREE.Mesh(geo,ghost?ghostMat:mat);
      m.position.set(x,y,z);
      m.castShadow=!ghost; m.receiveShadow=!ghost; g.add(m);
      return m;
    };
    // Turned components have their shafts parallel to local Z.
    const cyl=(g,mat,r,len,z,x=0,y=0,r2=r,n=48)=>{
      const m=mesh(g,new THREE.CylinderGeometry(r2,r,len,n),mat,x,y,z);
      m.rotation.x=Math.PI/2;
      return m;
    };
    const box=(g,mat,w,b,t,x,y,z)=>mesh(g,new THREE.BoxGeometry(w,b,t),mat,x,y,z);
    const shell=(g,mat,outline,depth,z,bevel=5)=>{
      const s=new THREE.Shape();
      s.moveTo(...outline[0]);
      for(const p of outline.slice(1))s.lineTo(...p);
      s.closePath();
      return mesh(g,new THREE.ExtrudeGeometry(s,{depth:depth-2*bevel,bevelEnabled:true,
        bevelSegments:4,bevelSize:bevel,bevelThickness:bevel}),mat,0,0,z-depth/2+bevel);
    };
    const bolts=(g,x,y,z,r,n,size,sign=1)=>{
      if(ghost)return;
      for(let i=0;i<n;i++) {
        const u=2*Math.PI*(i+.5)/n,bx=x+r*Math.cos(u),by=y+r*Math.sin(u);
        cyl(g,steel,size,size*.65,z,bx,by,size,8);
        cyl(g,black,size*.47,.7,z+sign*size*.35,bx,by,size*.47,6);
      }
    };
    const motor=(g,x,y,z,r,side=1)=>{
      const disk=(m,rad,t,offset)=>cyl(g,m,r*rad,t*r,z+side*r*offset,x,y);
      disk(black,1,.21,0); disk(steel,.94,.055,.115); disk(body,.9,.09,.17);
      disk(black,.67,.04,.22);disk(dark,.57,.055,.245); disk(body,.49,.035,.28);
      disk(black,.3,.025,.302);disk(steel,.205,.035,.33);
      if(!ghost) {
        bolts(g,x,y,z+side*r*.23,.78*r,8,r*.052,side);
        box(g,edge,r*.18,r*.058,1.5,x+r*.39,y,z+side*r*.31);
      }
    };
    this.foot=group(0);
    const f=this.foot;
    // Fixed plinth, mounting flange, bearing, rotating turret.
    cyl(f,black,154,15,7.5);cyl(f,dark,151,12,21,0,0,148);
    cyl(f,body,128,26,40,0,0,113); bolts(f,0,0,31,137,10,8);
    cyl(f,steel,114,6,56);cyl(f,black,112,12,64);cyl(f,enamel,114,7,73);
    cyl(f,body,113,18,85);cyl(f,steel,109,3,96);
    this.turret=group(0);
    const b=this.turret;
    cyl(b,black,108,8,102);cyl(b,enamel,114,33,121,0,0,108);
    cyl(b,enamel,108,h-232,137+(h-232)/2,0,0,83);
    cyl(b,amber,84,5,h-93);cyl(b,body,84,12,h-85);
    const bracket=[[ -78,h-86],[-82,h-25],[-74,h+36],[-46,h+60],[35,h+60],[70,h+29],[77,h-86]];
    for(const side of [-1,1]){
      const cheek=shell(b,enamel,bracket,31,0,6);
      cheek.rotation.x=Math.PI/2;cheek.position.set(0,side*76+9,0);
    }
    for(const side of [-1,1]){
      for(let i=0;i<4;i++) {
        const vent=box(b,body,33,4,4,side*43,-87,203+9*i);
        vent.rotation.z=side*.45;
        vent.position.y+=i*1.6;
      }
    }
    cyl(b,body,109,10,140);
    cyl(b,dark,102,7,178);
    box(b,black,60,10,29,0,-101,163);
    box(b,steel,48,2,17,0,-107,163);
    box(b,glow,30,2,4,0,-108.5,163);
    this.upper=group(1);
    const u=this.upper;
    const W=Math.min(78,a*.24);
    const upperShape=[[-24,-W*.9],[43,-W*.9],[a*.38,-W*.59],[a-40,-W*.68],[a+15,-W*.65],
      [a+39,-29],[a+40,31],[a-20,W*.72],[a*.36,W*.78],[56,W],[0,W],[-43,43]];
    shell(u,enamel,upperShape,103,0,10);
    cyl(u,enamel,83,124,0);
    cyl(u,enamel,66,113,0,a);
    for(const s of [-1,1]){
      const panel=[[56,38],[a*.4,39],[a-64,29],[a-35,11],[a-58,-30],[a*.47,-34],[91,-43]];
      shell(u,amber,panel,6,s*52,2);
      shell(u,edge,panel,4,s*55,1.9);
      if(!ghost) {
        for(let i=0;i<5;i++) box(u,body,5,38,2,a-65-i*9,0,s*58).rotation.z=-.21;
        for(const [x,y] of [[92,27],[104,-31],[a-56,21],[a-69,-23]])cyl(u,body,3,4,s*58,x,y,3,6);
      }
      motor(u,0,0,s*99,81,s);
    }
    if(!ghost) for(let i=0;i<3;i++)box(u,body,10,30,1,a*.34+16*i,-3,58).rotation.z=-.4;
    this.fore=group(2);
    const j=this.fore;
    cyl(j,body,73,138,0);
    for(const s of [-1,1]){
      cyl(j,enamel,71,24,s*77);motor(j,0,0,s*94,61,s);
    }
    const elbow=[[-60,-49],[41,-57],[l*.47,-37],[l*.63,-33],[l*.63,39],[l*.33,48],[66,66],[-47,59],[-77,22]];
    shell(j,enamel,elbow,91,0,8);
    if(!ghost){
      shell(j,body,[[33,55],[62,60],[l*.35,47],[l*.36,56],[68,70],[34,66]],52,0,3);
      for(let i=0;i<5;i++)box(j,black,5,31,3,84+i*10,0,46).rotation.z=-.24;
    }
    const barrel=(g,m,start,end,r,r2=r)=>{
      const obj=cyl(g,m,r,end-start,0,(start+end)/2,0,r2);
      obj.rotation.set(0,0,-Math.PI/2);
    };
    barrel(j,black,l*.57,l*.65,55,50);
    barrel(j,steel,l*.63,l*.66,50);
    barrel(j,body,l*.66,l*.75,49,43);
    barrel(j,black,l*.73,l*.765,46);
    this.roll=group(3);
    const w=this.roll;
    barrel(w,steel,-l*.235,-l*.21,44);
    barrel(w,enamel,-l*.21,-l*.08,45,43);
    for(const s of [-1,1]){
      shell(w,enamel,[[-l*.16,-33],[4,-32],[25,-18],[26,16],[6,32],[-l*.16,33]],15,s*36,3);
      motor(w,0,0,s*46,29,s);
    }
    this.wrist=group(4);
    cyl(this.wrist,black,34,d*.29,d*.14);
    cyl(this.wrist,dark,35,8,d*.28);
    cyl(this.wrist,steel,36,6,d*.33);
    this.flange=group(5);
    const t=this.flange;
    cyl(t,body,36,d*.12,d*.41);
    cyl(t,edge,36.6,4,d*.42);
    box(t,black,12,6,14,0,-36,d*.41);
    cyl(t,nickel,27,d*.1,d*.52,0,0,20);
    cyl(t,black,19,d*.14,d*.625);
    cyl(t,steel,20,d*.034,d*.705);
    cyl(t,copper,16,d*.16,d*.8,0,0,9);
    cyl(t,dark,9,d*.09,d*.925,0,0,4);
    cyl(t,glow,4,d*.03,d*.985,0,0,2);
    this.tip=new THREE.Object3D();
    this.tip.position.z=d;t.add(this.tip);
    if(!ghost) {
      this.cables=[0,1].map(i=>{
        const cable=mesh(this.root,new THREE.BufferGeometry(),i?body:rubber);
        cable.castShadow=true;
        return cable;
      });
      for(const side of [-1,1]) {
        box(u,body,43,18,64,a*.42,W*.91,side*3);
        box(j,black,41,30,52,l*.34,52,-8);
      }
    }
  }

  update(fk) {
    const T=fk.cumulative;
    const axis=(i,c)=>new THREE.Vector3(T[i][0][c],T[i][1][c],T[i][2][c]);
    const mount=(g,origin,x,y,z)=>{
      g.position.copy(axis(origin,3));
      g.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(x,y,z));
    };
    const z=new THREE.Vector3(0,0,1);
    mount(this.turret,0,axis(1,0),z.clone().cross(axis(1,0)),z);
    mount(this.upper,1,axis(2,0),axis(2,1),axis(2,2));
    mount(this.fore,2,axis(3,2),axis(3,0),axis(3,1));
    mount(this.roll,4,axis(3,2),axis(4,2).cross(axis(3,2)),axis(4,2));
    for(const [g,i] of [[this.wrist,5],[this.flange,6]])mount(g,4,axis(i,0),axis(i,1),axis(i,2));
    if(this.cables) {
      const [,a,l]=this.arm.dim;
      this.cables.forEach((mesh,i)=>{
        const offset=-18+i*23;
        const point=(g,x,y)=>new THREE.Vector3(x,y,offset).applyQuaternion(g.quaternion).add(g.position);
        const path=[point(this.upper,.42*a,71),point(this.upper,.62*a,94+i*12),
          point(this.upper,.96*a,103+i*12),point(this.fore,18,101+i*12),
          point(this.fore,l*.24,99+i*9),point(this.fore,l*.34,66)];
        mesh.geometry.dispose();
        mesh.geometry=new THREE.TubeGeometry(new THREE.CatmullRomCurve3(path),28,i?6:10,10,false);
      });
    }
    this.root.updateMatrixWorld(true);
  }
}
if(typeof module!=='undefined') module.exports=ArmAssembly;
