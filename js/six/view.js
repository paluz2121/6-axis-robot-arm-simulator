class Workcell {
  constructor(container,arm,select) {
    const V=THREE.Vector3;
    this.container=container;
    this.arm=arm;
    this.scene=new THREE.Scene();
    this.scene.fog=new THREE.FogExp2(0x191f2a,.00034);
    this.camera=new THREE.PerspectiveCamera(36,1,5,14000);
    this.camera.up.set(0,0,1);
    this.renderer=new THREE.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:false});
    const r=this.renderer;
    r.outputEncoding=THREE.sRGBEncoding;
    r.setPixelRatio(Math.min(devicePixelRatio,1.75));
    r.shadowMap.enabled=true;r.shadowMap.type=THREE.PCFSoftShadowMap;
    container.append(r.domElement);
    this.controls=new THREE.OrbitControls(this.camera,r.domElement);
    Object.assign(this.controls,{enableDamping:true,dampingFactor:.11,minDistance:200,maxDistance:5200,maxPolarAngle:Math.PI*.497});
    this.controls.addEventListener('change',()=>{this.dirty=true;});
    this.controls.addEventListener('start',()=>{
      this.transition=null;this.tracking=false;
      document.getElementById('camera').value='free';
    });
    this.scene.add(new THREE.HemisphereLight(0xfff8ec,0x617190,.59));
    const key=new THREE.DirectionalLight(0xfff1db,1.55);
    key.position.set(650,-950,1340);key.castShadow=true;
    Object.assign(key.shadow.camera,{near:40,far:4000,left:-1070,right:1070,top:1070,bottom:-1070});
    key.shadow.mapSize.set(2048,2048);key.shadow.bias=-.00023;key.shadow.normalBias=1.2;
    this.scene.add(key);
    const rim=new THREE.DirectionalLight(0xc3dcff,1.65);
    rim.position.set(-600,780,900);this.scene.add(rim);
    const fill=new THREE.DirectionalLight(0xe0f2ff,.6);
    fill.position.set(-1100,-700,400);this.scene.add(fill);
    this.floor=new THREE.Group();this.scene.add(this.floor);
    const ground=new THREE.Mesh(new THREE.PlaneGeometry(40000,40000),
      new THREE.MeshStandardMaterial({color:0x0b0e14,roughness:.91,metalness:.24}));
    ground.receiveShadow=true;ground.position.z=-.7;this.scene.add(ground);
    const grid=new THREE.GridHelper(7000,70,0x728099,0x617184);
    grid.rotation.x=Math.PI/2;
    grid.material.transparent=true;grid.material.opacity=.53;
    this.floor.add(grid);
    for(const radius of [175,198,500,780]) {
      const ring=new THREE.Mesh(new THREE.RingGeometry(radius,radius+(radius===198?2.3:1.2),192),
        new THREE.MeshBasicMaterial({color:radius===198?0xffbd48:0xcad9ea,transparent:true,opacity:radius===198?.64:.33}));
      ring.position.z=.6;this.floor.add(ring);
    }
    const ticks=[];
    for(let a=0;a<360;a+=3) for(const radius of [186,a%15?193:203])
      ticks.push(new V(Math.cos(a*SixAxis.rad)*radius,Math.sin(a*SixAxis.rad)*radius,1));
    this.floor.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(ticks),new THREE.LineBasicMaterial({color:0xbac8d4,transparent:true,opacity:.8})));
    const shade=document.createElement('canvas');shade.width=shade.height=128;
    const ctx=shade.getContext('2d'), grad=ctx.createRadialGradient(64,64,24,64,64,64);
    grad.addColorStop(0,'rgba(2,4,8,.92)');grad.addColorStop(1,'rgba(2,4,8,0)');
    ctx.fillStyle=grad;ctx.fillRect(0,0,128,128);
    const ao=new THREE.Mesh(new THREE.PlaneGeometry(510,510),new THREE.MeshBasicMaterial({map:new THREE.CanvasTexture(shade),transparent:true,depthWrite:false}));
    ao.position.z=.45;this.scene.add(ao);
    this.axes=Array.from({length:7},()=>new THREE.AxesHelper(86));
    this.scene.add(...this.axes);
    this.axes.forEach(m=>m.visible=false);
    this.focus=new THREE.Group();
    const halo=new THREE.Mesh(new THREE.TorusGeometry(102,1.8,8,80),
      new THREE.MeshBasicMaterial({color:0xffcc5d,depthTest:false,transparent:true,opacity:.74}));
    this.focus.add(halo);
    this.focus.add(new THREE.ArrowHelper(new V(0,0,1),new V(0,0,-151),316,0xffc341,22,12));
    this.scene.add(this.focus);this.focus.visible=false;
    this.centers=new THREE.Group();
    for(let i=0;i<7;i++){
      const color=i===6?0x38f5ff:0xffef77;
      const marker=new THREE.Mesh(new THREE.SphereGeometry(i===6?12:9,18,12),
        new THREE.MeshBasicMaterial({color,transparent:true,depthTest:false,depthWrite:false}));
      const outline=new THREE.Mesh(marker.geometry,new THREE.MeshBasicMaterial({
        color:0x101526,fog:false,transparent:true,depthTest:false,depthWrite:false
      }));
      outline.scale.setScalar(1.42);outline.renderOrder=9;
      const arrow=new THREE.ArrowHelper(new V(0,0,-1),new V(),90,color,18,11);
      for(const obj of [marker,arrow.line,arrow.cone]){
        obj.renderOrder=10;obj.material.transparent=true;obj.material.depthTest=false;obj.material.depthWrite=false;obj.material.fog=false;
      }
      marker.add(arrow,outline);this.centers.add(marker);
    }
    this.scene.add(this.centers);this.centers.visible=false;
    this.markers=['A','B'].map((id,i)=>{
      const g=new THREE.Group(), color=i?0x62b9ff:0x5ef2c9;
      const pin=new THREE.Mesh(new THREE.SphereGeometry(7,18,12),new THREE.MeshBasicMaterial({color}));
      g.add(pin);
      for(const radius of [15,24]){
        const ring=new THREE.Mesh(new THREE.TorusGeometry(radius,1.6,8,56),
          new THREE.MeshBasicMaterial({color,transparent:true,opacity:radius===15?1:.48}));
        g.add(ring);
      }
      const line=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineDashedMaterial({color,dashSize:8,gapSize:8,transparent:true,opacity:.52}));
      this.scene.add(line,g);
      return {g,line,tag:document.getElementById('mark'+id)};
    });
    this.trace=new THREE.Group();this.scene.add(this.trace);
    this.showGhost=false;this.showReach=false;
    this.build(arm);
    this.compass=document.querySelector('#compass');
    this.resize=new ResizeObserver(()=>this.fit());
    this.resize.observe(container);
    this.fit();
    // Only fire a pick when a click wasn't an orbit gesture.
    let down;
    r.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY]});
    r.domElement.addEventListener('pointerup',e=>{
      if (!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>4)return;
      const rect=r.domElement.getBoundingClientRect(), ray=new THREE.Raycaster();
      ray.setFromCamera({x:(e.clientX-rect.left)/rect.width*2-1,y:1-(e.clientY-rect.top)/rect.height*2},this.camera);
      let pick=ray.intersectObject(this.robot.root,true)[0]?.object;
      while(pick && pick.userData.joint===undefined)pick=pick.parent;
      if(pick)select(pick.userData.joint);
    });
  }
  disposeTree(root) {
    root.traverse(node=>{
      node.geometry?.dispose();
      if(node.material){node.material.map?.dispose();node.material.dispose();}
    });
    root.removeFromParent ? root.removeFromParent() : root.parent?.remove(root);
  }
  build(arm) {
    if(this.robot) {
      for(const item of [this.robot,...this.ghosts])this.disposeTree(item.root);
      this.disposeTree(this.reach);
    }
    this.arm=arm;
    this.robot=new ArmAssembly(this.scene,arm);
    this.ghosts=[0,1].map(()=>new ArmAssembly(this.scene,arm,true));
    this.ghosts.forEach(g=>g.root.visible=false);
    const [d,a,l]=arm.dim;
    this.reach=new THREE.Mesh(new THREE.SphereGeometry(a+l,36,22,0,Math.PI*2,0,Math.acos(-Math.min(1,d/(a+l)))),
      new THREE.MeshBasicMaterial({color:0x61cfff,wireframe:true,transparent:true,opacity:.095,depthWrite:false}));
    this.reach.rotation.x=Math.PI/2;this.reach.position.z=d;this.reach.visible=this.showReach;
    this.scene.add(this.reach);
    this.fit();
  }
  fit() {
    const w=this.container.clientWidth,h=this.container.clientHeight;
    if(!w||!h)return;
    this.renderer.setSize(w,h,false);this.camera.aspect=w/h;this.camera.updateProjectionMatrix();
    this.cameraPreset(document.getElementById('camera').value,true);
  }
  cameraPreset(key,instant=false) {
    const V=THREE.Vector3;
    const [h,a,l,d]=this.arm.dim;
    if(key==='free') {this.dirty=true;return;}
    const dir={iso:[.83,-1.6,.8],top:[0,-.001,1],front:[0,-1,.037],side:[1,0,.035],tcp:[.62,-1,.55]}[key];
    const target=key==='tcp'&&this.tcp ? this.tcp.clone() : new V((l+d)*.39,0,(h+a)*.5);
    const distance=key==='tcp'?565:Math.max((h+a)*2.28,(a+l+d)*1.79/this.camera.aspect);
    const pos=new V(...dir).normalize().multiplyScalar(distance).add(target);
    this.tracking=key==='tcp';
    if(instant) {
      this.transition=null;this.camera.position.copy(pos);this.controls.target.copy(target);this.controls.update();
    } else {
      this.transition={from:this.camera.position.clone(),to:pos,a:this.controls.target.clone(),b:target,start:performance.now()};
    }
    this.dirty=true;
  }
  layer(key,on) {
    if(key==='grid') this.floor.visible=on;
    if(key==='axes') this.axes.forEach(m=>m.visible=on);
    if(key==='reach')this.reach.visible=this.showReach=on;
    if(key==='ghost') {this.showGhost=on;this.ghosts.forEach(g=>g.root.visible=on&&!!this.plan);}
    if(key==='path'){this.hidePath=!on;this.showPlan(this.plan);}
    this.dirty=true;
  }
  showPlan(plan) {
    this.plan=plan;
    for(const child of [...this.trace.children])this.disposeTree(child);
    this.done=null;
    this.markers.forEach(({g,line,tag},i)=>{
      const visible=!!plan&&!this.hidePath;
      g.visible=line.visible=visible;
      tag.hidden=!visible;
      this.ghosts[i].root.visible=!!plan&&this.showGhost;
      if(!plan)return;
      const frame=i?plan.frames.at(-1):plan.frames[plan.split];
      this.ghosts[i].update(this.arm.computeFK(frame.q));
      const v=g.position.copy(frame.tcp),foot=v.clone();foot.z=1;
      line.geometry.dispose();
      line.geometry=new THREE.BufferGeometry().setFromPoints([v,foot]);
      line.computeLineDistances();
    });
    if(plan && !this.hidePath && plan.length>.01) {
      const points=plan.frames.slice(plan.split).map(f=>new THREE.Vector3().copy(f.tcp));
      const curve=new THREE.CatmullRomCurve3(points);
      const geom=new THREE.TubeGeometry(curve,160,2.35,6,false);
      this.trace.add(new THREE.Mesh(geom,new THREE.MeshBasicMaterial({color:0x63dbff,transparent:true,opacity:1})));
      this.done=new THREE.Mesh(new THREE.TubeGeometry(curve,160,3,6,false),new THREE.MeshBasicMaterial({color:0x53efc4}));
      this.trace.add(this.done);
      if(plan.deviation>.5) {
        const chord=new THREE.Line(new THREE.BufferGeometry().setFromPoints([points[0],points.at(-1)]),
          new THREE.LineDashedMaterial({dashSize:9,gapSize:6,color:0xd4e5ef,transparent:true,opacity:.61}));
        chord.computeLineDistances(); this.trace.add(chord);
      }
    }
    this.dirty=true;
  }
  compare(other) {
    if (this.alternative) {this.disposeTree(this.alternative);this.alternative=null;}
    if (other) {
      const vertices=other.frames.slice(other.split).map(f=>new THREE.Vector3().copy(f.tcp));
      const curve=new THREE.CatmullRomCurve3(vertices);
      this.alternative=new THREE.Mesh(new THREE.TubeGeometry(curve,160,2.7,6,false),
        new THREE.MeshBasicMaterial({color:0xffaf26,fog:false,transparent:true,opacity:.96}));
      this.scene.add(this.alternative);
    }
    this.dirty=true;
  }
  weights(visible) {
    this.centers.visible=visible;
    if(visible){
      const {links,payload,gravity}=this.arm.dynamics.model;
      this.centers.children.forEach((marker,i)=>{
        const link=links[i],axis=this.axes[Math.min(i+1,6)],mass=link?link.mass:payload;
        marker.visible=mass>0;
        marker.position.fromArray(link?link.com:[0,0,0]).multiplyScalar(1000)
          .applyQuaternion(axis.quaternion).add(axis.position);
        const arrow=marker.children[0];
        arrow.visible=gravity>0;
        arrow.setLength(Math.min(250,40+mass*gravity*.75),16,10);
      });
    }
    this.dirty=true;
  }
  pose(fk,focus,progress=0) {
    this.robot.update(fk);
    this.tcp=this.robot.tip.getWorldPosition(new THREE.Vector3());
    if(this.done)this.done.geometry.setDrawRange(0,36*Math.round(160*Math.max(0,Math.min(1,progress))));
    this.axes.forEach((m,i)=>{
      const matrix=new THREE.Matrix4().set(...fk.cumulative[i].flat());
      m.position.setFromMatrixPosition(matrix);m.quaternion.setFromRotationMatrix(matrix);
    });
    if(this.centers.visible)this.weights(true);
    this.focus.visible=focus!==null;
    if(this.focus.visible) {
      const axis=this.axes[focus];
      this.focus.position.copy(this.axes[[0,1,2,4,4,5][focus]].position);
      this.focus.quaternion.copy(axis.quaternion);
      this.focus.scale.setScalar([1.25,1.23,1,.79,.7,.52][focus]);
    }
    this.dirty=true;
  }
  draw(now) {
    const motion=this.transition;
    if(motion) {
      const t=Math.min(1,(now-motion.start)/550),p=t*t*(3-2*t);
      this.camera.position.lerpVectors(motion.from,motion.to,p);
      this.controls.target.lerpVectors(motion.a,motion.b,p);
      if(t===1)this.transition=null;
    } else if(this.tracking&&this.tcp) {
      this.camera.position.add(this.tcp.clone().sub(this.controls.target));
      this.controls.target.copy(this.tcp);
    }
    this.controls.update();
    if(!this.dirty)return;
    this.renderer.render(this.scene,this.camera);
    this.markers.forEach(({g,tag},i)=>{
      if(tag.hidden)return;
      const p=g.position.clone().project(this.camera);
      const coincide=this.plan&&SixAxis.distance(this.plan.A,this.plan.B)<40;
      const w=this.container.clientWidth,h=this.container.clientHeight;
      tag.style.visibility=Math.abs(p.z)>1||Math.abs(p.x)>1||Math.abs(p.y)>1?'hidden':'visible';
      const x=(1+p.x)*w/2, y=(1-p.y)*h/2;
      const offset=i?(x>w-41&&!coincide?-35:11):(x<40?11:-37);
      tag.style.transform='translate('+Math.max(3,Math.min(w-29,x+offset))+'px,'+
        Math.min(h-30,y+(coincide?14:12))+'px)';
    });
    const inv=this.camera.quaternion.clone().invert();
    const ctx=this.compass.getContext('2d');ctx.clearRect(0,0,180,180);
    ctx.lineWidth=4;ctx.font='bold 22px Arial';ctx.textAlign='center';ctx.textBaseline='middle';
    ['#ff7272','#66dfac','#75b5ff'].forEach((color,i)=>{
      const v=new THREE.Vector3().setComponent(i,1).applyQuaternion(inv);
      ctx.strokeStyle=ctx.fillStyle=color;ctx.beginPath();ctx.moveTo(90,90);
      ctx.lineTo(90+51*v.x,90-51*v.y);ctx.stroke();
      ctx.fillText('XYZ'[i],90+68*v.x,90-68*v.y);
    });
    this.dirty=false;
  }
}
