const $=id=>document.getElementById(id);
const all=sel=>[...document.querySelectorAll(sel)];
const drawings={
 torque:'M19 8a8 8 0 1 0 1 7M19 3v5h-5M12 10a2 2 0 1 0 0 4 2 2 0 1 0 0-4M14 12h8',
 cube:'M12 2 2.8 7v10l9.2 5 9.2-5V7L12 2Zm0 20V12L3 7m9 5 9-5M7.5 4.5l9.2 5',
 fx:'M3 16h4l3 5 5-17h7M15 13l6 6m0-6-6 6',
 chart:'M3 3v18h18M6 15l5-6 4 4 6-8',
 code:'M7 6l-6 6 6 6M17 6l6 6-6 6M14 3l-4 18',
 book:'M12 21c-3-3-7-3-10-3V4c3 0 7 0 10 3 3-3 7-3 10-3v14c-3 0-7 0-10 3Zm0-14v14',
 gear:'M10 2h4l.6 2.5 2 .9L19 4l2 3-1 2.3.6 1.2L23 11v3l-2.6.6-.9 1.7 1.1 2.2-2.4 2.2-2.5-1.1-1.3.6L14 22h-4l-.6-2.1-2-.7-2 1.1-2.3-2.6 1.2-2.3-.6-1.3L1 14v-4l2.5-.5.9-1.9L3 5.5 5.8 3l2 1.4 1.5-.5L10 2ZM16 12a4 4 0 1 1-8 0 4 4 0 0 1 8 0',
 home:'M2 11 12 3l10 8M5 9v12h5v-7h4v7h5V9',
 sliders:'M3 6h7m4 0h7M3 12h2m4 0h12M3 18h10m4 0h4M10 4v4m-2 2v4m8 2v4',
 target:'M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0Zm-5 0a4 4 0 1 1-8 0 4 4 0 0 1 8 0Zm-4-2V1m0 22v-3',
 route:'M7 18a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0Zm15-12a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0ZM7 18h9a3 3 0 0 0 0-6H8a3 3 0 0 1 0-6h9',
 down:'M6 9l6 6 6-6',expand:'M3 9V3h6M15 3h6v6m0 6v6h-6m-6 0H3v-6',
 fit:'M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5m11-3a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
 layers:'m2 8 10-5 10 5-10 5L2 8Zm0 5 10 5 10-5M2 17l10 5 10-5',
 axis:'M5 3v16h16M5 19l13-13m-5 0h5v5',
 bulb:'M9 18v-2c0-2-4-3-4-8a7 7 0 1 1 14 0c0 5-4 6-4 8v2zm1 3h4',
 play:'M6 4l14 8-14 8z',pause:'M6 5h4v14H6zM14 5h4v14h-4z',
 prev:'M5 5v14M19 5 8 12l11 7z',next:'M19 5v14M5 5l11 7-11 7z',
 back:'M3 5v6h6M4 10a8.4 8.4 0 1 1 2 8',
 loop:'M3 11V9a3 3 0 0 1 3-3h14l-3-3m3 3-3 3M21 13v2a3 3 0 0 1-3 3H4l3 3m-3-3 3-3',
 close:'M5 5l14 14m0-14L5 19'
};
const icon=key=>'<svg class="ico" viewBox="0 0 24 24" aria-hidden="true"><path d="'+drawings[key]+'"/></svg>';
const fmt=(v,n=1)=>(Math.abs(v)<.5*10**-n?0:v).toFixed(n);
const deg=v=>v/SixAxis.rad;
function options(map){return Object.entries(map).map(([v,name])=>'<option value="'+v+'">'+name+'</option>').join('');}
function range(el,v) {
  el.value=v;
  el.style.setProperty('--value',100*(+el.value-el.min)/(el.max-el.min)+'%');
}
function toast(text) {
  $('toast').textContent=text;$('toast').hidden=false;
  clearTimeout(toast.timer);toast.timer=setTimeout(()=>$('toast').hidden=true,2700);
}
const tips=[
 'Taban, kolu dikey eksende döndürür. X ve Y değişirken Z sabit kalır.',
 'Omuz, üst kolu kaldırır. Açıyı değiştirirken takımın yüksekliğini izle.',
 'Dirsek açısı, omuz ile bilek arasındaki mesafeyi belirler.',
 'Ön kol kendi ekseninde döner. Bilek eğikse takım ucu bir yay çizer.',
 'Bilek, takımın yaklaşma açısını ayarlar. Sıfırda J4 ve J6 aynı eksene gelir.',
 'Flanşı döndür. Takımın yönelimi değişir, uç noktasının X, Y ve Z değerleri sabit kalır.'
];

class Lab {
  constructor() {
    this.arm=new SixAxis();
    this.panel='sim';this.selected=1;this.focus=false;
    this.loop=false;this.time=0;this.charts=[];this.tab='dh';
    this.playing=false;this.hardware=SixExport.defaults();
    this.torquePanel=new TorquePanel(this);
    all('[data-icon]').forEach(el=>el.outerHTML=icon(el.dataset.icon));
    this.cell=new Workcell($('viewport'),this.arm,i=>this.pick(i));
    this.setup();
    this.preset('transfer');
    // The first view is A. Home and rewind always expose the full approach.
    if(this.plan)this.seek(this.plan.lead);
    this.pick(1,false);
    this.last=performance.now();
    requestAnimationFrame(t=>this.tick(t));
  }
  setup() {
    $('preset').innerHTML=options(Object.fromEntries(Object.entries(SixAxis.presets).map(([id,p])=>[id,p[0]])))+'<option value="custom" disabled>Özel hareket</option>';
    $('mode').innerHTML=options(SixAxis.modes);
    $('joint-list').innerHTML=SixAxis.names.map((name,i)=>{
      const p=this.arm.dh[i];
      const attrs='min="'+p.minDeg+'" max="'+p.maxDeg+'" step="0.1" aria-label="J'+(i+1)+' '+name;
      return '<div class="joint"><button title="Dönme eksenini göster"><b>J'+(i+1)+'</b>'+name+'</button>'+
        '<label><input type="number" '+attrs+' açısı" required></label><input type="range" '+attrs+' sürgüsü"></div>';
    }).join('');
    this.rows=all('.joint').map((row,i)=>{
      const [field,slider]=row.querySelectorAll('input');
      row.querySelector('button').onclick=()=>this.pick(i);
      const jog=el=>{
        this.pause();this.stopDemo();
        if(!el.checkValidity()){el.reportValidity();el.value=fmt(deg(this.q[i]));return;}
        this.pick(i);const q=[...this.q];q[i]=+el.value*SixAxis.rad;
        this.manual(q);
      };
      slider.oninput=()=>jog(slider);
      field.onfocus=()=>this.pause();
      field.onchange=()=>jog(field);
      field.onkeydown=e=>{if(e.key==='Enter')field.blur();};
      return {row,slider,field};
    });
    $('points').innerHTML=['A','B'].map((point,i)=>'<div class="point"><h3><b class="'+point.toLowerCase()+'">'+point+'</b>'+
      (i?'Bitiş':'Başlangıç')+'<button type="button" class="small goto">Konuma git</button></h3><div class="fields">'+
      ['X (mm)','Y (mm)','Z (mm)','Roll (°)','Pitch (°)','Yaw (°)'].map((label,j)=>
        '<label>'+label+'<input required type="number" step="any" aria-label="'+point+' '+label+'" min="-'+(j<3?5000:360)+'" max="'+(j<3?5000:360)+'"></label>').join('')+'</div></div>').join('');
    this.inputs=all('.fields input');
    all('.goto').forEach((btn,i)=>btn.onclick=()=>this.go(i));
    all('[data-save]').forEach(btn=>btn.onclick=()=>{
      const i=+btn.dataset.save,p=this.arm.computeFK(this.q).tcp;
      [...SixAxis.xyz(p),p.rollDeg,p.pitchDeg,p.yawDeg].forEach((v,j)=>this.inputs[6*i+j].value=fmt(v,8));
      this.branch=null;
      if(this.replan()){this.go(i);toast((i?'B':'A')+' noktası kaydedildi.');}else this.side('targets');
    });
    $('target-form').oninput=()=>{this.branch=null;this.invalidate('Hedefler değişti. Yolu yeniden hesapla.');};
    $('target-form').onsubmit=e=>{e.preventDefault();if(this.replan())toast('Hareket doğrulandı.');};
    $('preset').onchange=e=>this.preset(e.target.value);
    $('home').onclick=()=>this.home();
    $('restart').onclick=()=>this.home();
    $('markA').onclick=()=>this.go(0);$('markB').onclick=()=>this.go(1);
    $('play').onclick=()=>this.togglePlay();
    $('prev').onclick=()=>this.step(-1);$('next').onclick=()=>this.step(1);
    $('timeline').oninput=e=>{this.pause();this.seek(+e.target.value);};
    $('loop').onclick=()=>{
      this.loop=!this.loop;$('loop').classList.toggle('active',this.loop);
      $('loop').setAttribute('aria-pressed',String(this.loop));toast(this.loop?'A ↔ B döngüsü açık':'Döngü kapalı');
    };
    $('try').onclick=()=>this.demoJoint();
    $('camera').onchange=()=>this.cell.cameraPreset($('camera').value);
    $('fit').onclick=()=>{$('camera').value='iso';this.cell.cameraPreset('iso');};
    $('focus').onclick=()=>this.pick(this.selected,!this.focus);
    $('layers').onclick=()=>{$('layer-menu').hidden=!$('layer-menu').hidden;};
    document.addEventListener('pointerdown',e=>{if(!e.target.closest('#layer-menu,#layers'))$('layer-menu').hidden=true;});
    all('[data-layer]').forEach(el=>el.onchange=()=>this.cell.layer(el.dataset.layer,el.checked));
    $('fullscreen').onclick=async()=>{
      try{if(document.fullscreenElement)await document.exitFullscreen();else await $('studio').requestFullscreen();}
      catch{toast('Tam ekran bu ortamda desteklenmiyor.');}
    };
    all('[data-side]').forEach(b=>b.onclick=()=>this.side(b.dataset.side));
    all('[data-panel]').forEach(b=>b.onclick=()=>this.open(b.dataset.panel));
    $('close').onclick=()=>this.open('sim');
    $('lessons').onclick=()=>this.open('lessons');
    $('settings').onclick=()=>this.open('settings');
    document.addEventListener('keydown',e=>{
      if(e.key==='Escape'){this.open('sim');$('layer-menu').hidden=true;}
      if(e.target.matches('input,select,textarea,a')||(e.target.matches('button')&&e.code==='Space'&&e.target.matches(':focus-visible'))||e.altKey||e.ctrlKey||e.metaKey)return;
      if(e.code==='Space'){e.preventDefault();this.togglePlay();}
      if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();this.step(e.key==='ArrowLeft'?-1:1);}
      if(/^[1-6]$/.test(e.key))this.pick(+e.key-1);
    });
  }
  side(key) {
    all('[data-side]').forEach(btn=>btn.classList.toggle('active',btn.dataset.side===key));
    $('joints').hidden=key!=='joints';$('targets').hidden=key!=='targets';
  }
  pick(i,focus=true) {
    const changed=this.selected!==i;
    this.selected=i;this.focus=focus;
    this.rows.forEach(({row},j)=>row.classList.toggle('selected',i===j));
    $('focus').classList.toggle('active',focus);
    $('tip-title').textContent='J'+(i+1)+' · '+SixAxis.names[i];
    $('tip-body').textContent=tips[i];
    if(this.q)this.cell.pose(this.arm.computeFK(this.q),focus?i:null,this.progress());
    if(changed&&this.panel==='torque'&&this.plan)this.torquePanel.select();
  }
  preset(key) {
    const [,a,b,mode,duration]=SixAxis.presets[key];
    this.inputs.forEach((el,i)=>el.value=[...a,...b][i]);
    $('seconds').value=duration;$('mode').value=mode;
    this.branch=null;this.replan(key);
  }
  inputsPlan() {
    const values=this.inputs.map(el=>el.valueAsNumber);
    return [values.slice(0,6),values.slice(6),$('mode').value,$('seconds').valueAsNumber,this.branch];
  }
  invalidate(message) {
    this.pause();this.stopDemo();this.plan=null;this.cell.compare(null);
    $('warning').hidden=false;$('warning').textContent=message;$('singular').hidden=true;
    $('path-summary').textContent='';
    this.cell.showPlan(null);this.enabled(false);
    $('clock').textContent='—';range($('timeline'),0);
    this.renderPanel();
  }
  enabled(on) {
    for(const el of ['play','next','prev','loop','timeline'])$(el).disabled=!on;
    all('.goto').forEach(el=>el.disabled=!on);
  }
  replan(key='custom') {
    this.pause();this.stopDemo();
    $('preset').value=key;
    try { this.plan=this.arm.plan(...this.inputsPlan()); }
    catch(e) {this.invalidate(e.message);return false;}
    const p=this.plan;
    this.enabled(true);
    $('warning').hidden=true;
    $('timeline').max=p.duration;
    $('tick').style.left=(p.lead/p.duration*100)+'%';
    $('path-summary').textContent='A → B uzunluğu '+fmt(p.length,2)+' mm. Düz çizgiden en büyük sapma '+fmt(p.deviation,3)+' mm.';
    this.cell.showPlan(p);
    this.seek(p.lead);this.renderPanel();return true;
  }
  manual(q) {
    this.isManual=true;this.setState(q,0);
    $('clock').textContent='Elle kontrol';
  }
  setState(q,speed,velocity=this.arm.zero,acceleration=this.arm.zero) {
    this.q=q;this.velocity=velocity;this.acceleration=acceleration;this.speed=speed;
    this.fk=this.arm.computeFK(q);this.jac=this.arm.computeJacobian(q);
    this.cell.pose(this.fk,this.focus?this.selected:null,this.isManual?0:this.progress());
    this.rows.forEach(({field,slider},i)=>{
      if(document.activeElement!==field||this.playing||this.demo)field.value=fmt(deg(q[i]));
      range(slider,deg(q[i]));
    });
    for(const axis of ['x','y','z'])$(axis).textContent=fmt(this.fk.tcp[axis]);
    const s=this.jac.singularities;
    $('singular').hidden=!this.plan||(!s.wrist&&!s.elbow&&!s.shoulder);
    $('singular').textContent=s.wrist?'Bilek tekilliği yakınında · J4 ve J6':s.elbow?'Dirsek erişim sınırında':'Omuz tekilliği yakınında';
    if(this.isManual&&this.plan){
      $('warning').hidden=!this.fk.cumulative.some(t=>t[2][3]<-.001);
      $('warning').textContent='Kol zeminin altında. Hedef kaydetmeden önce açıyı düzelt.';
    }
    this.updatePanel();
  }
  progress(){return this.plan?(this.time-this.plan.lead)/this.plan.seconds:0;}
  seek(t) {
    if(!this.plan)return;
    this.stopDemo();this.isManual=false;$('warning').hidden=true;
    this.time=Math.min(this.plan.duration,Math.max(0,t));
    const f=this.arm.sample(this.plan,this.time);
    this.setState(f.q,f.speed,this.reverse?f.velocity.map(x=>-x):f.velocity,f.acceleration);
    range($('timeline'),this.time);
    $('clock').textContent=fmt(this.time,2)+' / '+fmt(this.plan.duration,1)+' s';
  }
  home(){this.pause();this.stopDemo();if(this.plan)this.seek(0);else this.manual([...this.arm.zero]);}
  go(i){this.pause();if(this.plan)this.seek(i?this.plan.duration:this.plan.lead);}
  step(sign){this.pause();this.seek(this.time+.05*sign);}
  pause(){
    this.reverse=false;this.playing=false;
    $('play').innerHTML=icon('play')+'Oynat';
  }
  togglePlay(){
    if(!this.plan)return;
    if(this.playing){this.pause();return;}
    this.stopDemo();this.pick(this.selected,false);
    if(this.isManual||this.time>=this.plan.duration-.00001)this.seek(0);
    this.playing=true;this.last=performance.now();
    $('play').innerHTML=icon('pause')+'Duraklat';
  }
  stopDemo(){
    this.demo=null;$('try').innerHTML='Dene'+icon('play');
  }
  demoJoint() {
    if(this.demo){this.stopDemo();return;}
    this.pause();this.pick(this.selected);
    const i=this.selected,p=this.arm.dh[i],v=deg(this.q[i]);
    let delta=(i===5?65:22)*(p.maxDeg-v<30?-1:1);
    const valid=d=>{const pos=[...this.q];pos[i]+=d*SixAxis.rad;try{this.arm.check(pos);return true;}catch{return false;}};
    if(!valid(delta))delta=-delta;
    if(!valid(delta)){toast('Önce Home konumuna dön.');return;}
    this.demo={i,delta,resume:!this.isManual&&!!this.plan,start:[...this.q],t:performance.now()};
    $('try').textContent='Durdur';
  }
  tick(now) {
    const dt=Math.max(0,Math.min(.1,(now-this.last)/1000));this.last=now;
    if(this.demo) {
      const {t,start,i,delta}=this.demo;
      const u=Math.min(1,Math.max(0,(now-t)/3000));
      const q=[...start];q[i]+=delta*SixAxis.rad*Math.sin(Math.PI*u)**2;
      if(u===1){const resume=this.demo.resume;this.stopDemo();if(resume)this.seek(this.time);else this.manual(start);}
      else this.manual(q);
    } else if(this.playing && this.plan) {
      const end=this.plan.duration,lo=this.plan.lead;
      let next=this.time+dt*Number($('speed').value)*(this.reverse?-1:1);
      if(next>=end || (this.reverse&&next<=lo)) {
        next=this.reverse?lo:end;
        if(this.loop)this.reverse=!this.reverse;
        else this.pause();
      }
      this.seek(next);
    }
    this.cell.draw(now);
    requestAnimationFrame(t=>this.tick(t));
  }
  open(panel) {
    this.panel=panel;
    const inspecting=panel!=='sim';
    document.body.classList.toggle('inspect',inspecting);
    $('drawer').hidden=!inspecting;
    $('drawer-title').textContent=({calc:'Hesaplar',torque:'Tork ve motorlar',graphs:'Hareket grafikleri',code:'Kod üretici',settings:'Robot ayarları',lessons:'Ders rehberi'})[panel]||'';
    all('[data-panel]').forEach(b=>b.classList.toggle('active',b.dataset.panel===panel));
    for(const k of ['lessons','settings'])$(k).classList.toggle('active',panel===k);
    this.renderPanel();
    $('drawer').scrollTop=0;
    if(inspecting&&innerWidth<=760)$('drawer').scrollIntoView({block:'nearest'});
  }
  renderPanel() {
    this.cell.weights(false);
    $('tip-title').textContent='J'+(this.selected+1)+' · '+SixAxis.names[this.selected];
    $('tip-body').textContent=tips[this.selected];
    this.cell.compare(null);this.charts.forEach(c=>c.destroy());this.charts=[];
    const body=$('drawer-body');body.replaceChildren();
    if(this.panel==='sim')return;
    if(!this.plan&&!['settings','lessons'].includes(this.panel)) {
      body.innerHTML='<p>Önce hedefleri ve robot ölçülerini doğrula. Geçersiz bir hareket dışa aktarılamaz.</p><button id="fix">Hedefleri düzenle</button>';
      $('fix').onclick=()=>{this.open('sim');this.side('targets');};return;
    }
    if(this.panel==='calc')this.calcPanel(body);
    if(this.panel==='torque')this.torquePanel.mount(body);
    if(this.panel==='graphs')this.graphPanel(body);
    if(this.panel==='settings')this.settingsPanel(body);
    if(this.panel==='lessons')this.lessonPanel(body);
    if(this.panel==='code')this.codePanel(body);
    this.updatePanel(true);
  }
  settingsPanel(body) {
    body.innerHTML='<form id="measurements" class="card"><h2>Bağlantı ölçüleri · mm</h2>'+
      ['Taban yüksekliği d₁','Üst kol a₂','Ön kol d₄','Takım d₆'].map((s,i)=>
      '<label class="param">'+s+'<input required type="number" min="'+[260,250,240,90][i]+'" max="'+[650,700,700,300][i]+'" step="0.1" value="'+this.arm.dim[i]+'"></label>').join('')+
      '<p>Home konumunda tüm motor açıları sıfırdır. Omuz dik durduğu için DH hesabında θ₂ = q₂ + 90° kullanılır.</p>'+
      '<button class="primary">Ölçüleri uygula</button></form><button id="defaults">Standart ölçülere dön</button>'+
      '<div class="card"><h2>Klavye ve fare</h2><p>Modeli döndürmek için sürükle, yakınlaşmak için kaydır. Bir parçayı seç veya 1–6 tuşlarını kullan. Boşluk oynatır ve duraklatır. Oklar 0,05 saniyelik adım atar.</p></div>'+
      '<a href="klasik.html">3, 4 ve 5 eksen · Klasik ekran ↗</a><p>Klasik ekranın hesapları bu sürümde yenilenmedi.</p>';
    const apply=dim=>{
      const {model,defaults}=this.arm.dynamics;
      this.arm=new SixAxis(dim);
      this.arm.dynamics.configure({...model,links:model.links.map((l,i)=>({
        ...l,com:l.com.every((x,j)=>x===defaults.links[i].com[j])?this.arm.dynamics.defaults.links[i].com:l.com
      }))});
      this.cell.build(this.arm);
      this.branch=null;this.homeAfterBuild();
      if(!this.replan($('preset').value)) {this.open('sim');this.side('targets');}
      else toast('Ölçüler ve yol güncellendi.');
    };
    $('measurements').onsubmit=e=>{e.preventDefault();apply(all('#measurements input').map(el=>el.valueAsNumber));};
    $('defaults').onclick=()=>apply(new SixAxis().dim);
  }
  homeAfterBuild() {
    this.pause();this.stopDemo();this.manual([...this.arm.zero]);
    $('camera').value='iso';
  }
  calcPanel(body) {
    const tabs={dh:'DH',ik:'Ters çözüm',jac:'Jakoben',dyn:'Yükler'};
    body.innerHTML='<div class="segment">'+Object.entries(tabs).map(([id,t])=>'<button class="'+(this.tab===id?'active':'')+'" data-tab="'+id+'">'+t+'</button>').join('')+'</div><div id="calc-content"></div><button id="report">Hesap raporunu indir</button>';
    all('[data-tab]').forEach(b=>b.onclick=()=>{this.tab=b.dataset.tab;this.renderPanel();});
    $('report').onclick=()=>{
      const p=this.plan;
      const lines=['6 eksenli robot kolu','d1, a2, d4, d6 (mm) = '+this.arm.dim.join(', '),'θ₂ = q₂ + 90°',
        'A (mm, °) = '+p.a.join(', '),'B (mm, °) = '+p.b.join(', '),
        'A çözümü #'+(p.start.index+1),'Profil = '+SixAxis.modes[p.mode],
        'HOME → A (s) = '+p.lead,'A → B (s) = '+p.seconds,
        'Yol uzunluğu (mm) = '+fmt(p.length,4),'Doğrudan en büyük sapma (mm) = '+fmt(p.deviation,5),
        't(s)\tJ1(°)\tJ2(°)\tJ3(°)\tJ4(°)\tJ5(°)\tJ6(°)\tX(mm)\tY(mm)\tZ(mm)\tv(mm/s)\tw'];
      p.frames.forEach(f=>lines.push([f.t,...f.q.map(deg),...SixAxis.xyz(f.tcp),f.speed,f.w].map(v=>fmt(v,6)).join('\t')));
      this.download('hareket-raporu.txt',lines.join('\n'));
    };
    if(this.tab!=='ik')return;
    const {ik,index}=this.plan.start;
    $('calc-content').innerHTML='<h2>A noktası · 8 çözüm dalı</h2><p>Omuz, dirsek ve bilek için ikişer olasılık var. Tekilliklerde bazı çözümler çakışır. Bir dal seçip kolun aynı noktaya farklı biçimde nasıl ulaştığını gözle.</p>'+
      ik.solutions.map((s,i)=>'<button class="branch '+(index===i?'selected':'')+'" data-branch="'+i+'" '+(!s.withinLimits?'disabled':'')+'><span>#'+(i+1)+' · '+(i<4?'Ön':'Arka')+' / '+(i%4<2?'Yukarı':'Aşağı')+' / '+(i%2?'Ters':'Düz')+'</span><small>'+
        s.qDeg.map(v=>fmt(v,0)+'°').join('  ')+'</small>'+(index===i?'Seçili':s.withinLimits?'':'Sınır dışında')+'</button>').join('')+
      '<div id="branch-msg" class="error"></div>'+ik.steps.map(step=>'<div class="card"><h3>'+step.step+'. '+step.title+'</h3><p>'+step.description+'</p><div class="formula">'+katex.renderToString(step.formula,{throwOnError:false,displayMode:true})+'</div>'+
        Object.entries(step.values).map(([name,v])=>'<small>'+name+' = '+v+'</small>').join('')+'</div>').join('');
    all('[data-branch]').forEach(btn=>btn.onclick=()=>{
      const branch=+btn.dataset.branch;
      try{
        const args=this.inputsPlan();args[4]=branch;this.arm.plan(...args);
        this.branch=branch;this.replan($('preset').value);
      }catch(e){$('branch-msg').textContent=e.message;toast(e.message);}
    });
  }
  updatePanel(force=false) {
    if(this.panel==='lessons'&&$('lesson-values')) {
      $('lesson-values').textContent='X '+fmt(this.fk.tcp.x)+'   Y '+fmt(this.fk.tcp.y)+'   Z '+fmt(this.fk.tcp.z)+' mm · J6 '+fmt(deg(this.q[5]))+'°';
    }
    if(!['calc','graphs','torque'].includes(this.panel))return;
    if(!this.plan||!this.fk)return;
    if(!force&&(this.playing||this.demo)&&performance.now()-(this.updated||0)<120)return;
    this.updated=performance.now();
    if(this.panel==='torque'){this.torquePanel.update();return;}
    if(this.panel==='graphs'){this.charts.forEach(c=>c.draw());return;}
    const out=$('calc-content');
    if(!out||this.tab==='ik')return;
    const table=(labels,rows)=>'<div class="scroll"><table><thead><tr>'+labels.map(l=>'<th>'+l+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>';
    const matrix=m=>'<div class="formula">'+katex.renderToString('\\begin{bmatrix}'+m.map(row=>row.map(x=>fmt(x,3)).join('&')).join('\\\\')+'\\end{bmatrix}',{displayMode:true})+'</div>';
    if(this.tab==='dh') {
      out.innerHTML='<h2>Denavit–Hartenberg tablosu</h2><p>Eklem açıları motor sıfırına göre gösterilir. Dik omuz için ikinci satıra 90° eklenir.</p>'+
        table(['Eklem','θ (°)','d (mm)','a (mm)','α (°)'],this.arm.dh.map((p,i)=>['J'+(i+1),fmt(deg(this.q[i]+(p.thetaOffset||0))),p.d,p.a,deg(p.alpha)]))+
        '<h2>Uç dönüşümü · T₀⁶</h2><p>İlk üç sütun takım eksenlerini, son sütun X, Y, Z konumunu verir. T₀⁶ = A₁ A₂ A₃ A₄ A₅ A₆.</p>'+matrix(this.fk.cumulative[6])+
        this.fk.individual.map((m,i)=>'<h3>A'+(i+1)+' · '+SixAxis.names[i]+'</h3>'+matrix(m)).join('');
    }else if(this.tab==='jac'){
      const s=this.jac.singularities;
      out.innerHTML='<h2>Geometrik Jakoben</h2><p>Her sütun bir eklemi temsil eder. İlk üç satır doğrusal hız (m/s), son üç satır açısal hız (rad/s) için katkıyı verir.</p>'+matrix(this.jac.J)+
        '<div class="card"><h3>det J = '+fmt(this.jac.det,6)+'</h3><p>Hareket kabiliyeti w = |det J| = '+fmt(this.jac.manipulability,6)+'. Sıfıra yaklaştığında bazı uç hareketleri için büyük eklem hızları gerekebilir.</p>'+
        [['Bilek · sin q₅ ≈ 0',s.wrist],['Omuz · r ≈ 0',s.shoulder],['Dirsek · erişim sınırı',s.elbow]].map(([t,v])=>'<span class="'+(v?'tag':'good')+'">'+t+' · '+(v?'Yakın':'Uzak')+'</span>').join('')+'</div>';
    }else{
      const load=this.arm.loads(this.q,this.velocity,this.acceleration);
      out.innerHTML='<h2>Tork ve kesit kestirimi</h2><p>Uç yükü '+this.arm.dynamics.model.payload+' kg. Newton–Euler momentleri her eklemin dönme eksenine izdüşürülür. Kesitler varsayımsal alüminyum borulardır.</p>'+
        table(['Eklem','Tork (N·m)','σ (MPa)','Akma / σ'],load.stress.map((s,i)=>['J'+(i+1),fmt(load.torque[i],2),s.vonMisesStressMPa,s.factorOfSafety]))+
        '<h3>Enerji · J</h3><p>Kinetik '+fmt(load.kinetic,3)+' · Potansiyel '+fmt(load.potential,2)+' · L = K − U = '+fmt(load.kinetic-load.potential,2)+'</p>'+
        '<p>Her parçanın kütle merkezi yerel DH takımında tanımlıdır. Bu ders modeli fiziksel dayanımı doğrulamaz.</p><button id="to-torque">İki yöntemi karşılaştır</button>';
      $('to-torque').onclick=()=>{this.torquePanel.tab='live';this.open('torque');};
    }
  }
  graphPanel(body) {
    const p=this.plan, palette=['#ffc053','#75baff','#66e6bc','#ec859d','#be96ff','#f1ead8'];
    body.innerHTML='<p>Bir grafiğe tıklayarak o ana git. Düşey çizgi oynatma konumunu gösterir.</p>';
    for(const [label,key] of [['Eklem açıları (°)','q'],['Hızlar (°/s)','velocity'],['İvmeler (°/s²)','acceleration'],['Uç hızı (mm/s)','speed'],['Hareket kabiliyeti w','w']]) {
      const box=document.createElement('div');box.className='chart';body.append(box);
      const c=document.createElement('canvas');box.append(c);
      const many=Array.isArray(p.frames[0][key]);
      const datasets=palette.slice(0,many?6:1).map((color,i)=>({label:many?'J'+(i+1):label,borderColor:color,pointRadius:0,borderWidth:1.7,
        data:p.frames.map(f=>({x:f.t,y:many?deg(f[key][i]):f[key]}))}));
      const tracker={id:'clock',afterDraw:chart=>{
        if(this.isManual)return;
        const x=chart.scales.x.getPixelForValue(this.time),ctx=chart.ctx;
        ctx.save();ctx.strokeStyle='#ffffffbd';ctx.beginPath();ctx.moveTo(x,chart.chartArea.top);ctx.lineTo(x,chart.chartArea.bottom);ctx.stroke();ctx.restore();
      }};
      this.charts.push(new Chart(c,{type:'line',data:{datasets},plugins:[tracker],options:{
        animation:false,maintainAspectRatio:false,interaction:{intersect:false,mode:'index'},
        onClick:(e,_,chart)=>{this.pause();this.seek(chart.scales.x.getValueForPixel(e.x));},
        scales:{x:{type:'linear',min:0,max:p.duration,grid:{color:'#29313d'},ticks:{color:'#acb6c6',maxTicksLimit:7,callback:v=>v+'s'}},y:{grid:{color:'#29313d'},ticks:{color:'#acb6c6'}}},
        plugins:{title:{display:true,text:label,color:'#eef3fb'},legend:{display:many,labels:{color:'#afbac9',boxWidth:9,boxHeight:9}}}
      }}));
    }
  }
  lessonPanel(body) {
    this.cell.compare(null);
    const lessons=[
      ['Flanşı döndür','J6 dönerken takım ucunun hangi koordinatı değişir?',['Sadece Z','X ve Y','Hiçbiri'],2,
       'Bu modelde takım ucu J6 ekseninin üstünde. Dönüş, uç konumunu korur. Eksenleri açarak takımın X ve Y yönlerinin döndüğünü gözle.'],
      ['Tabanı çevir','Taban dik eksen etrafında dönerken hangi değer sabit kalır?',['Z yüksekliği','X konumu','Y konumu'],0,
       'J1 kolu yatay düzlemde döndürür. Yükseklik ve dönme eksenine olan uzaklık değişmez.'],
      ['Aynı iki nokta, farklı yollar','Kaynak dikişinin düz kalması için hangi yöntemi seçersin?',['Eklem uzayı','Kartezyen doğrusal'],1,
       'Eklem uzayında açıları, doğrusal harekette uç konumlarını aradeğerleriz. Kesikli doğru ile mavi yolu karşılaştır.'],
      ['Tekilliği bul','J5 sıfır olduğunda hangi iki dönme ekseni çakışır?',['J1 ve J2','J2 ve J3','J4 ve J6'],2,
       'J4 ve J6 aynı yönde dönebilir. Artık bir bağımsız dönme yönü kaybolur ve Jakoben determinantı sıfıra iner.']
    ];
    this.lesson??=0;this.answers??={};
    const k=this.lesson,[title,question,answers,correct,why]=lessons[k];
    body.innerHTML='<span class="label">DENEY 0'+(k+1)+' / 04</span><h1>'+title+'</h1>'+
      '<div class="card"><h3>'+question+'</h3>'+answers.map((s,i)=>'<button data-answer="'+i+'">'+s+'</button>').join('')+
      '<div id="feedback" role="status"></div></div><div class="card"><h3>Model üzerinde dene</h3><output id="lesson-values"></output>'+
      (k===2?'<button id="joint-play">Eklem yolunu oynat</button><button id="line-play">Doğrusal yolu oynat</button><p id="lesson-comparison"></p><small>Bu deney doğrusal kaynak senaryosunu açar.</small>':
       '<button id="experiment" class="primary">'+(k===3?'J5 açısını sıfırla':k===0?'J6 dönüşünü izle':'J1 dönüşünü izle')+'</button>')+
      '</div><div class="flex"><button id="earlier" '+(k?'':'disabled')+'>Önceki</button><button id="later">'+(k===3?'Sonuçları gör':'Sonraki deney')+'</button></div>';
    const answer=i=>{
      this.answers[k]=i;
      $('feedback').innerHTML=i===correct?'<strong class="good">Doğru.</strong> '+why:'<span class="error">Tekrar düşün.</span> Modeli çalıştır ve değerleri izle.';
      all('[data-answer]').forEach(b=>b.classList.toggle('chosen',+b.dataset.answer===i));
    };
    all('[data-answer]').forEach(b=>b.onclick=()=>answer(+b.dataset.answer));
    if(this.answers[k]!==undefined)answer(this.answers[k]);
    $('earlier').onclick=()=>{this.lesson--;this.renderPanel();};
    $('later').onclick=()=>{
      if(k<3){this.lesson++;this.renderPanel();}
      else{
        this.cell.compare(null);
        body.innerHTML='<h2>'+lessons.filter((v,i)=>this.answers[i]===v[3]).length+' / 4 doğru</h2>'+
          lessons.map((v,i)=>'<button data-review="'+i+'">'+(this.answers[i]===v[3]?'✓ ':'↻ ')+v[0]+'</button>').join('')+'<button id="again">Baştan başla</button>';
        all('[data-review]').forEach(b=>b.onclick=()=>{this.lesson=+b.dataset.review;this.renderPanel();});
        $('again').onclick=()=>{this.answers={};this.lesson=0;this.renderPanel();};
      }
    };
    if(k===2){
      const compare=mode=>{
        this.preset('weld');$('mode').value=mode;
        if(!this.replan(mode==='cartesian-linear'?'weld':'custom'))return;
        $('lesson-comparison').textContent='Çizgiden en büyük sapma '+fmt(this.plan.deviation,3)+' mm.';
        const other=mode==='cartesian-linear'?'joint-quintic':'cartesian-linear';
        try {
          const alt=this.arm.plan(this.plan.a,this.plan.b,other,this.plan.seconds);
          this.cell.compare(alt);
          $('lesson-comparison').textContent='Mavi yolun sapması '+fmt(this.plan.deviation,3)+' mm. Turuncu karşılaştırma yolunun sapması '+fmt(alt.deviation,3)+' mm.';
        } catch(e){toast(e.message);}
        this.togglePlay();
      };
      $('joint-play').onclick=()=>compare('joint-quintic');
      $('line-play').onclick=()=>compare('cartesian-linear');
      if(this.plan)$('lesson-comparison').textContent='Güncel sapma '+fmt(this.plan.deviation,3)+' mm.';
    }else $('experiment').onclick=()=>{
      this.pause();this.stopDemo();
      if(k===3){
        const q=[...this.q];q[4]=0;
        this.pick(4);this.manual(q);
        $('lesson-values').textContent='J5 = 0° · det J = '+fmt(this.jac.det,6);
      }else{
        this.pick(k===0?5:0);
        if(k===0){document.querySelector('[data-layer=axes]').checked=true;this.cell.layer('axes',true);}
        this.demoJoint();
      }
    };
  }
  download(name,text) {
    const url=URL.createObjectURL(new Blob([text],{type:'text/plain;charset=utf-8'}));
    const a=document.createElement('a');a.download=name;a.href=url;
    document.body.append(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(url),4000);
    toast('İndirme başlatıldı.');
  }
  codePanel(body) {
    const h=this.hardware, pwm=h.driver==='pca', matlab=this.lang==='matlab';
    const cols=[pwm?'channels':'pins','center','min','max','dir'];
    body.innerHTML='<div class="segment"><button id="ino" class="'+(!matlab?'active':'')+'">Arduino · .ino</button><button id="mat" class="'+(matlab?'active':'')+'">MATLAB · .m</button></div>'+
      '<p>HOME → A → B · '+SixAxis.modes[this.plan.mode]+' · '+fmt(this.plan.duration,1)+' s</p>'+
      (this.isManual?'<p class="tag">Elle verilen duruş kaydedilmedi. Dışa aktarım kayıtlı A ve B noktalarını kullanır.</p>':'')+
      (matlab?'<div class="card"><h3>MATLAB deneyi</h3><p>A ve B satırlarını değiştirip betiği yeniden çalıştır. Seçili çözüm uygun değilse dal = 0 ile otomatik seçim yap. Eksenler mm, giriş açıları derece cinsindedir. Tork sekmesindeki modelle tauNE, tauEL ve ideal tauMotor değerleri yeniden hesaplanır.</p></div>':
      '<div class="flex"><label class="field">Kart<select id="board">'+options({Uno:'Uno R3',Nano:'Nano (AVR)',Mega:'Mega 2560'})+'</select></label>'+
      '<label class="field">Sürücü<select id="driver">'+options({servo:'Servo.h',pca:'PCA9685'})+'</select></label></div>'+
      (pwm?'<label class="param">I²C adresi (ondalık)<input id="address" type="number" value="'+h.address+'"></label>':'')+
      '<div class="scroll"><table id="hardware"><thead><tr><th>No</th><th>'+(pwm?'Kanal':'Pin')+'</th><th>Orta</th><th>Min</th><th>Maks</th><th>Yön</th></tr></thead><tbody>'+
      SixAxis.names.map((name,i)=>'<tr><td>J'+(i+1)+'</td>'+cols.map(key=>{
        const attrs=' data-key="'+key+'" data-index="'+i+'" aria-label="J'+(i+1)+' '+key+'"';
        return '<td>'+(key==='dir'?'<select'+attrs+'><option value="1">+</option><option value="-1" '+(h.dir[i]<0?'selected':'')+'>−</option></select>':
        '<input type="number"'+attrs+' value="'+(Number.isFinite(h[key][i])?h[key][i]:'')+'">')+'</td>';
      }).join('')+'</tr>').join('')+'</tbody></table></div>'+
      '<p>Merkez ve sınırlar derece cinsindedir. Örnek darbe aralığı 1000–2000 µs. Mekanik sıfırı, ölçüleri ve servo kalibrasyonunu kendi düzenine göre doğrula.</p>'+
      '<details><summary>Bağlantılar ve komutlar</summary><p id="wiring"></p><p>Seri monitör 115200 baud, yeni satır. Önce HOME merkez komutunu gönderir. A, B ve AUTO kayıtlı yolu izler. STOP son komutu tutar. Konum geri bildirimi ve fiziksel acil durdurma işlevi yoktur.</p></details>')+
      '<div id="status" role="status"></div><div class="flex"><button id="copy">Kopyala</button><button id="download" class="primary">Dosyayı indir</button></div><pre id="preview"></pre>';
    $('ino').onclick=()=>{this.lang='arduino';this.renderPanel();};
    $('mat').onclick=()=>{this.lang='matlab';this.renderPanel();};
    const render=()=>{
      let src='';
      try{
        if(!matlab){
          $('wiring').textContent=(pwm?'Adafruit PWM Servo Driver · ':'Servo · ')+h[pwm?'channels':'pins'].map((x,i)=>'J'+(i+1)+' → '+(pwm?'CH':'D')+x).join(' / ');
        }
        src=matlab?SixExport.matlab(this.arm,this.plan):SixExport.arduino(this.arm,this.plan,h);
        $('status').className='good';
        $('status').textContent=matlab?'Konumlar, yönelimler ve profil aktarıldı.':'241 örnek, tanımlı açı sınırları içinde.';
      }catch(e){$('status').className='error';$('status').textContent=e.message;}
      $('copy').disabled=$('download').disabled=!src;
      $('preview').textContent=src;$('preview').hidden=!src;
    };
    if(!matlab){
      for(const id of ['board','driver']){
        $(id).value=h[id];$(id).onchange=e=>{h[id]=e.target.value;this.renderPanel();};
      }
      if(pwm)$('address').oninput=e=>{h.address=e.target.valueAsNumber;render();};
      all('[data-key]').forEach(el=>el.oninput=()=>{
        h[el.dataset.key][+el.dataset.index]=el.value===''?NaN:Number(el.value);render();
      });
    }
    $('copy').onclick=async()=>{
      try{await navigator.clipboard.writeText($('preview').textContent);toast('Kod panoya kopyalandı.');}
      catch{const range=document.createRange();range.selectNodeContents($('preview'));
        getSelection().removeAllRanges();getSelection().addRange(range);toast('Kod seçildi. Ctrl+C ile kopyala.');}
    };
    $('download').onclick=()=>this.download(matlab?'robot_arm_simulator.m':'robot_arm_controller.ino',$('preview').textContent);
    render();
  }
}
try {window.lab=new Lab();} catch(error) {
  console.error(error);
  $('warning').hidden=false;
  $('warning').textContent='3B sahne başlatılamadı. WebGL desteğini kontrol et. '+error.message;
}
