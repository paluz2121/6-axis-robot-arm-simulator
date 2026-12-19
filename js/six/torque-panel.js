/* Independent view of the planned movement. No motor commands are sent. */
class TorquePanel {
  constructor(lab){
    this.lab=lab;
    this.tab='live';
    this.showWeights=true;
  }
  get dyn(){return this.lab.arm.dynamics;}
  get label(){const i=this.lab.selected;return 'J'+(i+1)+' · '+SixAxis.names[i];}
  format(x){
    const a=Math.abs(x);
    return a<1e-7?'0.00':a<.001?x.toExponential(1):fmt(x,a<1?4:2);
  }
  math(tex){return '<div class="formula">'+katex.renderToString(tex,{displayMode:true})+'</div>';}
  mount(body){
    const tabs={live:'Torklar',model:'Kütleler',learn:'Deney',pid:'PID’ye giriş'};
    body.innerHTML='<div class="segment torque-tabs">'+Object.entries(tabs).map(([key,title])=>
      `<button data-torque="${key}" class="${this.tab===key?'active':''}">${title}</button>`).join('')+
      '</div><section id="torque-pane"></section>';
    all('[data-torque]').forEach(b=>b.onclick=()=>{
      this.tab=b.dataset.torque;this.lab.renderPanel();$('drawer').scrollTop=0;
    });
    this.plan=this.lab.plan;
    if(this.tab!=='pid')this.lab.cell.weights(this.showWeights);
    this[this.tab]($('torque-pane'));
  }
  select(){
    if(this.tab==='live'||this.tab==='learn')this.lab.renderPanel();
  }
  live(root){
    const lab=this.lab,i=lab.selected,m=this.dyn.model;
    const {stats,samples,error}=this.dyn.series(this.plan),s=stats[i];
    const f=x=>this.format(x);
    root.innerHTML=`
      <div class="torque-meta"><span id="tau-time"></span><span>Model · Uç yükü ${m.payload} kg · N·m</span></div>
      <div class="scroll"><table id="taus">
       <thead><tr><th>Eksen</th><th>Newton–Euler</th><th>Euler–Lagrange</th><th>Motor¹</th></tr></thead>
       <tbody>${SixAxis.names.map((name,j)=>`<tr class="${i===j?'selected':''}"><td><button title="${name}" data-axis="${j}">J${j+1}</button></td><td></td><td></td><td></td></tr>`).join('')}</tbody>
      </table></div>
      <div class="torque-meta"><span class="${error>1e-5?'error':'good'}">En büyük fark · ${error.toExponential(2)} N·m</span><span>${samples.length} örnek</span></div>
      <div class="card torque-details">
        <div class="torque-meta"><h2>${this.label}</h2><strong id="tau-value"></strong></div>
        <div class="torque-terms">${['Yerçekimi','Hız etkisi','İvme etkisi'].map((label,k)=>`<div>${label}<output id="term-${k}"></output></div>`).join('')}</div>
        <div id="tau-state"></div>
      </div>
      <div class="torque-meta"><h3>Eklem torku · N·m</h3><button id="tau-peak" class="small">Tepeye git · ${fmt(s.t,3)} s</button></div>
      <div class="chart torque-chart"><canvas id="tau-plot" aria-label="Eklem torku ve yerçekimi"></canvas></div>
      <div class="torque-summary"><span>HOME → A → B</span><span>Mutlak tepe</span><span>Etkin (RMS)</span>
       <b>Eklem</b><output>${f(s.max)}</output><output>${f(s.rms)}</output>
       <b>Motor¹</b><output>${f(s.motorMax)}</output><output>${f(s.motorRms)}</output>
      </div>
      <p>¹ İdeal motor mili torku = eklem torku / ${m.links[i].ratio}. Kütleler sekmesinde redüksiyon oranını değiştirebilirsin. İşaret dönme eksenine göredir. Bu hesap örnek bir model kullanır. Motor kapasitesini doğrulamaz.</p>
      <label class="weight-key"><input id="show-weights" type="checkbox" ${this.showWeights?'checked':''}> <span><b>●</b> Kütle merkezleri · <b>●</b> Uç yükü</span></label>
      <p>Oklar ağırlığın yönünü gösterir. Uzunlukları temsilidir. Elle kontrolde yalnızca duruşu tutma torku hesaplanır. Grafik ve CSV kayıtlı yol içindir.</p>
      <button id="tau-csv">Tüm hareketi indir · CSV</button>`;
    this.rows=all('#taus tbody tr');
    this.rows.forEach((row,j)=>row.onclick=()=>lab.pick(j));
    $('show-weights').onchange=e=>{this.showWeights=e.target.checked;lab.cell.weights(this.showWeights);};
    $('tau-peak').onclick=()=>{lab.pause();lab.seek(s.t);};
    $('tau-csv').onclick=()=>lab.download('eklem-torklari.csv',this.csv());
    const sets=[['torque','Newton–Euler','#ffb336'],['lagrange','Euler–Lagrange','#65e6c0'],['gravity','Yerçekimi','#92bfff']];
    this.plot('tau-plot',sets.map(([key,label,color],k)=>({
      label,order:k===0?2:k===1?1:0,borderColor:color,borderDash:k===1?[4,6]:k===2?[2,4]:[],borderWidth:k===0?3:1.8,
      data:samples.map(r=>({x:r.t,y:Math.abs(r[key][i])<1e-8?0:r[key][i]}))
    })),this.plan.duration,true);
  }
  update(){
    const lab=this.lab;
    if(this.tab!=='live'||this.plan!==lab.plan||!$('tau-state'))return;
    const i=lab.selected,r=this.dyn.solve(lab.q,lab.velocity,lab.acceleration),f=x=>this.format(x);
    $('tau-time').textContent=lab.isManual?'Statik duruş':fmt(lab.time,3)+' s · Yol';
    this.rows.forEach((row,j)=>{
      [r.torque,r.lagrange,r.motor].forEach((arr,k)=>row.cells[k+1].textContent=f(arr[j]));
    });
    $('tau-value').textContent=f(r.torque[i])+' N·m';
    $('tip-title').textContent=this.label+'  ·  '+f(r.torque[i])+' N·m';
    $('tip-body').textContent=lab.isManual?'Elle kontrolde her duruşu sabit kabul ediyoruz. Yalnızca yerçekimini dengeleyen torku görüyorsun.':
      i===0?'Tabanın dik ekseninde ağırlık tork oluşturmaz. Hız ve ivme değişirken J1 torkunu izle.':
      'Bu duruşu sabit tutmak için '+f(r.gravity[i])+' N·m gerekir. Hareketin eklediği tork '+f(r.inertial[i]+r.velocityTerms[i])+' N·m.';
    [r.gravity,r.velocityTerms,r.inertial].forEach((arr,k)=>$('term-'+k).textContent=f(arr[i]));
    $('tau-state').textContent=fmt(deg(lab.q[i]))+'°   ·   '+fmt(deg(lab.velocity[i]),2)+' °/s   ·   '+fmt(deg(lab.acceleration[i]),2)+' °/s²';
    lab.charts.forEach(c=>c.draw());
  }
  plot(id,datasets,duration,tracked=false){
    const lab=this.lab;
    const cursor={id:'timeCursor',afterDraw:c=>{
      if(!tracked||lab.isManual)return;
      const x=c.scales.x.getPixelForValue(lab.time),ctx=c.ctx;
      ctx.save();ctx.strokeStyle='#ffffffbc';ctx.beginPath();ctx.moveTo(x,c.chartArea.top);ctx.lineTo(x,c.chartArea.bottom);ctx.stroke();ctx.restore();
    }};
    const chart=new Chart($(id),{type:'line',data:{datasets},plugins:[cursor],options:{
      animation:false,maintainAspectRatio:false,interaction:{intersect:false,mode:'index'},
      elements:{point:{radius:0,hoverRadius:3}},
      onClick:(e,_,c)=>{if(tracked&&c.isPointInArea(e)){lab.pause();lab.seek(c.scales.x.getValueForPixel(e.x));}},
      scales:{x:{type:'linear',min:0,max:duration,grid:{color:'#29313d'},ticks:{color:'#acb6c6',maxTicksLimit:6,callback:v=>v+'s'}},
        y:{grid:{color:'#29313d'},ticks:{color:'#acb6c6',maxTicksLimit:6}}},
      plugins:{legend:{labels:{color:'#c1ccda',boxWidth:10,boxHeight:3,font:{size:11}}}}
    }});
    lab.charts.push(chart);
    return chart;
  }
  csv(){
    const {samples}=this.dyn.series(this.plan);
    const columns=['q_rad','qd_rad_s','qdd_rad_s2','NE_Nm','EL_Nm','gravity_Nm','velocity_Nm','inertia_Nm','motor_Nm','ratio'];
    const lines=[['time_s','payload_kg','gravity_m_s2',...columns.flatMap(key=>SixAxis.names.map((_,i)=>'J'+(i+1)+'_'+key))]];
    const {payload,gravity,links}=this.dyn.model;
    samples.forEach((s,k)=>{
      const f=this.plan.frames[k];
      lines.push([f.t,payload,gravity,...f.q,...f.velocity,...f.acceleration,...s.torque,...s.lagrange,...s.gravity,...s.velocityTerms,...s.inertial,...s.motor,...links.map(l=>l.ratio)]);
    });
    return lines.map(row=>row.join(',')).join('\r\n');
  }
  model(root){
    const m=this.dyn.model;
    const field=(name,title,x,min,max)=>`<label>${title}<input type="number" required step="any" name="${name}" value="${x}" min="${min}" max="${max}"></label>`;
    root.innerHTML=`<p>Başlangıç değerleri ders örneğidir. Her bağlantının kütlesini ve kütle merkezini kendi ölçümlerinle değiştir. Değişiklikler bu sekmeyi yenileyene kadar geçerlidir.</p>
      <form id="body-data">
        <div class="fields">${field('payload','Uç yükü · kg',m.payload,0,1000)}${field('gravity','g · m/s²',m.gravity,0,100)}<label>Kol · kg<output id="total-mass"></output></label></div>
        <p>Uç yükü, takım merkezine bağlı bir nokta kütledir. N, eklem bir tur atarken motorun attığı tur sayısıdır. Kayıpsız doğrudan tahrikte N = 1.</p>
        ${m.links.map((l,i)=>`<details class="body-link" ${i===this.lab.selected?'open':''}>
          <summary>J${i+1} · ${SixAxis.names[i]} <span>${l.mass} kg · ${l.ratio}∶1</span></summary>
          <div class="fields">${field('mass'+i,'Kütle · kg',l.mass,.000001,1000)}${field('ratio'+i,'Oran · N',l.ratio,1,10000)}</div>
          <p>Merkez · DH ${i+1} takımında mm</p>
          <div class="fields">${l.com.map((x,j)=>field('c'+i+j,'xyz'[j],+((x*1000).toPrecision(14)),-5000,5000)).join('')}</div>
          <p>Merkezde asal ataletler · kg·m²</p>
          <div class="fields">${l.inertia.map((x,j)=>field('I'+i+j,['Ixx','Iyy','Izz'][j],x,1e-9,1e4)).join('')}</div>
        </details>`).join('')}
        <p role="alert" class="error" id="body-error"></p>
        <div class="flex"><button class="primary" type="submit">Hesapla</button><button type="button" id="body-reset">Örneğe dön</button></div>
      </form>
      <p>Ataletin asal eksenleri yerel DH eksenleriyle çakışır. İlk örnekte her bağlantı için üç yönde aynı atalet kullanılır. Kütle değişince ataletleri ayrıca güncelle. Kütle merkezi ile eklem ekseni aynı noktada olmak zorunda değildir.</p>
      <p>Motor torku hesabı redüktör kaybını, sürtünmeyi, rotor ataletini ve temas kuvvetlerini içermez. Girdiğin kütleler, merkezler, ataletler ve oranlar MATLAB betiğine aktarılır. Arduino çıkışı açı komutu olarak kalır.</p>`;
    const form=$('body-data'),value=key=>form.elements.namedItem(key).valueAsNumber;
    const total=()=>{
      const mass=m.links.reduce((s,l,i)=>s+value('mass'+i),0);
      $('total-mass').textContent=Number.isFinite(mass)?fmt(mass,3):'—';
    };
    form.oninput=total;total();
    form.addEventListener('invalid',e=>{const box=e.target.closest('details');if(box)box.open=true;},true);
    const apply=next=>{
      try{this.dyn.configure(next);}
      catch(e){$('body-error').textContent=e.message;return;}
      this.tab='live';this.lab.renderPanel();$('drawer').scrollTop=0;
    };
    $('body-reset').onclick=()=>apply(this.dyn.defaults);
    form.onsubmit=e=>{
      e.preventDefault();
      apply({payload:value('payload'),gravity:value('gravity'),links:m.links.map((_,i)=>({
        mass:value('mass'+i),ratio:value('ratio'+i),com:[0,1,2].map(j=>value('c'+i+j)/1000),
        inertia:[0,1,2].map(j=>value('I'+i+j))
      }))});
    };
  }
  learn(root){
    const lab=this.lab,i=lab.selected,p=this.plan,f=x=>this.format(x);
    const math=tex=>this.math(tex);
    root.innerHTML=`<div class="card"><h2>Kol dururken tork gerekir mi?</h2>
      <p>Home konumunda J2 omzunu incele. Uç yükü olmasa bile omuz, kendi önündeki parçaların ağırlığını taşır.</p>
      <output id="home-load"></output><p id="home-moment"></p><button id="try-home" class="small">J2’yi Home konumunda göster</button></div>
      <h2>Hedefe nasıl gidiyoruz?</h2>
      <p>Önce ters kinematik, hedef konumu ve yönelimi sağlayan eklem açılarını bulur. Eklem yolunda başlangıç ve bitiş açıları arasındaki geçişi bir zaman fonksiyonu belirler. Doğrusal yolda (LIN) her ara noktada ters kinematik tekrar çözülür.</p>
      ${math(String.raw`q=q_A+s(t)(q_B-q_A),\quad \dot q=\frac{dq}{dt},\quad \ddot q=\frac{d\dot q}{dt}`)}
      <p>Hız, açının ne kadar hızlı değiştiğini söyler. İvme, hızın değişimidir. Jakoben, eklem hızlarını uç hızına dönüştürür. Kontrolcü kullanmadan bu planı ekranda oynatıyoruz.</p>
      <div class="card"><h2>${this.label} · Süreyi yarıya indir</h2>
       <p>İki denemeyi A → B yolunun aynı yüzdesinde karşılaştır. Modelde aynı yolu iki kat hızlı giderken hız iki, ivme dört katına çıkar.</p>
       <label for="phase" id="phase-label"></label><input type="range" id="phase" min="0" max="${p.frames.length-1-p.split}" value="${this.phase??40}">
       <table><thead><tr><th>Seçilen eklem</th><th>${fmt(p.seconds,2)} s</th><th>${fmt(p.seconds/2,2)} s</th></tr></thead><tbody id="scale-table"></tbody></table>
       <p>Yerçekimi aynı kalır. Hızın çarpımlarından ve ivmeden gelen torklar dört katına çıkar. Toplam torkun nasıl değiştiğini işaretler de belirler.</p>
       <button class="small" id="try-phase">Orijinal yolda o ana git</button></div>
      <h2>İki yöntem, aynı eklem torku</h2>
      ${math(String.raw`\tau=M(q)\ddot q+C(q,\dot q)\dot q+G(q)`)}
      <p><b>Newton–Euler</b> tabandan uca hız ve ivmeleri bulur. Ardından uçtan tabana kuvvetleri ve momentleri toplar. Her momenti eklemin dönme eksenine yansıtır.</p>
      <p><b>Euler–Lagrange</b> kinetik enerji K ve potansiyel enerji V ile başlar. Kütle matrisi ve potansiyelin açıya göre türevleri burada sayısal hesaplanır.</p>
      ${math(String.raw`L=K-V,\qquad \tau_i=\frac{d}{dt}\frac{\partial L}{\partial \dot q_i}-\frac{\partial L}{\partial q_i}`)}
      <p>İki hesabın birbirine yakınlığı denklemleri karşılaştırmamızı sağlar. Gerçek kütle ve ataletleri ölçmek yine gerekir. Oynatma hızını değiştirmek yalnızca animasyonu etkiler. Hareket süresini Hedefler bölümünde değiştirebilirsin.</p>`;
    const q=lab.arm.zero,empty=this.dyn.newtonEuler(q,q,q,0).torque[1],full=this.dyn.newtonEuler(q,q,q).torque[1];
    $('home-load').textContent='J2 · Yüksüz '+f(empty)+' N·m  →  Yüklü '+f(full)+' N·m';
    const {payload,gravity}=this.dyn.model,lever=(lab.arm.dim[2]+lab.arm.dim[3])/1000;
    $('home-moment').textContent='Bu duruşta uç yükünün omuza eklediği tork, ağırlık ile yatay uzaklığın çarpımıdır. '+
      payload+' kg × '+gravity+' m/s² × '+lever+' m = '+f(full-empty)+' N·m.';
    $('try-home').onclick=()=>{lab.home();lab.pick(1);this.tab='live';lab.renderPanel();$('drawer').scrollTop=0;};
    const compare=()=>{
      this.phase=+$('phase').value;range($('phase'),this.phase);
      const a=p.frames[this.phase+p.split],v=a.velocity.map(x=>2*x),acc=a.acceleration.map(x=>4*x);
      const b=this.dyn.solve(a.q,a.velocity,a.acceleration),c=this.dyn.solve(a.q,v,acc);
      $('phase-label').textContent='A → B · %'+fmt(100*this.phase/+$('phase').max,1);
      $('scale-table').innerHTML=[['Hız · °/s',deg(a.velocity[i]),deg(v[i])],['İvme · °/s²',deg(a.acceleration[i]),deg(acc[i])],
        ...[['Yerçekimi','gravity'],['Hız etkisi','velocityTerms'],['İvme etkisi','inertial'],['Toplam · N·m','torque']].map(([name,k])=>[name,b[k][i],c[k][i]])]
        .map(([label,x,y])=>`<tr><td>${label}</td><td>${f(x)}</td><td>${f(y)}</td></tr>`).join('');
    };
    $('phase').oninput=compare;range($('phase'),$('phase').value);compare();
    $('try-phase').onclick=()=>{lab.pause();lab.seek(p.frames[p.split+this.phase].t);};
  }
  pid(root){
    const math=tex=>this.math(tex);
    root.innerHTML=`<div class="card"><h2>10° istedik. Eklem kaç derece döndü?</h2>
      <p>Bu bağımsız deneyde tek bir sanal eklem var. İkinci saniyede harekete karşı sabit bir yük ekliyoruz. Hedef ile hesaplanan açı arasındaki farkı izle.</p>
      <div class="segment">${['P','PD','PID'].map((s,i)=>`<button data-law="${i}">${s}</button>`).join('')}</div>
      <div class="chart"><canvas id="pid-plot" aria-label="On derece hedefi ve sanal eklem açısı"></canvas></div>
      <div id="pid-result"></div>
      <label class="weight-key"><input type="checkbox" id="disturb" checked> 2. saniyede −0,5 N·m yük uygula</label>
      <p id="pid-hint"></p></div>
      <h2>Geri besleme neyi değiştirir?</h2>
      <p>Altı eksenli ekranda şu an planlanan açılar oynatılıyor. Gerçekte sensörden okunan açıyı hedefle karşılaştırırız. Aradaki hata, motoru ne kadar düzelteceğimize yardımcı olur.</p>
      ${math(String.raw`e=q_{\text{hedef}}-q,\quad \tau_c=K_p e+K_i\int e\,dt-K_d\dot q`)}
      <p><b>P</b> o anki hataya tepki verir. <b>I</b> hatayı zamanla biriktirir ve sabit yük altında kalan farkı gidermeye yardım eder. <b>D</b> burada ölçülen açının hızını kullanarak salınımı azaltır. Bu seçim hedef sıçramasını türevden uzak tutar.</p>
      <h2>Laplace dönüşümüne ilk adım</h2>
      <p>Diğer eklemleri sabitleyelim. Yerçekimini dengelediğimizi, ataleti sabit aldığımızı varsayalım. J dönme ataleti, b hızla orantılı sürtünme katsayısı, τ toplam net giriş torku olsun.</p>
      ${math(String.raw`J\ddot q+b\dot q=\tau\quad\Rightarrow\quad \frac{Q(s)}{T(s)}=\frac{1}{Js^2+bs}`)}
      <p>Sıfır başlangıç açısı ve hızıyla Laplace dönüşümü türevleri s ile çarpmaya dönüştürür. Q(s) açı, T(s) tork dönüşümüdür. Bu oran tork girişinin açıyı nasıl etkilediğini anlatır. Altı eklemin birbirini etkilediği model için ayrıca doğrusallaştırma gerekir.</p>
      <details><summary>Deneyin varsayımları</summary><p>J = 1 kg·m², b = 1 N·m·s/rad. Açılar hesapta radyan, grafikte derece. Etkin terimler için Kp = 25, Ki = 20 ve Kd = 7. Zaman adımı 0,001 s. Motor sınırı, sensör gürültüsü veya gecikme yok. Bu değerler robot için ayarlanmış kazançlar değildir. Deney 3B kola ve Arduino’ya komut göndermez.</p></details>`;
    const chart=this.plot('pid-plot',[
      {label:'Hedef · °',borderWidth:1.6,borderColor:'#97caff',borderDash:[4,4],data:[]},
      {label:'Açı · °',borderWidth:2.3,borderColor:'#ffc053',data:[]}
    ],10);
    const run=mode=>{
      this.law=mode;
      all('[data-law]').forEach(b=>b.classList.toggle('active',+b.dataset.law===mode));
      const trace=TorquePanel.response(mode,$('disturb').checked);
      chart.data.datasets[0].data=trace.map(({x})=>({x,y:10}));
      chart.data.datasets[1].data=trace;chart.update();
      $('pid-result').textContent='10. saniyede açı '+fmt(trace.at(-1).y,2)+'° · Hata '+fmt(10-trace.at(-1).y,2)+'°';
      $('pid-hint').textContent=[
        'P ile ilk geçişte hedefi ne kadar aştığına bak. Sabit yüke karşı tork üretebilmesi için bir miktar hata gerekir.',
        'D terimi, eklem hızlı dönerken fren etkisi yaratır. Sabit yük varken kalan hataya dikkat et.',
        'İntegral, sabit yükü dengeleyen torku biriktirir. Açı yeniden hedefe yaklaşır. Fazla integral salınımı artırabilir.'
      ][mode];
    };
    all('[data-law]').forEach(b=>b.onclick=()=>run(+b.dataset.law));
    $('disturb').onchange=()=>run(this.law);
    run(this.law??0);
  }
  // Isolated teaching plant. Torque input, J=1, b=1, D on measurement.
  static response(mode,disturbed) {
    const dt=.001,trace=[];
    let q=0,v=0,sum=0;
    for(let k=0;k<=10000;k++){
      if(k%20===0)trace.push({x:k*dt,y:q*180/Math.PI});
      const e=10*Math.PI/180-q;
      const control=25*e+(mode===2?20*sum:0)-(mode>0?7*v:0);
      sum+=e*dt;
      v+=dt*(control-v-(disturbed && k>=2000 ? .5 : 0));
      q+=dt*v;
    }
    return trace;
  }
}
if(typeof module!=='undefined')module.exports=TorquePanel;
