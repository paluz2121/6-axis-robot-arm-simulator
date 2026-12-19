class SixExport {
  static defaults() {
    return {board:'Uno',driver:'servo',address:64,
      pins:[3,5,6,9,10,11],channels:[0,1,2,3,4,5],
      center:Array(6).fill(90),dir:Array(6).fill(1),min:Array(6).fill(0),max:Array(6).fill(180)};
  }
  static arduino(arm,p,h) {
    const pwm=h.driver==='pca';
    const pins=pwm?h.channels:h.pins;
    const bound=pwm?15:h.board==='Mega'?53:13;
    if(pins.length!==6 || pins.some(n=>!Number.isInteger(n)||n<(pwm?0:2)||n>bound))
      throw Error(pwm?'Kanal 0–15 aralığında olmalı.':'D2 ile D'+bound+' arasında bir pin seç.');
    if(new Set(pins).size!==6)throw Error('Her eklem için farklı bir '+(pwm?'kanal':'pin')+' seç.');
    if(pwm&&(!Number.isInteger(h.address)||h.address<64||h.address>111))throw Error('I²C adresi 64–111 aralığında olmalı.');
    for(let i=0;i<6;i++) {
      if(![h.center[i],h.max[i],h.min[i]].every(Number.isInteger)||h.min[i]<0||h.max[i]>180||
        h.center[i]<=h.min[i]||h.center[i]>=h.max[i]||![1,-1].includes(h.dir[i]))
        throw Error('J'+(i+1)+' için minimum < merkez < maksimum olmalı (0–180°).');
    }
    const rows=p.frames.map(f=>'  {'+f.q.map((v,i)=>{
      const angle=v*180/Math.PI, physical=h.center[i]+angle*h.dir[i];
      if(physical<h.min[i]-1e-7||physical>h.max[i]+1e-7) throw Error('J'+(i+1)+' · '+f.t.toFixed(2)+' s anında istenen servo açısı '+physical.toFixed(2)+'°. Hedefi, dalı veya kalibrasyonu kontrol et.');
      return Math.round(angle*50);
    }).join(', ')+'}');
    return `// 6 eksen | Arduino ${h.board} | ${p.mode}
// A [mm, derece] = ${p.a.join(', ')}
// B [mm, derece] = ${p.b.join(', ')}
// d1 a2 d4 d6 [mm] = ${arm.dim.join(', ')}. J2 mekanik sifiri dik.
// Seri monitor 115200, yeni satir. Ilk komut HOME. Sonra A, B, AUTO veya STOP.
// AUTO bir kez HOME -> A -> B izler. STOP son komutu tutar.
// Konum geri bildirimi yoktur. Yazilim STOP komutu acil durdurma saglamaz.
#include <Arduino.h>
#include <avr/pgmspace.h>
#include <string.h>
${pwm?'#include <Wire.h>\n#include <Adafruit_PWMServoDriver.h>\nAdafruit_PWMServoDriver driver('+h.address+');':'#include <Servo.h>\nServo motors[6];'}
const uint8_t outputPin[6] = {${pins.join(', ')}};
const int8_t direction[6] = {${h.dir.join(', ')}};
const uint8_t center[6] = {${h.center.join(', ')}};
const uint8_t lower[6] = {${h.min.join(', ')}};
const uint8_t upper[6] = {${h.max.join(', ')}};
const int16_t path[][6] PROGMEM = {
${rows.join(',\n')}
}; // Bir birim 0.02 derece. Tum noktalar flash belleginde.
const int splitIndex = ${p.split};
const int lastIndex = sizeof(path)/sizeof(path[0])-1;
const unsigned long approachMs = ${Math.round(p.lead*1000)}UL;
const unsigned long segmentMs = ${Math.round(p.seconds*1000)}UL;
int current = 0, goal = 0;
bool armed = false, sequence = false;
unsigned long previous = 0;
char command[12];
uint8_t used = 0;
bool overflowed = false;

bool commandFrame(int index, bool send) {
  int pulse[6];
  for(int j=0;j<6;j++) {
    long angle = 50L * center[j] + direction[j]*(long)(int16_t)pgm_read_word(&path[index][j]);
    if(angle < 50L*lower[j] || angle > 50L*upper[j]) return false;
    // Ornek kalibrasyon. Gercek motora gore darbe araligini dogrulayin.
    pulse[j] = 1000 + (angle*1000L+4500)/9000;
  }
  if(send) for(int j=0;j<6;j++) {
    ${pwm?'driver.setPWM(outputPin[j],0,(pulse[j]*4096L+10000)/20000);':'motors[j].writeMicroseconds(pulse[j]);'}
  }
  return true;
}
void handleCommand() {
  if(!strcmp(command,"STOP")) {
    sequence=false; goal=current; Serial.println(F("Komut akisi durdu.")); return;
  }
  if(!armed) {
    if(strcmp(command,"HOME")) {Serial.println(F("Once HOME komutu gerekli."));return;}
    for(int i=0;i<=lastIndex;i++) if(!commandFrame(i,false)) {
      Serial.println(F("Limit hatasi. Cikislar kapali."));return;
    }
    ${pwm?'driver.begin(); driver.setPWMFreq(50);':'for(int i=0;i<6;i++) motors[i].attach(outputPin[i]);'}
    armed=commandFrame(0,true); previous=millis();
    Serial.println(F("HOME komutu gonderildi.")); return;
  }
  if(!strcmp(command,"HOME")) goal=0;
  else if(!strcmp(command,"A")) goal=splitIndex;
  else if(!strcmp(command,"B")) goal=lastIndex;
  else if(!strcmp(command,"AUTO")) goal=0;
  else { Serial.println(F("HOME / A / B / AUTO / STOP")); return; }
  sequence=!strcmp(command,"AUTO");previous=millis();
}
void setup() {
  Serial.begin(115200);
  Serial.println(F("Kalibrasyonu kontrol edin. Baslatma: HOME"));
}
void loop() {
  while(Serial.available()) {
    char c=Serial.read();
    if(c=='\\r'||c=='\\n') {
      if(used && !overflowed) {command[used]=0;handleCommand();}
      used=0; overflowed=false;
    } else if(used<sizeof(command)-1) command[used++]=c;
    else overflowed=true;
  }
  if(!armed) return;
  if(current==goal && sequence) {sequence=false;goal=lastIndex;}
  if(current==goal) return;
  int next=current+(goal>current?1:-1);
  int k=min(current,next);
  unsigned long dt;
  if(k<splitIndex) dt=((k+1)*approachMs)/splitIndex-(k*approachMs)/splitIndex;
  else {
    k-=splitIndex;
    dt=((k+1)*segmentMs)/(lastIndex-splitIndex)-(k*segmentMs)/(lastIndex-splitIndex);
  }
  if(millis()-previous<dt) return;
  previous=millis();
  if(!commandFrame(next,true)) {
    goal=current;sequence=false;Serial.println(F("Servo limit hatasi."));return;
  }
  current=next;
  if(current==goal) Serial.println(F("Komutlar gonderildi."));
}
`;
  }
  static matlab(arm,p) {
    const {links,payload,gravity}=arm.dynamics.model;
    return String.raw`%% Altı eksenli kol | Konumlar mm, giriş açıları derece, q radyan
% A ve B satırlarını düzenleyebilirsin. Sıra X Y Z roll pitch yaw.
clear; clc; close all;
L = [${arm.dim.join(' ')}]; % d1 a2 d4 d6
A = [${p.a.join(' ')}];
B = [${p.b.join(' ')}];
profil = '${p.mode}';
sure = ${p.seconds};
yaklasma = ${p.lead};
dal = ${p.start.index+1}; % Webde seçili A çözümü (1..8)
animasyon = true;
assert(all(isfinite([A B L sure])) && all(L>0) && sure>=1 && sure<=15);
limit = [180 120 150 180 120 360]*pi/180;
RA = yon(A(4:6)); RB = yon(B(4:6));
q0 = zeros(1,6);
qA = coz(A(1:3),RA,L,q0,limit,dal);
qB = coz(B(1:3),RB,L,qA,limit,0);
% Önce HOME -> A, ardından A -> B
N = 160; H = 80;
t = [(0:H-1)'*(yaklasma/H); yaklasma + (0:N)'*(sure/N)];
q = zeros(length(t),6);
q(1:H,:) = polinom((0:H-1)'/H)*qA;
for k = 0:N
    u = k/N; s = polinom(u); j = H+k+1;
    switch profil
        case 'joint-quintic'
            q(j,:) = qA + s*(qB-qA);
        case 'joint-cubic'
            q(j,:) = qA + u^2*(3-2*u)*(qB-qA);
        case 'joint-trapezoidal'
            if u < .25, s = 8*u^2/3;
            elseif u <= .75, s = (u-.125)*4/3;
            else, s = 1-8*(1-u)^2/3; end
            q(j,:) = qA + s*(qB-qA);
        case 'cartesian-linear'
            if k==0
                q(j,:) = qA;
            else
                hedef = (1-s)*A(1:3)+s*B(1:3);
                q(j,:) = coz(hedef,donus(RA,RB,s),L,q(j-1,:),limit,0);
            end
        otherwise
            error('Bilinmeyen hareket türü.');
    end
end
assert(all(abs(q)<=limit+1e-8,'all') && max(abs(diff(q)),[],'all')<=pi/12, 'Eklem sınırı veya ani geçiş.');
P = zeros(3,7,length(t)); tcp = zeros(length(t),3);
for k = 1:length(t)
    [P(:,:,k),T] = ileri(q(k,:),L);
    tcp(k,:) = T(1:3,4)';
end
assert(min(P(3,:,:),[],'all')>=-1e-4, 'Kol zeminin altına iniyor.');
hata = [norm(tcp(H+1,:)-A(1:3)), norm(tcp(end,:)-B(1:3))];
ab = B(1:3)-A(1:3); yol = tcp(H+1:end,:)-A(1:3);
izdusum = max(0,min(1,yol*ab'/max(eps,ab*ab')));
sapma = max(vecnorm(yol-izdusum*ab,2,2));
fprintf('A ve B konum hatası %.8g / %.8g mm. En büyük çizgi sapması %.6f mm.\n',hata,sapma);
assert(max(hata)<1e-3 && (~strcmp(profil,'cartesian-linear') || sapma<1e-3));
%% Ters dinamik. q radyan, zaman saniye, kuvvet N ve tork N*m.
% Yük, takım ucunda noktasal ve yol boyunca sabittir. Değerleri kendi
% bağlantıların için ölç. Redüktör ideal, sürtünme ve rotor ataleti yok.
D.m = [${links.map(l=>l.mass).join(' ')}]; % kg
D.c = [${links.map(l=>l.com.join(' ')).join('; ')}]; % yerel DH, m
D.I = [${links.map(l=>l.inertia.join(' ')).join('; ')}]; % merkezde, kg*m^2
D.g = ${gravity}; D.yuk = ${payload};
oran = [${links.map(l=>l.ratio).join(' ')}]; % motor devri / eklem devri
assert(all(D.m>0) && D.yuk>=0 && D.g>=0 && all(oran>=1) && all(D.I>0,'all') && ...
    all(2*max(D.I,[],2)<=sum(D.I,2)+1e-12) && all(isfinite([D.m D.c(:)' D.I(:)' D.g D.yuk oran])));
qd = zeros(size(q)); qdd = qd;
u = (0:H-1)'/H;
qd(1:H,:) = 30*u.^2.*(1-u).^2/yaklasma*qA;
qdd(1:H,:) = 60*u.*(1-u).*(1-2*u)/yaklasma^2*qA;
u = (0:N)'/N; ix = H+1:length(t);
if strcmp(profil,'cartesian-linear')
    j = ix(2:end-1); dt = sure/N;
    qd(j,:) = (q(j+1,:)-q(j-1,:))/(2*dt);
    qdd(j,:) = (q(j+1,:)+q(j-1,:)-2*q(j,:))/dt^2;
else
    switch profil
        case 'joint-cubic'
            ds = 6*u.*(1-u); dds = 6-12*u;
        case 'joint-trapezoidal'
            ds = 16/3*min(min(u,1-u),.25);
            tt = (0:N)'*(sure/N);
            dds = 16/3*((tt<=sure/4)-(tt>sure-sure/4));
        otherwise
            ds = 30*u.^2.*(1-u).^2; dds = 60*u.*(1-u).*(1-2*u);
    end
    qd(ix,:) = ds/sure*(qB-qA); qdd(ix,:) = dds/sure^2*(qB-qA);
end
tauNE = zeros(size(q)); tauEL = tauNE; G = tauNE; Cv = tauNE; Ma = tauNE;
for k=1:length(t)
    tauNE(k,:) = newtonEuler(q(k,:),qd(k,:),qdd(k,:),L,D);
    [G(k,:),Cv(k,:),Ma(k,:)] = eulerLagrange(q(k,:),qd(k,:),qdd(k,:),L,D);
end
tauEL = G + Cv + Ma;
tauMotor = tauNE./oran;
tepe = max(abs(tauMotor),[],1);
etkin = sqrt(trapz(t,tauMotor.^2)/t(end));
fark = max(abs(tauNE-tauEL),[],'all');
fprintf('Newton-Euler / Euler-Lagrange en büyük fark %.4g N*m.\n',fark);
disp(table((1:6)',tepe',etkin','VariableNames',{'Eklem','MotorTepe_Nm','MotorRMS_Nm'}));
if fark>1e-5*max(1,max(abs(tauNE),[],'all')), warning('Tork hesaplarını kontrol et.'); end
if animasyon
    figure('Name','Eklem torkları','Color','w');
    for i=1:6
        subplot(3,2,i);
        plot(t,tauNE(:,i),'-',t,tauEL(:,i),'--',t,G(:,i),':','LineWidth',1.4);
        grid on; xline(yaklasma,':','A'); ylabel(sprintf('J%d (N m)',i)); xlabel('t (s)');
        if i==1, legend('Newton-Euler','Euler-Lagrange','Yerçekimi'); end
    end
end
if animasyon
    fig = figure('Name','6 eksenli robot kolu','Color','w','Position',[80 80 1120 660]);
    ax = subplot(1,3,1:2); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    r = max(300,max(abs(P(1:2,:,:)),[],'all')+100);
    xlim(ax,[-r r]); ylim(ax,[-r r]); zlim(ax,[0 max(P(3,:,:),[],'all')+130]);
    view(ax,32,24); xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
    plot3([A(1) B(1)],[A(2) B(2)],[A(3) B(3)],'k--o');
    text(A(1),A(2),A(3)+30,'A'); text(B(1),B(2),B(3)+30,'B');
    kol = plot3(ax,nan,nan,nan,'-o','Color',[.93 .48 .04],'LineWidth',6,'MarkerFaceColor',[.11 .15 .22]);
    iz = plot3(ax,nan,nan,nan,'Color',[.03 .56 .54],'LineWidth',2);
    g = subplot(1,3,3); plot(g,t,rad2deg(q),'LineWidth',1.4); grid(g,'on');
    legend(g,'J1','J2','J3','J4','J5','J6','Location','best','AutoUpdate','off');
    xlabel(g,'Zaman (s)'); ylabel(g,'Eklem açısı (°)'); xlim(g,[0 t(end)]);
    xline(g,yaklasma,':','A'); imlec=xline(g,0,'r-');
    baslangic=tic;
    for k=1:length(t)
        if ~isgraphics(fig), break; end
        set(kol,'XData',P(1,:,k),'YData',P(2,:,k),'ZData',P(3,:,k));
        set(iz,'XData',tcp(1:k,1),'YData',tcp(1:k,2),'ZData',tcp(1:k,3));
        imlec.Value=t(k);
        title(ax,sprintf('HOME → A → B    %.2f s    X %.1f    Y %.1f    Z %.1f mm',t(k),tcp(k,:)));
        drawnow; pause(max(0,t(k)-toc(baslangic)));
    end
end
function s=polinom(u)
    s=u.^3.*(10-15*u+6*u.^2);
end
function [p,z,c,I]=geometri(q,L,D)
    [P,~,~,R]=ileri(q,L);
    p=P/1000; z=reshape(R(:,3,1:6),3,6);
    c=zeros(3,6); I=zeros(3,3,6);
    for i=1:6
        A=R(:,:,i+1);
        c(:,i)=p(:,i+1)+A*D.c(i,:)';
        I(:,:,i)=A*diag(D.I(i,:))*A';
    end
end
function tau=newtonEuler(q,v,a,L,D)
    [p,z,c,I]=geometri(q,L,D);
    w=zeros(3,1); al=w; ao=[0;0;D.g];
    F=zeros(3,6); N=F; tau=zeros(1,6);
    for i=1:6
        dw=z(:,i)*v(i);
        al=al+z(:,i)*a(i)+cross(w,dw); w=w+dw;
        r=c(:,i)-p(:,i);
        F(:,i)=D.m(i)*(ao+cross(al,r)+cross(w,cross(w,r)));
        N(:,i)=I(:,:,i)*al+cross(w,I(:,:,i)*w);
        r=p(:,i+1)-p(:,i);
        ao=ao+cross(al,r)+cross(w,cross(w,r));
    end
    f=D.yuk*ao; n=zeros(3,1);
    for i=6:-1:1
        n=n+cross(p(:,i+1)-p(:,i),f)+N(:,i)+cross(c(:,i)-p(:,i),F(:,i));
        f=f+F(:,i); tau(i)=z(:,i)'*n;
    end
end
function [M,V]=enerji(q,L,D)
    [p,z,c,I]=geometri(q,L,D);
    c(:,7)=p(:,7); m=[D.m D.yuk]; V=D.g*c(3,:)*m';
    M=zeros(6);
    for i=1:7
        h=1:min(i,6); W=z(:,h);
        J=cross(W,c(:,i)-p(:,h),1);
        M(h,h)=M(h,h)+m(i)*(J'*J);
        if i<=6, M(h,h)=M(h,h)+W'*I(:,:,i)*W; end
    end
end
function [G,Cv,Ma]=eulerLagrange(q,v,a,L,D)
    M=enerji(q,L,D); Ma=(M*a')'; h=1e-5;
    G=zeros(1,6); Cv=G; dM=zeros(6,6,6);
    for k=1:6
        dq=zeros(1,6); dq(k)=h;
        [Mp,Vp]=enerji(q+dq,L,D); [Mn,Vn]=enerji(q-dq,L,D);
        dM(:,:,k)=(Mp-Mn)/(2*h); G(k)=(Vp-Vn)/(2*h);
    end
    % d(M*v)/dt - dK/dq, ivme katkısı Ma içinde
    for k=1:6
        Cv=Cv+v(k)*(dM(:,:,k)*v')';
        Cv(k)=Cv(k)-0.5*v*dM(:,:,k)*v';
    end
end
function R=yon(rpy)
    c=cosd(rpy); s=sind(rpy);
    R=[c(3) -s(3) 0;s(3) c(3) 0;0 0 1]*[c(2) 0 s(2);0 1 0;-s(2) 0 c(2)]*[1 0 0;0 c(1) -s(1);0 s(1) c(1)];
end
function R=donus(A,B,u)
    % En kısa dönme yolu, eksen-açı formunda
    D=A'*B; a=acos(max(-1,min(1,(trace(D)-1)/2)));
    if a<1e-9, R=A; return; end
    if pi-a<1e-6
        [V,E]=eig((D+D')/2); [~,i]=max(diag(E)); n=V(:,i);
        [~,i]=max(abs(n)); n=n*sign(n(i));
    else
        n=[D(3,2)-D(2,3);D(1,3)-D(3,1);D(2,1)-D(1,2)]/(2*sin(a));
    end
    K=[0 -n(3) n(2);n(3) 0 -n(1);-n(2) n(1) 0];
    R=A*(eye(3)+sin(u*a)*K+(1-cos(u*a))*K*K);
end
function [P,T,T03,R]=ileri(q,L)
    % Standart DH. Mekanik omuz sıfırı dik, dolayısıyla theta2 = q2 + pi/2.
    d=[L(1) 0 0 L(3) 0 L(4)]; a=[0 L(2) 0 0 0 0];
    al=[1 0 1 -1 1 0]*pi/2; q(2)=q(2)+pi/2;
    T=eye(4); P=zeros(3,7); R=repmat(eye(3),1,1,7);
    for i=1:6
        c=cos(q(i)); s=sin(q(i)); v=cos(al(i)); w=sin(al(i));
        T=T*[c -s*v s*w a(i)*c; s c*v -c*w a(i)*s; 0 w v d(i); 0 0 0 1];
        P(:,i+1)=T(1:3,4); R(:,:,i+1)=T(1:3,1:3);
        if i==3,T03=T;end
    end
end
function q=coz(p,R,L,ref,lim,sec)
    b=p'-L(4)*R(:,3); r=hypot(b(1),b(2)); h=b(3)-L(1);
    K=(r*r+h*h-L(2)^2-L(3)^2)/(2*L(2)*L(3));
    assert(abs(K)<=1+1e-9,'Bilek merkezi erişim alanı dışında.');
    K=max(-1,min(1,K)); eniyi=inf;
    for i=0:7
        if sec>0 && i+1~=sec, continue; end
        arka=floor(i/4); e=(-1)^mod(floor(i/2),2); w=(-1)^mod(i,2);
        t1=atan2(b(2),b(1)); if r<1e-8,t1=ref(1);end
        t1=t1+pi*arka;
        t3=atan2(K,e*sqrt(max(0,1-K*K)));
        t2=atan2(h,(-1)^arka*r)-atan2(-L(3)*cos(t3),L(2)+L(3)*sin(t3))-pi/2;
        [~,~,T]=ileri([t1 t2 t3 0 0 0],L); M=T(1:3,1:3)'*R;
        s=hypot(M(1,3),M(2,3)); t5=atan2(w*s,M(3,3));
        if s<1e-9
            t4=ref(4); t6=atan2(M(2,1),M(1,1))-t4;
        else
            t4=atan2(w*M(2,3),w*M(1,3)); t6=atan2(w*M(3,2),-w*M(3,1));
        end
        v=[t1 t2 t3 t4 t5 t6]; v=atan2(sin(v),cos(v));
        for j=1:6
            aday=v(j)+[0 -2*pi 2*pi]; aday=aday(abs(aday)<=lim(j)+1e-8);
            if ~isempty(aday),[~,k]=min(abs(aday-ref(j)));v(j)=aday(k);end
        end
        if all(abs(v)<=lim+1e-8) && norm(v-ref)<eniyi
            q=v; eniyi=norm(v-ref);
        end
    end
    assert(isfinite(eniyi),'Uygun çözüm yok. Otomatik dal seçimi için dal=0 kullan.');
    [~,T]=ileri(q,L);
    assert(norm(T(1:3,4)-p')<1e-3 && norm(T(1:3,1:3)-R)<1e-6,'Ters kinematik doğrulanamadı.');
end
`;
  }
}
if(typeof module!=="undefined") module.exports=SixExport;
