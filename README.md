# 6 eksenli robot kolu

`index.html` dosyasını WebGL destekleyen bir tarayıcıda aç. Simülatör internet ve paket kurulumu gerektirmez. Windows'ta `start_simulator.bat` aynı sayfayı varsayılan tarayıcıda açar.

## İlk deney

1. Başlangıç görünümünde kol A noktasında bekler. **Home** ile mekanik sıfıra dön. **Oynat** ile HOME → A → B hareketini izle. A ve B etiketleri ilgili duruşlara gider.
2. Bir eklem sürgüsünü hareket ettir veya modelin bir parçasını seç. **Dene** o eklemi kısa süre döndürür. Bir pozu saklamak için **A Konumu ata** veya **B Konumu ata** düğmesini kullan. Atama, uç konumu ve yönelimini saklar. Ters çözüm farklı bir duruş seçebilir.
3. **Hedefler** bölümüne A ve B için mm cinsinden X, Y, Z ve derece cinsinden roll, pitch, yaw gir. Açı sırası Rz(yaw) · Ry(pitch) · Rx(roll). Aşağı bakan takım için örnek giriş (180°, 0°, 0°). **Yolu hesapla** ile doğrula.
4. **Ders rehberi** içindeki üçüncü deneyde doğrusal kaynak ve eklem hareketini karşılaştır. Mavi çizgi seçili hareket, turuncu çizgi diğer yöntemdir. A ve B aynıyken aradaki yolların nasıl ayrıldığına bak.
5. **Hesaplar** sekmesinde DH tablosunu, dönüşüm matrislerini, A için alternatif çözüm dallarını, Jakoben ve yük kestirimini incele. Çözüm seçimi tüm yolu yeniden doğrular. Hesap raporu açıları, konumu, hızı ve hareket kabiliyetini metin olarak verir.
6. **Grafikler** üzerinde bir ana tıkla. Robot ve zaman çizgisi o ana gider. **Kod üretici** kayıtlı planı MATLAB veya Arduino dosyasına dönüştürür.

Kamera fareyle döner, tekerlekle yakınlaşır. Katman menüsünde zemin, hedefler, DH eksenleri, A/B duruşları ve bilek erişim küresi bulunur. 1–6 tuşları ilgili eklemi seçer. Boşluk oynatır, sağ ve sol oklar 0,05 saniyelik adım atar.

## Model ve birimler

Varsayılan boyutlar ayarlardan değiştirilebilir. Mekanik sıfırda omuz diktir. İkinci satırdaki 90° ofset sayesinde HOME konumundaki uç (530, 0, 750) mm'dedir. Bu referans bir sensör ölçümü değildir.

| Eksen | θ | d (mm) | a (mm) | α | Eklem aralığı |
|---|---|---:|---:|---:|---:|
| J1 | q₁ | 350 | 0 | 90° | ±180° |
| J2 | q₂ + 90° | 0 | 400 | 0° | ±120° |
| J3 | q₃ | 0 | 0 | 90° | ±150° |
| J4 | q₄ | 380 | 0 | −90° | ±180° |
| J5 | q₅ | 0 | 0 | 90° | ±120° |
| J6 | q₆ | 150 | 0 | 0° | ±360° |

Standart DH dönüşümü Rz(θ) · Tz(d) · Tx(a) · Rx(α) kullanılır. İlk üç eklem bilek merkezini konumlandırır. Son üç eksen bilekte kesişir. Bazı çerçevelerin orijinleri aynıdır. J6 dönüşü takım ekseninin üstündeki uç noktasını ötelemez.

HOME → A bölümü 2,5 saniyede beşinci derece polinom izler. A → B için beşinci derece, üçüncü derece, yamuk hız ve doğrusal hareket seçenekleri vardır. Doğrusal harekette yönelim küresel interpolasyonla değişir. Hesap 81 ve 161 konum kullanır. Ortak A örneği bir kez saklandığı için toplam 241 örnek vardır. Oynatma katsayısı yalnızca ekrandaki gösterimi etkiler.

## Torku adım adım incele

**Tork → Deney** sekmesinde J2’yi Home konumuna getir. Açılar sabittir. İvme ve hız sıfırken bile omuz ağırlığı taşımalıdır. Varsayılan kolun kütlesi 50,1 kg, uç yükü 3 kg. Omuzun tutma torku yüksüz 48,64 N·m, yüklü 64,24 N·m çıkar. Aradaki farkı elle de bulabilirsin. Ağırlık 3 × 9,81 = 29,43 N ve kuvvet doğrultusunun omuz eksenine uzaklığı 0,53 m olduğundan ek tork 15,60 N·m olur. J1 dik olduğu için aynı ağırlığın J1 çevresindeki torku sıfırdır.

**Tork → Torklar** tablosunda J2’ye tıkla. Seçili eklemin grafiği ve iki hesabın anlık sonuçları görünür. **Tepeye git** ile mutlak torkun en yüksek olduğu örneği gör. Varsayılan parça taşıma hareketinde J2 için 6,125 s anında yaklaşık 149,53 N·m, tüm yol boyunca 109,26 N·m etkin tork elde edilir. RMS, tork karesinin zaman ortalamasının kareköküdür. Hesap, ardışık örnekler arasında trapez kuralını kullanır. Tepe ve RMS yalnızca HOME → A → B hareketine aittir. Bekleme, tutma ve dönüş süreleri hesaba katılmaz. Grafikteki çizgiler üst üste gelebilir. Gösterge etiketlerine dokunarak eğrileri gizleyebilirsin.

**Tork → Kütleler** bölümünde sarı noktalar bağlantıların kütle merkezlerini, mavi nokta takım ucundaki yükü gösterir. Aşağı bakan oklar temsili ağırlık yönleridir. Uç yükü tüm hareket boyunca sabit bir nokta kütledir. Her bağlantı için kütleyi kg, merkez koordinatlarını o bağlantının yerel DH takımında mm ve kütle merkezindeki ataletleri kg·m² olarak gir. Atalet tensörünün yerel eksenlerde köşegen olduğu kabul edilir. Örnek kütle ve ataletler ölçülmemiştir. Eski Izz değerleri başlangıçta üç eksene de uygulanır. Kütleyi değiştirdiğinde atalet kendiliğinden değişmez. Değerler sayfa yenilenene kadar korunur. Katsayılar ve senaryo MATLAB dosyasına aktarılır.

**Eklem ve motor** için ayrı torklar gösterilir. İdeal redüktörde N motor devri bir eklem devrine karşılık gelir. Motor torku τ/N ve motor açısal hızı N·q̇ olur. Örneğin 10 kat redüksiyon, aynı hareket için motor hızını on katına çıkarır. Sürtünme, redüktör kayıpları, rotor ataleti, kablo kuvvetleri, temas yükleri ve sürücü sınırları modelde yoktur. Bu sonuçlarla tek başına gerçek motor seçimi veya fiziksel güvenlik doğrulaması yapılamaz.

### Açı, hız ve tork arasındaki ilişki

Ters kinematik hedef konum ve yönelime karşılık gelen açıları bulur. Eklem profillerinde zaman fonksiyonu `s(t)` ile `q = qA + (qB − qA) s(t)` yazılır. Hız ve ivme, bu fonksiyonun birinci ve ikinci türevlerinden gelir. LIN yolunda her konumda ters kinematik çözülür. Eklem hız ve ivmeleri ortalanmış sonlu farklardan bulunur, uç noktalar sıfır alınır. Jakoben eklem hızlarından takım hızını verir. **Deney** sekmesindeki sürgü iki farklı sürede aynı konumu karşılaştırır. Süre yarıya inince hız iki katına, ivme dört katına çıkar. Yerçekimi aynı kalır. Üçüncü derece ve yamuk profillerde ivme sıçramaları olabilir. Elle kontrol ve Dene sırasında her poz bir statik duruş sayılır. Zaman çizgisinde duraklatmak ise o andaki planlı hız ve ivmeyi korur.

Hesaplanan tork, planı tam izlemek için gereken eklem torkudur. İki yöntem aynı DH geometrisini ve fiziksel parametreleri kullanır.

- [Newton–Euler](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-3-newton-euler-inverse-dynamics/) tabandan uca açısal hız, açısal ivme ve merkez ivmesi hesaplar. Uçtan tabana kuvvetleri ve momentleri toplar, momentleri eklem eksenlerine yansıtır.
- [Euler–Lagrange](https://modernrobotics.northwestern.edu/nu-gm-book-resource/chapter-8-1-lagrangian-formulation-of-dynamics-part-1-of-2/) yöntemi `L = K − V` ile başlar. Merkez Jakobenleriyle kütle matrisi M ve yüksekliklerden V elde edilir. Açı türevleri ±0,00001 rad merkezi farkla hesaplanır. Sonuç `τ = M(q)q̈ + C(q,q̇)q̇ + G(q)` olur. Terimler sırasıyla ivme, hız çarpımları ve yerçekimi etkileridir. Hareketin bir eklemindeki değişiklik diğer eklemlerin torkunu da etkileyebilir.
- **CSV** her örnek için açıyı rad, hızı rad/s, ivmeyi rad/s², her iki yöntemin torklarını, üç tork bileşenini ve ideal motor mili torkunu N·m olarak kaydeder. İki yöntemin küçük sayısal farkı denklemlerin tutarlılığını sınar. Modelin fiziksel doğruluğu ölçüm gerektirir.

### Laplace ve geri besleme

**Tork → PID’ye giriş** tek bir sanal eklem için 10° açı hedefi verir. P, PD ve PID düğmelerini sırayla seç. İkinci saniyede eklenen sabit karşı torku açıp kapat. Aşımı ve 10. saniyedeki hatayı karşılaştır. Örnekte hata hedef açıdan hesaplanan açıyı çıkararak bulunur. P mevcut hataya, I biriken hataya tepki verir. D ölçülen açının değişim hızına karşı koyar. [MathWorks PID açıklaması](https://www.mathworks.com/help/simulink/slref/pidcontroller.html) farklı gerçekleşimleri gösterir.

Bu küçük deneyde yerçekimi dengelenmiş, eklem ataleti J ve viskoz sürtünme katsayısı b sabittir. [Dönme hareketi modelinden](https://ocw.mit.edu/courses/2-004-systems-modeling-and-control-ii-fall-2007/lecture03.pdf#page=22) `Jq̈ + bq̇ = τ` elde edilir. Sıfır başlangıç koşullarında Laplace dönüşümüyle torktan açıya aktarım fonksiyonu `Q(s)/T(s) = 1/(Js² + bs)` olur. Deneyde zaman alanında 1 ms adım kullanılır. Bu kazançlar yalnızca ders örneğidir. 3B kol planlı açıları izler. Altı motorun ileri dinamiği, enkoder geri bildirimi ve kapalı çevrim sürücü kontrolü eklenmemiştir.

## Kod aktarımı

- **MATLAB** dosyası `matlab/robot_arm_simulator.m`. A ve B, boyutlar ve profil başta yer alır. Betik ters kinematiği yeniden hesaplar ve ileri kinematikle denetler. `qd`, `qdd`, `tauNE`, `tauEL`, `tauMotor`, `G`, `Cv` ve `Ma` dizilerini oluşturur. Torkları her eklem için çizer. `dal = 0` otomatik seçim yapar. `animasyon = false` çizimi kapatır. R2024b'de test edildi.
- **Arduino** dosyası `arduino/robot_arm_controller/robot_arm_controller.ino`. Kart tarafında webde hesaplanan 241 nokta 0,02° birimle flash bellekte saklanır. Hedef değiştiğinde yeniden dışa aktar. Uno R3, klasik Nano ve Mega için doğrudan pin veya PCA9685 kanal eşlemesi, yön, merkez ve limit ayarları bulunur. Doğrudan bağlantıda Servo, PCA9685 için Adafruit PWM Servo Driver kütüphanesi gerekir. Yalnızca Uno R3 ve Servo seçeneği AVR derleyicisiyle doğrulandı.
- Seri monitörde 115200 baud ve yeni satır kullanılır. Başlangıçta hareket yoktur. İlk HOME merkez komutlarını gönderir. A ve B kayıtlı yol üzerinden hareket eder. AUTO bir kez HOME → A → B çalıştırır. STOP yeni adımları durdurur ve son komutu tutar. Serbest koordinatlı GO komutu yeni sürümde yoktur. Hedefler simülatörde doğrulanır.
- **Sınırlar**. Yazılım örneklerdeki erişimi, eklem aralıklarını, mafsal merkezlerinin ve takım ucunun zeminin altında kalmasını ve büyük açısal sıçramaları denetler. Gövde çarpışması, çevre engelleri, gerçek motor kapasitesi, darbe aralığı, kayıp hareket ve gerçek konum geri bildirimi doğrulanmaz. Servo açıları ve 1000–2000 µs darbe aralığı örnektir. Fiziksel kurulum test edilmedi. STOP bir donanım acil durdurucusu değildir. Yükler bölümündeki varsayımsal boru kesitleri ders içindir.

## Dosyalar ve test

- `js/robot-kinematics.js` ortak matematik işlemlerini içerir. `js/six/arm.js` altı eksenli modeli, doğrulamayı ve yörüngeyi yönetir. `js/six/dynamics.js` iki bağımsız tork hesabını, `js/six/torque-panel.js` tork ekranını ve tek eklem deneyini içerir.
- `js/six/model.js` ile `js/six/view.js` 3B parçaları, ışıkları, kamerayı ve yolları oluşturur. `js/six/ui.js` dersler ve kontrolleri, `js/six/export.js` kod çıktılarını yönetir.
- `vendor/` çevrimdışı Three.js, OrbitControls, Chart.js, KaTeX, Manrope ve IBM Plex Mono dosyalarını ve lisanslarını içerir.
- `klasik.html` önceki 3–5 eksen ekranını açar. Eski bağımsız betikler `matlab/klasik/` ve `arduino/klasik/` altında korunur. Eski hesaplar bu sürümde düzeltilmedi. Bu çıktıları fiziksel robotta doğrulanmış kabul etme.

Node.js ile proje dizininden `node --test tests/arm.test.cjs tests/dynamics.test.cjs` komutunu çalıştır. Varsayılan örnek dosyaları güncellemek gerektiğinde `node tests/examples.cjs --write` komutu iki ana örnek dosyayı yeniden yazar.
