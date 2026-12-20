# Distributed-ROS-2-Robotics-with-Timing-and-Fault-Resilience

**Distributed ROS 2 Robotics with Timing and Fault Resilience**
Robot Tasarımı ve Uygulamaları (2026–2027) · **Konu No: 24** · Alan: Distributed Robotics & Real-Time Systems

**Grup G02:** Fatih Soyer · Batuhan Özdemir · Yusuf Pehlivan · Yasin Can Keleş · Eren Bozacı · Ali Caner Tunç

> **Durum (2026-12-18):** Kod, simülasyon, birim testleri, deney paketi (106 koşu + QoS kıyaslaması), sonuç tabloları,
> şekiller ve teorik rapor tamamlandı. Ubuntu 22.04 ve ROS 2 Humble üzerinde RViz doğrulandı. Üyelerin CV'leri henüz eklenmedi.
> Ayrıntı için [İlerleme Günlüğü](#9-yol-haritası-ve-ilerleme-günlüğü).

### RViz2 ile canlı simülasyon

![RViz2 ekranında fabrika haritası, robotun konumu, lidar taraması ve planlanan rota](assets/rviz_humble.png)

Ubuntu 22.04 ve ROS 2 Humble üzerinde çalışan dağıtık simülasyondan alınan ekran görüntüsü.
Mavi çizgi robotun planlanan rotasını (`/plan`), kırmızı noktalar lidar ölçümlerini (`/scan`) gösterir.

| Kontrolcü çöktü — guard **var** | Kontrolcü çöktü — guard **yok** |
|---|---|
| ![guard var](assets/kill_controller_guard.gif) | ![guard yok](assets/kill_controller_noguard.gif) |
| 157 ms'de tespit, 0,43 m'de güvenli duruş, yeniden başlatma sonrası görev sürüyor | Robot son komutla 4,7 m sürüyor, 6 çarpışma |

---

## 1. Amaç, problem tanımı ve kapsam

Bir robotun perception, localization, mapping, planning ve control bileşenleri ayrı düğümlerde çalışır. Bu
proje, tek bilgisayardaki ideal çalışma ile dağıtık bir robot sisteminin karşılaştığı gerçek zamanlı
sorunları **tek bir otonom görev** üzerinde inceler: gecikme, jitter, bant genişliği paylaşımı, dolan
kuyruklar, saat kayması ve bir düğümün çöküp yeniden başlaması robotun hareket güvenliğini nasıl etkiler ve
sistem buna nasıl dayanır?

Görev: 24 × 14 m'lik bir fabrika katında, kat planında olmayan paletler ve hareketli bir yük arabası varken
yol noktalarını sırayla ziyaret eden diferansiyel sürüşlü bir mobil robot.

![Tam görev](assets/demo_distributed.gif)

**İş paketleri**

| İP | İçerik | Durum |
|---|---|---|
| İP1 | Simülasyon: robot, lidar, odometri, dünya | tamam |
| İP2 | Otonomi zinciri: algılama, EKF konum kestirimi, haritalama, A* planlama, yol takibi | tamam |
| İP3 | Güvenlik bekçisi (guard), kademeli bozulma, checkpoint ile toparlanma | tamam |
| İP4 | Dört yerleşim kipi ve ağ bağlantısı emülatörü | tamam |
| İP5 | Hata enjeksiyonu ve deney çalıştırıcısı, izleme/tanılama | tamam |
| İP6 | Deney paketi (E1–E11 + QoS kıyaslama) ve analiz | tamam |
| İP7 | Teorik rapor | tamam |
| İP8 | CV'ler, Ubuntu doğrulaması | Humble demosu ve RViz doğrulandı. CV dosyaları bekleniyor. |

**Kapsam dışı:** gerçek donanım, birden çok fiziksel makine, fizik tabanlı simülasyon, sert gerçek zaman güvencesi
(bkz. [rapor §6.5](docs/rapor.md#65-sınırlılıklar)).

## 2. Yöntemler ve algoritmalar

| Bileşen | Yöntem |
|---|---|
| Konum kestirimi | EKF: odometri tahmini + reflektör menzil–kerteriz düzeltmesi, gecikmiş ölçüm desteği |
| Haritalama | Log-odds occupancy grid (kat planı ön bilgi) |
| Planlama | 8-komşuluklu A* + engele yakınlık maliyeti + görüş hattı kısaltma, 1 Hz yeniden planlama |
| Yol takibi | Regulated Pure Pursuit, 20 Hz |
| Güvenlik | Durum makinesi (NOMINAL → DEGRADED → SAFE_STOP) + fren mesafesi hız sınırı |
| Hata tespiti | Varış gözcüsü, veri yaşı denetimi, DDS Deadline/Liveliness olayları, heartbeat |
| Toparlanma | Yeniden başlatma, durum checkpoint'i, TRANSIENT_LOCAL konular |
| Ağ emülasyonu | Bant genişliği kuyruğu (FIFO / öncelikli) + gecikme + jitter + kayıp + kesinti |

## 3. Yöntem seçim gerekçeleri ve alternatifler

Özet (ayrıntı: [`docs/rapor.md` §3.4](docs/rapor.md)):

- **EKF** (alternatif: parçacık filtresi, scan matching): düşük işlem yükü; kovaryansı guard'a "konum ne
  kadar güvenilir" bilgisini verir.
- **A\*** (alternatif: Dijkstra, RRT\*, Hybrid-A\*): ızgarada en kısa yol garantisi, ~5 ms planlama süresi.
- **Pure Pursuit** (alternatif: DWA, MPC, PID): tek parametreli ve kararlı; engel güvenliği guard'dadır.
- **Kural tabanlı guard** (alternatif: öğrenme tabanlı anomali tespiti): deterministik ve test edilebilir.
- **Hafif 2B simülatör** (alternatif: Gazebo): ölçülen büyüklük ROS 2 iletişim/zamanlama davranışıdır; fizik
  motorunun işlemci yükü ve zamanlama gürültüsü ölçümü kirletir. Simülatör standart ROS 2 arayüzlerini
  kullandığı için otonomi düğümleri değiştirilmeden Gazebo'ya taşınabilir.
- **Uygulama katmanı ağ emülatörü** (alternatif: `tc netem`): geliştirme ortamı Windows; her platformda aynı
  çalışır ve deney sırasında anlık ayarlanır.

## 4. Sistem mimarisi ve çalışma akışı

```mermaid
flowchart LR
    SIM[sim] -- /scan --> PER[perception]
    SIM -- /odom --> LOC[localization]
    PER -- /landmarks --> LOC
    PER -- /scan_filtered --> MAP[mapping]
    LOC -- /pose --> MAP & PLN & CTL
    MIS[mission] -- /goal --> PLN[planner]
    MAP -- /map --> PLN
    PLN -- /plan --> CTL[controller]
    CTL -- /cmd_vel_nav --> GRD[guard]
    SIM -. "/scan (bağımsız kanal)" .-> GRD
    GRD == /cmd_vel ==> SIM
```

Her düğüm ayrı bir süreçtir. Her mesajın zaman damgası türediği **ölçüm anını** taşır; böylece zincirin her
noktasında `şimdi − stamp` uçtan uca veri yaşını verir. Guard, kontrolcü ile motor arasındaki son savunma
hattıdır: veri bayatlarsa hızı düşürür, akış kesilirse durdurur.

Yerleşim kipleri: `central` (tek süreç), `distributed` (süreç başına düğüm), `split_edge` (kontrol döngüsü
robotta), `split_cloud` (kontrol döngüsü ağ üstünden). Tam diyagramlar, konu/QoS tablosu ve guard durum
makinesi: [`docs/mimari.md`](docs/mimari.md).

## 5. Geliştirme araçları ve simülasyon ortamı

ROS 2 Humble · Python 3 / `rclpy` · Fast DDS ve Cyclone DDS · `colcon` · NumPy, SciPy, pandas,
Matplotlib · RViz2 · pytest. Geliştirme ve ölçüm: Windows 11, 20 mantıksal çekirdek, 16 GB RAM.
Simülasyon: `simulation/r2g_sim` (100 Hz kinematik, 360 ışınlı lidar, kayan odometri, çarpışma tespiti),
dünya tanımı `simulation/r2g_sim/worlds/factory.yaml`.

## 6. Klasör düzeni

| Yol | İçerik |
|---|---|
| `src/r2g_core/` | Otonomi düğümleri ve algoritmalar |
| `src/r2g_chaos/` | Ağ emülatörü, CPU yükü, QoS kıyaslama |
| `src/r2g_bringup/` | Launch dosyası, parametreler, RViz ayarı, yerleşim tabloları |
| `simulation/` | Simülatör düğümü ve dünya dosyası |
| `scripts/` | Deney çalıştırıcı, analiz, GIF üretici |
| `scenarios/` | Deney senaryoları (`suite.yaml`, `demo_distributed.yaml`) |
| `tests/` | Algoritma ve deney yönetimi testleri |
| `docs/` | [Teorik rapor](docs/rapor.md) ve [mimari belgesi](docs/mimari.md) |
| `results/` | `summary.csv`, `tables/`, `figures/`, `qos_bench/`, `runs/` (koşu başına özet ve grafikler) |
| `references/` | Kaynakça |
| `cv/` | Grup üyelerinin CV'leri (**henüz eklenmedi**) |
| `assets/` | Tanıtım GIF'leri |
| Paketlerdeki `package.xml` dosyaları | Bağımlılıklar |

## 7. Kurulum ve çalıştırma

Ubuntu 22.04, ROS 2 Humble Desktop ve Bash kullanın. Dört ROS 2 paketi aynı
çalışma alanında derlenir. Simülasyon için Python ortamı oluşturmanız gerekmez.

### İlk kurulum

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep git
# rosdep daha önce başlatılmadıysa bir kez sudo rosdep init çalıştırın.
rosdep update
mkdir -p ~/r2g_ws/src
cd ~/r2g_ws
git clone https://github.com/erenbozaci/Distributed-ROS-2-Robotics-with-Timing-and-Fault-Resilience.git src/r2g
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

Depoyu zaten indirdiyseniz doğrudan depo kökünde de derleyebilirsiniz.
Bu durumda bağımlılık ve derleme komutlarına hem `src` hem `simulation` dizinlerini verin.

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src simulation --ignore-src -r -y
colcon build --base-paths src simulation --symlink-install
```

### Başlatma

Her yeni terminalde derleme yaptığınız dizinde aşağıdaki komutları çalıştırın.
Varsayılan olarak dağıtık simülasyon ve RViz açılır. Çıkmak için Ctrl+C kullanın.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch r2g_bringup r2g.launch.py
```

Grafik ekranı olmayan sistemlerde aşağıdaki komutu kullanın.

```bash
ros2 launch r2g_bringup r2g.launch.py rviz:=false monitor_table:=true
```

`mode` için `distributed`, `central`, `split_edge` veya `split_cloud` seçebilirsiniz.
Tüm seçenekleri görmek için `ros2 launch r2g_bringup r2g.launch.py --show-args` çalıştırın.

### İsteğe bağlı deneyler ve testler

Aşağıdaki komutları ROS ortamı yüklüyken depo kökünde (ilk kurulumda
`~/r2g_ws/src/r2g`) çalıştırın. Deney sırasında aynı ROS alanında başka bir
simülasyon açık bırakmayın. Her satır ayrı bir çalıştırma örneğidir.

```bash
sudo apt install python3-pytest python3-psutil python3-pandas python3-matplotlib python3-pil ros-humble-rmw-cyclonedds-cpp
python3 -m pytest -q tests
python3 scripts/run_experiment.py --scenario scenarios/demo_distributed.yaml
python3 scripts/run_suite.py
python3 scripts/qos_bench.py
python3 scripts/analyze.py
python3 scripts/render_gif.py results/runs/demo_distributed assets/demo.gif
```

E10 deneyinde yüksek süreç önceliği için Linux'ta `CAP_SYS_NICE` gerekebilir.

## 8. Test, deney, metrik ve örnek çıktılar

- **Birim testleri:** `tests/test_algorithms.py` — dünya/ışın izleme, EKF, A*, harita, yol takibi, guard durum
  makinesi ve ağ modelini kapsar. `tests/test_runner.py` çıktı korumasını ve deney seçimini sınar.
- **Metrikler:** görev başarısı ve süresi, çarpışma sayısı, en küçük engel açıklığı, uçtan uca döngü veri yaşı,
  kontrol periyodu jitter'ı, konum hatası, guard durum oranları, hata tespit/durdurma/toparlanma süreleri,
  duruş mesafesi, CPU ve bellek kullanımı, throughput ve kayıp.
- **Deney paketi:** [`scenarios/suite.yaml`](scenarios/suite.yaml) — 11 deney, 106 koşu; ayrıca 28 koşuluk QoS
  mikro-kıyaslaması. Özet tablo: [`results/summary.csv`](results/summary.csv), deney tabloları:
  [`results/tables/`](results/tables), şekiller: [`results/figures/`](results/figures).
- **Her koşunun çıktısı** (`results/runs/<deney>/<koşu>/`): `summary.json`, `timeline.png`, `trajectory.png`,
  `events.csv`, `params.yaml`. Düğüm başına ham CSV kayıtları (≈ 60 MB) depoya konmadı.
  `python3 scripts/run_suite.py` özeti bulunan koşuları atlar. Ham veriyi yeniden üretmek için
  `python3 scripts/run_suite.py --force` kullanın. Tek deney için `--only E1` ekleyebilirsiniz.
  Önceki koşu aynı üst dizindeki `.backups/` altında saklanır. `python3 scripts/analyze.py` mevcut özetlerle çalışır.

### Başlıca sonuçlar

Ayrıntı, tablolar ve yorum: [`docs/rapor.md` §5–§6](docs/rapor.md#5-bulgular). Ölçümler tek bir Windows 11
dizüstü bilgisayarda alındı; E3–E8 tek tekrarlıdır.

**Yerleşim karşılaştırması (E1, hatasız, 3 tekrar)**

| Yerleşim | Döngü veri yaşı [ms] | Kontrol jitter p99 [ms] | CPU [%] | Bellek [MB] |
|---|---|---|---|---|
| Merkezi, tek iş parçacıklı executor | 32,0 ± 1,2 | 9,15 | 53 | 117 |
| Merkezi, çok iş parçacıklı executor | 130,6 ± 66,8 (1/3 başarısız) | 98,4 | 98 | 119 |
| Dağıtık (9 süreç) | 45,7 ± 9,0 | 1,84 | 54 | 676 |
| Robot + edge (20 ms hat) | 51,0 ± 19,1 | 1,79 | 60 | 749 |
| Robot + bulut (20 ms hat) | 106,3 ± 7,9 | 1,79 | 48 | 749 |

![E1](results/figures/E1_deployment.png)

**Düğüm çökmesi (E7)**

| Hata | Çarpışma | Tespit [ms] | Duruş mesafesi [m] | Görev |
|---|---|---|---|---|
| Kontrolcü çöktü | 0 | 157 (DDS olayı) | 0,43 | tamamlandı |
| Kontrolcü çöktü, guard yok | **6** | – | 4,73 | tamamlandı |
| Lokalizasyon çöktü | 0 | 300 (veri yaşı) | 0,62 | tamamlandı |
| Guard çöktü, sürücü gözcüsü yok | **1** | – | 4,52 | tamamlandı |
| Guard çöktü, sürücü gözcüsü var | 0 | – | 0,56 | tamamlandı |

![E7](results/figures/E7_node_crash.png)

**Diğer bulgular**

| Deney | Sonuç |
|---|---|
| E2 işlem yükü | 60 ms'lik algılama yükü tek süreçte kontrol jitter'ını 7 → 59 ms yapar, 120 ms'de görev başarısız; dağıtık yerleşimde etkisi yok (1,8 ms) |
| E3 / QoS kuyruk | Yavaş abonede `KEEP_LAST` 1 / 5 / 20 → işlenen tarama 49 / 451 / 1943 ms eski; RELIABLE ile BEST_EFFORT'un kayıp oranı aynı (%67,25) |
| E4 ağ gecikmesi | Kontrol döngüsü robottaysa 400 ms gecikmede görev tamam; ağ üstündeyse 200 ms'de 2,7 kat uzun, 400 ms'de duruyor. DDS Deadline 12 koşuda 0 olay üretti |
| E5 kayıp/kesinti | Robot+edge %60 kayıpta etkilenmiyor; robot+bulut %30'da 1,9 kat uzun, %60'ta başarısız |
| E6 bant genişliği | 64 kB FIFO kuyruk → 1,7 s gecikme, görev başarısız; 6 kB → 153 ms; öncelikli kuyruk → 91 ms |
| E8 saat kayması | Lidar saati 100 ms geride → konum hatası 4 kat; 100 ms ileride → harita güncellenmiyor, görev başarısız (çarpışma yok) |
| E9 DDS | Fast DDS (SHM/UDP) ve Cyclone DDS arasında bu iş yükünde zamanlama farkı ölçülmedi |
| E10 işlemci çekişmesi | Arka plan yükü görevi başarısız kılıyor; üç kritik sürece yüksek öncelik vermek sorunu gideriyor |
| E11 açılış keşfi | Fast DDS'te görev hemen başlarsa ilk plan 485 ms gecikiyor; Cyclone DDS'te 6,5 ms |

![E4](results/figures/E4_link_delay.png)

![Ağ gecikmesinde DEGRADED](assets/cloud_delay_degraded.gif)

## 9. Yol haritası ve İlerleme Günlüğü

**Kalan işler**

1. Beş üyenin CV'lerinin `cv/` klasörüne eklenmesi.
3. İsteğe bağlı: tek tekrarlı deneylerin (E3–E8) çoğaltılması; rapor §7'deki gelecek çalışma maddeleri.

| Tarih | Yapılan çalışma | Mevcut durum / sorun | Sonraki adım |
|---|---|---|---|
| 2026-11-15 | ROS 2 Jazzy ortamı kuruldu; simülatör, 9 düğüm, guard, ağ emülatörü, deney çalıştırıcı ve analiz betikleri yazıldı; birim testleri eklendi | Dört yerleşim kipinde görev çarpışmasız tamamlanıyor. Sorun: sert öldürülen süreçlerin bıraktığı Fast DDS paylaşımlı bellek artıkları sonraki koşuları bozdu; düzgün kapanış ve artık temizliği eklendi | Deney paketini koşturmak |
| 2026-11-15 | Deney paketi iki kez koşturuldu ve atıldı; nedenler bulundu ve giderildi: açılışta kilitlenen süreçler (sağlık denetimi + yeniden başlatma), zamanlayıcı çözünürlüğü kaybı (güç kısıtlamasından çıkış), kayıplı hatta tek seferlik hedef mesajının kaybı, görev başlangıcının keşfe göre kapılanması | 29 birim testi geçiyor; açılış keşfi ayrı bir deney (E11) olarak eklendi | Paketi üçüncü kez koşturmak |
| 2026-11-15 | 106 koşuluk paket ve QoS mikro-kıyaslaması tamamlandı; tablolar, şekiller, GIF'ler üretildi; raporun bulgular, tartışma ve sonuç bölümleri yazıldı; colcon derlemesi, `ros2 launch` ve RViz doğrulandı; Humble uyumluluk ekleri yapıldı | Tamamlandı. Ubuntu'da denenmedi; CV'ler eksik | CV'leri eklemek, Ubuntu'da doğrulamak |

## 10. Araştırma kaynakları ve referanslar

Açıklamalı kaynakça: [`references/README.md`](references/README.md) · BibTeX:
[`references/references.bib`](references/references.bib) · Teorik rapor: [`docs/rapor.md`](docs/rapor.md)
