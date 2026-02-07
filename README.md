# Raspberry Pi + Pixhawk Sabit Kanat İHA Otonom Görüntü İşleme ve Engel Kaçınma

Bu repo, **Raspberry Pi üzerinde çalışan** bir Python akışı ile:

1. Kameradan görüntü alıp nesne/engel tespiti yapmayı,
2. Pixhawk'a MAVLink üzerinden bağlanıp telemetri okumayı,
3. Engel algılanınca mevcut görevi bozmadan geçici "kaçınma waypoint" üretmeyi

gösterir.

> ⚠️ Not: Sabit kanat İHA'da ani engelden kaçış, multikopter kadar keskin yapılamaz. Aşağıdaki yaklaşım, uçuş dinamiğine uygun şekilde hedef hattını yumuşakça kaydırır.

## 1) Kurulum

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## 2) Bağlantı parametreleri

Varsayılan bağlantı:
- Pixhawk: `udp:127.0.0.1:14550` (SITL için ideal)
- Kamera: `/dev/video0`

Gerçek sistemde örnek bağlantılar:
- Telemetri USB: `serial:/dev/ttyACM0:57600`
- TELEM UART: `serial:/dev/ttyAMA0:57600`

## 3) Çalıştırma

```bash
python src/main_autonomy.py \
  --connection "serial:/dev/ttyACM0:57600" \
  --camera 0 \
  --model "yolov8n.pt" \
  --obstacle-classes person car truck bus bird
```

## 4) Dosyalar

- `src/vision.py`: Kamera + YOLO tespiti
- `src/pixhawk_control.py`: MAVLink bağlantısı, telemetri, geçici waypoint gönderimi
- `src/main_autonomy.py`: Ana döngü

## 5) Uçuş öncesi güvenlik checklist

- Ardupilot parametrelerinde uygun `CRUISE_SPEED`, `WP_RADIUS`, `NAVL1_PERIOD` ayarlı olsun.
- `GUIDED` mod geçişini yerde test edin.
- GPS fix, pusula kalibrasyonu, RTL/Failsafe doğrulaması yapın.
- İlk testleri **SITL + Gazebo/jMAVSim** üzerinde tamamlayın.

