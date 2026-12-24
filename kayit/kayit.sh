#!/bin/bash
# Tam görevi QGC + Gazebo + tespit penceresiyle uçurur ve ekranı kaydeder.   ./kayit/kayit.sh AD      (TUR=1 kısa deneme)
# Çıktı: cikti/AD/tam.mp4 (kesintisiz) ve cikti/AD/tanitim.mp4 (turlar hızlandırılmış)
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
AD=${1:-kayit}; D=cikti/$AD; mkdir -p "$D"; rm -rf "$D/gozcu" "$D/zaman.txt" "$D/pencere.log"
PY=~/venv-ardupilot/bin/python; export PYTHONPATH=.:$PYTHONPATH
xrandr | grep -q "1920x1080+0+0" && xrandr | grep -q "1920x1080+1920+0" || { echo "HATA: yan yana iki 1920x1080 ekran gerekli"; exit 1; }
QGC_ACIKTI=$(pgrep -x QGroundControl)
BILDIRIM=$(gsettings get org.gnome.desktop.notifications show-banners)
bitir() { gsettings set org.gnome.desktop.notifications show-banners "$BILDIRIM"; kill -INT $R 2>/dev/null; wait $R 2>/dev/null; kill -TERM $I $T $W 2>/dev/null
          [ -z "$QGC_ACIKTI" ] && pkill -TERM -x QGroundControl ; wait $I 2>/dev/null; }
trap bitir EXIT
gsettings set org.gnome.desktop.notifications show-banners false      # kayıtta bildirim çıkmasın; bitince eski haline döner
$PY sim/izle_dunya.py || exit 1
$PY sim/izle.py > "$D/izle.log" 2>&1 & I=$!
$PY sim/tespit_pencere.py "$D/gozcu" > "$D/pencere_tespit.log" 2>&1 & T=$!
.venv-model/bin/python kayit/pencere.py > "$D/pencere.log" 2>&1 & W=$!
# Kayıt ancak pencereler iki ekranı da kapladıktan sonra başlar; masaüstü ve özel pencereler videoya girmez
( until grep -qs yerleşti "$D/pencere.log"; do kill -0 $W 2>/dev/null || { echo "HATA: pencereler yerleşmedi, kayıt başlamadı"; exit 1; }; sleep .3; done
sleep 1.5; echo "$(date +%s.%N) kayıt" >> "$D/zaman.txt"
exec gst-launch-1.0 -e ximagesrc startx=0 starty=0 endx=3839 endy=1079 use-damage=false show-pointer=false ! video/x-raw,framerate=30/1 ! queue max-size-buffers=60 \
    ! videoconvert n-threads=2 ! nvh264enc preset=hq rc-mode=vbr bitrate=14000 gop-size=60 ! h264parse ! matroskamux ! filesink location="$D/ham.mkv" > "$D/gst.log" 2>&1 ) & R=$!
./tespit_ucusu.sh "$AD" --qgc 2>&1 | while IFS= read -r l; do echo "$(date +%s.%N) $l" >> "$D/zaman.txt"; echo "$l"; done
sleep 3; trap - EXIT; bitir
tail -n 1 "$D/pencere.log"
gst-launch-1.0 -q filesrc location="$D/ham.mkv" ! matroskademux ! h264parse ! mp4mux faststart=true ! filesink location="$D/tam.mp4" && rm "$D/ham.mkv"
$PY kayit/tanitim.py "$D"
