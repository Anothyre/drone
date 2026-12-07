# V3 Digital Twin Viewer - Schnellstart

Live-3D-Ansicht unseres Flight-Controller-Boards im Browser (Lage, Baro-Höhe, Akku, GPS, Buzzer, LEDs).
Kein Desktop-Agent nötig, nur Windows + Browser + Internet (Three.js kommt per CDN).

## 1. Einmalig: Repo holen

```powershell
git clone https://github.com/Anothyre/drone.git
cd drone
git checkout v2
```
(Bereits geklont? `git checkout v2; git pull`.)
Das ganze Repo wird gebraucht: der Viewer liest das Platinenmodell aus `KiCAD/`.

## 2. Starten

Im Ordner `firmware\tools\imu_viewer\` per **Doppelklick auf `start_viewer.bat`**, oder:

```powershell
cd firmware\tools\imu_viewer
.\start_viewer.bat            # fragt nach dem COM-Port
.\start_viewer.bat COM10      # direkt mit Port
.\start_viewer.bat mock       # Demo ohne Board
```

Das Skript findet Python, installiert `pyserial` bei Bedarf, startet den Server und öffnet
`http://127.0.0.1:8765/` im Browser. Beenden mit `Ctrl+C`.

Ohne Skript (Python 3.9+ und `pip install pyserial` vorausgesetzt):
```powershell
python server.py --port COM10        # oder: python server.py --mock
```

## 3. Mit echtem Board

1. Board per USB-C anstecken, Firmware muss geflasht sein.
2. COM-Port im Geräte-Manager nachsehen (Anschlüsse), den Port im Skript angeben.
3. **Kein anderes Programm** darf den Port offen haben (Serial-Monitor, PlatformIO, Arduino schließen), sonst "Zugriff verweigert".
4. Board flach hinlegen und **Zero / Tare** klicken. Danach folgt das 3D-Modell dem Board.

## 4. Bedienung

| Element | Wirkung |
|---|---|
| Maus ziehen / Rad | Kamera drehen / zoomen |
| Zero / Tare | Lage und Baro-Höhe auf null |
| IMU / NDOF | Fusion ohne / mit Magnetometer (ohne Mag ist am Schreibtisch stabiler) |
| Buzzer, LED-Test | Test am echten Board (auch per Klick auf Buzzer im 3D-Modell) |
| Baro-Lift | Modell hebt sich mit der Baro-Höhe |
| Inspektor | Seitenleiste mit Details; `Report` fragt alle Sensoren neu ab |

Einzel-LEDs und WLAN-AP sind im Live-Betrieb ausgegraut, bis die Firmware die Kommandos kennt.

## 5. Probleme

| Symptom | Lösung |
|---|---|
| "Python nicht gefunden" | Python 3.9+ von python.org installieren, Haken bei "Add to PATH" |
| "Zugriff verweigert" auf COM | Anderes Programm schließt den Port nicht: alles schließen, Board neu einstecken |
| Seite zeigt "Getrennt" | Server läuft nicht mehr: Skript neu starten, Seite mit `F5` laden |
| "Board-Fehler" im Browser | Server neu starten (alte Instanz auf Port 8765 mit `Ctrl+C` beenden) |
| Board kippt in falsche Richtung | Erst Zero / Tare klicken, Board dabei ruhig und flach halten |
| Leere 3D-Szene | Internet fehlt (Three.js-CDN) |
