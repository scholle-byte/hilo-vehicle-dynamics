# HILO Vehicle Dynamics 0.3.1

31. Dezember 2026 · [Schnellstart](docs/SCHNELLSTART.md) · [Frühere Tests](docs/ROADMAP.md)

## Ein Fahrzeug in Bewegung setzen

**Race** oder **Tour** zuerst auswählen. Strecke mit **Pin road** festlegen, dann an einem Reifen oder der Karosserie **Find car from selection** aufrufen. **Forward** und vier Räder kontrollieren. Für einen festen Kamerapunkt in Race den 3D-Cursor auf die Straße setzen, **Camera mark → Use 3D cursor** wählen und **Hit at frame** setzen. **Bake & frame** erzeugt einen neuen Take. Das Original bleibt erhalten. Bei älteren Projekten vor einem erneuten Bake die Einstellungen prüfen.

## Änderungen gegenüber 0.2.4

- **Tire response → Local speed limits** korrigiert zuerst überlastete Streckenabschnitte einschließlich Bremsweg und Ausfahrt. Bei Bedarf folgt eine globale Neuplanung.
- Unter **Chassis & surface → Four corners** reagieren die vier Räder und die gefederte Karosserie auf Radlasten und Fahrbahn. **Custom** bietet Masse, Schwerpunkt, Federrate, Dämpfung und Abtrieb. Die Blender-Voreinstellungen können beim erneuten Backen die Zeiten ändern. Für das frühere Verhalten **Classic** wählen, **Local speed limits** und beide Curbs ausschalten. Der vorherige Git-Stand ist `83215ff`.
- **Left curb** und **Right curb** sind ansteigende Flächen auf dem erzeugten Straßenmesh. Anfang und Ende beziehen sich auf die Länge der Mittellinie. Die Breite wird vom jeweiligen Rand nach innen gemessen, die Höhe in Millimetern. Das Add-on erzeugt mit Curbs auch bei eigener Straße ein Vorschaumesh. Doppelte Fahrbahnen vor dem Rendern ausblenden.
- **Quarter frames + cues** prüft bei bis zu 2.000 Bildern Dauer zusätzlich Viertelbilder und Ereignisse. **Raw gap** zeigt den gemessenen Luftspalt, **Error** zieht das geplante Abheben aus der gespeicherten Telemetrie ab. Die Schaltflächen springen zum Messpunkt. Nach Änderungen erneut prüfen.
- Die Fahrzeugerkennung akzeptiert Achse und Seite auf getrennten Hierarchieebenen, englische LH/RH-Seiten mit Achsangabe und deutsche Bezeichnungen wie Vorderrad Links. Eindeutige Namen und vier getrennte Räder bleiben nötig.

## Prüfung unter Linux mit Blender 4.3.2

`python tests/verify03.py` prüft Python, synthetische Fahrten, Paket, isolierte Installation und Blender-Skripte. `python tests/stress_local_speed.py` ergänzt die Belastungsfahrten. Lokale Streckendaten sind optional und nicht enthalten.

| Prüfung | Beobachtung |
| --- | --- |
| Python und Blender | 66 Python-Tests und 10 Blender-Skripte bestanden. ZIP installiert, aktiviert, Fahrt gebacken, deaktiviert und entfernt. |
| Fahrten | 5 portable und 2 lokale Vergleichsfahrten bestanden. Von 60 Belastungsfahrten liefen 47 direkt, 11 mit lokaler und 2 mit globaler Korrektur. Keine Warnung. |
| Kontrollierter Fehler am linken Vorderrad | 30 mm an F50,25 hinzugefügt. Ganze Bilder ergaben maximal 1,79 mm absolute Abweichung. Viertelbilder und Ereignisse fanden 30,30 mm am richtigen Rad und Bild. |
| Zwischenbilder bei 24 fps | In 2.177 Proben des GT-Demolaufs sank die größte Positionsabweichung gegenüber 192 Hz von 4,020 auf 0,256 mm bei 96 statt 24 Keys/s. |
| Import | 16 Kombinationen aus Auswahl und Richtung, vier Namensvarianten und die Ablehnung zweier widersprüchlicher Seitenangaben bestanden am Testfahrzeug. |

Die Fahrt folgt einer geplanten Linie. Das vertikale Modell verändert die Linie nicht. Ein Bremsmanöver endet bei der letzten berechneten Pose ohne anschließendes Ausfedern im Stand. Die Profile sind generisch. Die Messung an einem statischen Mesh ist eine Stichprobe. Keine Freigabe für beliebige Modelle, macOS oder Blender 5.x.
