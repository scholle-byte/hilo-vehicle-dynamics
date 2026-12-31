# In Blender zur ersten Fahrt

[Version 0.3 · Fahrwerk, Ergebnisse und Grenzen](../START.md)

**HILO Vehicle Dynamics 0.3.1** erzeugt pro Fahrt eine neue Collection mit editierbaren Keyframes. Für die Wiedergabe einer gespeicherten Fahrt braucht man das Add-on nicht.

## Direkt losfahren

1. In Blender unter **Preferences → Add-ons → Install from Disk** die Datei **HILO-Vehicle-Dynamics-0.3.1.zip** wählen und HILO aktivieren. Wer aus dem Repository installiert, erstellt die passende ZIP vorher mit `python build_addon.py`. Die ZIP unter GitHubs „Code“ enthält den gesamten Quellbaum und eignet sich dafür nicht.
2. Im 3D-Fenster in den **Object Mode** wechseln. Mit **N** die Seitenleiste öffnen und **HILO** wählen.
3. **Race** anklicken. **Downhill S** und **Animated proxy** lassen. Mit **Bake & frame** die Fahrt berechnen. Die Zeitleiste und der Ausschnitt werden angepasst. In einer aktiven Kameraansicht bleibt die Kamera erhalten. **Space** spielt die Fahrt.
4. Über **Shot cues** direkt zum Bremsen, zum langsamsten Punkt oder zur höchsten Querbelastung springen. Für einen zweiten Take z. B. **Grip** auf **0.65** setzen und erneut backen. Unter **Take → Solo take** lässt sich eine Fahrt in der aktiven Ansichtsebene isolieren, auch für den Render. **Restore all** stellt die vorherige Sichtbarkeit der HILO-Collections wieder her.

**Generate Drive** erzeugt nur den Take und lässt den Zeitbereich und die Ansicht unverändert. **Bake & frame** ist die Abkürzung fürs Ausprobieren. Beim Wechsel der Bildrate oder der Zeitdehnung erneut backen.

**Subframe keys** ist für flüssige Bewegung zwischen den Bildern voreingestellt. Bei 24 fps werden 96 Fahrzeugposen pro Sekunde gebacken. Bis 30 fps sind es vier Abtastungen pro Bild, bis 60 fps zwei, darüber eine. Bildrate und Render-Einstellungen bleiben erhalten. Für weniger Keyframes und eine kleinere CSV die Option vor dem Backen ausschalten. Der Kontaktcheck **Every frame** prüft weiterhin ganze Bilder und die Fahrtenden.

## Mit eigener Straße und eigenem Auto

1. Eine einzelne Bézier- oder Poly-Kurve in Fahrtrichtung auswählen und **Pin road** anklicken. Für eine Kurve die gesamte Straßenbreite in Metern und die Querneigung angeben. Alternativ einen offenen Streifen aus einer Reihe Quads mit fortlaufenden Kantenpaaren wählen. Die Reihenfolge der Punkte bestimmt die Fahrtrichtung. Bei einer bestehenden Renderstraße kann eine einfache Kurve als Leitlinie dienen. Eine offene Strecke darf mitten im Bogen beginnen oder enden. Bei „Ambiguous road end“ entlang des ersten oder letzten Bogens weitere Punkte setzen und erneut backen.
2. Karosserie oder Reifen anklicken und **Find car from selection** wählen. HILO sucht das gemeinsame Elternobjekt, bestimmt **Forward** und prüft die Räder. Die Reifen oder ihre Elternobjekte brauchen eindeutige Namen wie `Tire FL`, `Tire FR`, `Tire RL`, `Tire RR` oder `Rad VL`, `Rad VR`, `Rad HL`, `Rad HR`. Auch `Front LH`, `Vorderrad Links` und `Front` als Elternobjekt von `Wheel Left` sind möglich. Das Auto steht in Ruhestellung mit geraden Rädern, lokalem Z nach oben und korrektem Maßstab.
3. Unter **Bake** die Fahrtrichtung und den Prüfbericht kontrollieren. Bei fehlenden Namen oder einer gemeinsamen Untergruppe nur für die Räder das ganze Fahrzeug im Outliner auswählen, **Pin car** klicken, **Forward** einstellen und **Check wheels** drücken. Die Straße bleibt zugewiesen. FL und FR sind aus Fahrersicht vorne links und rechts, RL und RR hinten. **Wheel overrides** weist einzelne Räder bei Bedarf per Objekt oder Elternobjekt zu. Bremssättel als `Caliper` oder `Bremssattel` benennen. Auch unter einem Achsschenkel wie `Steering_Knuckle` drehen sich die gemessenen Reifen. Für weitere Teile zählt der nächste erkannte Name vom Mesh aufwärts. Bei anonymen Bauteilen die Felge als `Rim` und die Bremsscheibe als `Rotor` kennzeichnen. Die vier Reifen brauchen getrennte, sichtbare Meshes. Ein einziges verschmolzenes Fahrzeugmesh eignet sich für **Rigid vehicle copy** mit starren Rädern.
4. **Tour** wählt einen SUV rechts mit 70 km/h als Obergrenze, **Chase** ein Sportauto rechts mit 105 km/h und **Race** einen GT mit 180 km/h auf voller Streckenbreite. Ein Preset setzt bestehende Marken und Ein-/Ausfahrtslimits zurück. Für Linksverkehr danach **Left lane** wählen.
5. Mit **Bake & frame** eine animierte Kopie anlegen. Das Original bleibt stehen. Es sollte außerhalb des Bildes liegen oder nach dem Backen für den Render ausgeblendet werden. Beim nächsten Backen die Reifenmeshes der Quelle wieder für den Render aktivieren. Die Kopie übernimmt die am aktuellen Frame ausgewerteten Meshes und verwendet dieselben Materialien. Ein bestehendes Armature-Rig oder dessen Verformungen werden nicht übertragen.

## Ein Auto am richtigen Frame vorbeifahren lassen

Im Modus **Race** zuerst **Camera mark** aktivieren. Den 3D-Cursor auf die Fahrbahn setzen und **Use 3D cursor** drücken. Alternativ **Road position (%)** und **Offset (m)** eingeben. Positiv bedeutet links aus Fahrersicht. Die Position beschreibt den Weg entlang der Straßenmitte. Der Zielpunkt liegt auf der Straße zwischen beiden Achsen, unabhängig vom Ursprung des Modells.

Mit **Tolerance** auf **0** muss die Linie die Marke exakt treffen. Ist das innerhalb des erlaubten Fahrbereichs unmöglich, die Marke nach innen verschieben. Mit **Hit at frame** und z. B. **150** die ganze Fahrt zeitlich so verschieben, dass das Auto im gewünschten Bild ankommt. Die Geschwindigkeit folgt der neuen Linie. Bei sehr frühen Zielbildern können die ersten Keys vor Frame 0 liegen. Der Abspielbereich beginnt dann bei 0.

## Was beim Prüfen zählt

- **Tire response** schätzt Achslasten, Schräglauf und Lenkreaktion. Wird die Belastung zu hoch, berechnet HILO eine neue Fahrt mit mehr Platz, weniger Pace oder geringerem Tempolimit. Die Werte im Take zeigen das akzeptierte Ergebnis. Die Fahrzeugprofile sind generische Annahmen.
- Unter **Tire contact** bei **Asphalt** das statische Straßenmesh wählen. Leer lassen verwendet die erzeugte Vorschau, sofern vorhanden. **Quick check** prüft bis zu 48 gleichmäßig verteilte Zeitpunkte plus wichtige Fahrereignisse. **Every frame** prüft jedes ganze Bild und die beiden Endpunkte für bis zu 2.000 Zeitpunkte. **Quarter frames + cues** prüft Viertelbilder, Fahrtenden und Ereignisse bis zu einer Dauer von 2.000 Bildern. Die aktuelle Szene kehrt danach zum Ausgangsbild zurück.
- **Raw gap** springt zum größten Abstand, **Error** berücksichtigt das geplante Abheben. Positive Millimeter bedeuten einen Luftspalt, negative ein Einsinken. Fehlende Treffer separat prüfen. Die Warnschwelle von 5 mm ist ein Richtwert für die Sichtkontrolle. Nach Änderungen den Test wiederholen.
- Der Test tastet die Reifenunterseite am gebackenen Modell ab und verwendet das am Prüfstart ausgewertete Straßenmesh. Pro Rad und Zeitpunkt werden höchstens 256 Punkte abgefragt. Schmale Kanten, schnell wechselnde Oberflächen oder Zeiten zwischen Bildern können unentdeckt bleiben. Der Test ändert keine Keyframes. Er ersetzt keine Kollisionssimulation.

Für Fahrten auf Asphalt, Vorvisualisierung und Kamerablocking ausgelegt. Driften, Sprünge, Bordsteinschläge und individuell vermessene Reifenkennfelder sind nicht simuliert. Getestet mit Blender 4.3.2 unter Linux. Blender 5.x auf macOS wurde bislang nicht praktisch geprüft.
