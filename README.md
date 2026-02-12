# OITM – Grid Navigation & Visibility Challenge

Ez a repository a **Nyelvfüggetlen Programozás / OITM verseny** rácsalapú feladataihoz készült.  
A feladatok középpontjában egy `.txt` fájlból beolvasott térkép áll, amelyen különböző **útkeresési, optimalizálási és megfigyelési** problémákat kell megoldani algoritmikus módon.

---

## A feladat összefoglalása

Egy rácson egy hajót kell eljuttatni **H (start)** pozícióból **X (cél)** pozícióba.

### Alapszabályok
- A térkép karakterekből áll (`~`, `.`, `1..9`, `H`, `X`)
- **Szárazföld:** a `1..9` számok  
  → ezekre **nem szabad rálépni**
- A hajó **N / S / E / W** irányokba mozoghat
- A lépés **időköltsége az induló cellától függ**
- **Időlimit:** 43200 másodperc

### Szél és szélcsend
- Ha egy cellában `k` (`1..9`) szerepel, akkor **tőle balra `k` cella szélcsendes**
- Szélcsendes cellából: minden irány **50 mp**
- Szeles cellából:
  - Észak / Dél: 55 mp
  - Kelet: 70 mp
  - Nyugat: 35 mp

---

## Extra cél (2. feladat): szélesség maximalizálása

A hajónak van egy **fix 11×11-es látótávolság-maszkja**.  
A cél nemcsak az, hogy a hajó elérje `X`-et időn belül, hanem hogy az út során **minél több különböző szárazföld-cella legyen legalább egyszer látható**.

Ez egy optimalizálási feladat, ahol az optimális megoldás **nem feltétlenül a legrövidebb út**, hanem a legnagyobb „szélességet” adó út.

---

## A repository tartalma

### `archipelago.txt`
- A bemeneti térkép
- Tartalmazza a rácsot, a szárazföldeket, a start (`H`) és a célt (`X`)

### `grid_lab1.py`
- Tanuló- és kísérleti kód
- Grid-beolvasás
- BFS, Dijkstra, komponenskeresés
- Az algoritmusok megértését és tesztelését szolgálja

### `grid_lab_OITMfinal.py`
- **Az első feladat végleges megoldása**
- Cél: **minimális idő H → X között**
- Determinisztikus, Dijkstra-alapú útkeresés
- Gyors, stabil, versenybiztos megoldás

### `grid_lab_OITMfinal_route.py`
- **A második feladat megoldása (szélesség maximalizálás)**
- Heurisztikus (greedy) útgenerálás
- Figyelembe veszi:
  - az időlimitet
  - a célba jutás biztosítását (reverse Dijkstra)
  - az újonnan látható szárazföldeket
- Tartalmaz egy **Tkinter alapú GUI-t**:
  - térkép kiválasztása
  - útvonal generálása
  - `N/S/E/W` betűsor megjelenítése és mentése

---

## Kimenet

A megoldás egy **egyetlen soros szövegfájl**, amely kizárólag az útvonal betűit (`N/S/E/W`) tartalmazza.  
A fájl mérete tipikusan **1–2 KB**, így biztonságosan bead­ható a versenyrendszerben.

---

## Eredmény és helyezés

A fenti megoldással, a szélességet maximalizáló útvonal-generálással
a verseny hivatalos összesítése alapján **összesített 5. helyezést** értem el.



