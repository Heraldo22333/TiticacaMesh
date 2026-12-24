# Arquitectura Interna — TiticacaMesh (C++17 + WinAPI)

Esta guía resume el diseño técnico del prototipo para facilitar su mantenimiento y evolución futura sin tener que releer todo el código fuente desde cero.

---

## 1. Pipeline algorítmico completo

```mermaid
flowchart TD
    A["DEM real (.zbin incrustado o .tif/.hgt/.asc/.zip)"] --> B["tm_core::DEM<br/>Proyección métrica mx/my + NoData=NaN"]
    B --> C["tm_core::MaxPyramid (quadtree.h)<br/>Pirámide bottom-up de máximos (NoData = +∞)"]
    B --> D["findCandidates (steiner.h)<br/>Filtro separable O(W·H) + prominencia + separación"]
    D --> E["tm_core::KDTree2D (kdtree.h)<br/>Búsqueda por rango radial R_max en metros"]
    C --> F["losCheck (fresnel.h)<br/>Poda jerárquica QuadTree + curvatura k + 60% F1"]
    E --> F
    F --> G["Grafo de Visibilidad RF"]
    G --> H["Árbol de Steiner (steiner.h)<br/>KMB (Dijkstra + Cierre Métrico + MST + poda) + Búsqueda local (1→0, 2→1, 3→2)"]
    H --> I["Render 2D GDI+ / Perfil Fresnel / Render 3D OpenGL32 / Exportación CSV-DMS"]
```

---

## 2. Mapa de módulos (`src/`)

Todos los módulos del motor y la visualización son *header-only* (`.h`) incluidos desde `src/main.cpp` para mantener una compilación simple y rápida de una sola unidad de traducción.

| Archivo | Namespace | Responsabilidad principal | Clases / Funciones clave |
|---|---|---|---|
| `src/inflate.h` | `tm_inflate` | Descompresor RFC 1951 (DEFLATE) y RFC 1950 (zlib) sin librerías externas. | `BitReader`, `HuffTree`, `inflateRaw`, `inflateZlib` |
| `src/dem.h` | `tm_core` | Modelo del raster DEM, conversión geográfica ↔ celdas, interpolación bilineal segura con `NoData`, presets y carga del recurso incrustado. | `DEM`, `DEM::at`, `DEM::toCell`, `DEM::toLL`, `DEM::distCells`, `loadEmbeddedDEM`, `getDefaultPresets` |
| `src/dem_io.h` | `tm_io` | Lectores nativos de GeoTIFF (stripped/tiled, Float32/Int16/UInt16, sin compresión o DEFLATE con predictor 1/2/3), SRTM `.hgt`, ESRI `.asc`, `.zip` y mosaico automático de múltiples teselas. | `RawTile`, `parseGeoTIFF`, `parseHGT`, `parseASC`, `loadDEMFiles` |
| `src/kdtree.h` | `tm_core` | Árbol KD 2D equilibrado con `std::nth_element` para consultas radiales por alcance $R_{\max}$ en coordenadas métricas `(X, Y)`. | `KDPoint`, `KDTree2D::build`, `KDTree2D::range` |
| `src/quadtree.h` | `tm_core` | Pirámide bottom-up de elevaciones máximas ($O(W \cdot H)$). Cualquier bloque que contenga una celda `NoData` almacena `+∞` para impedir podas falsas. | `PyrLevel`, `MaxPyramid::build`, `MaxPyramid::queryMax` |
| `src/fresnel.h` | `tm_core` | Física de propagación RF, comprobación jerárquica de línea de vista acelerada por `MaxPyramid`, perfil topográfico y cálculo de enlace. | `RFOptions`, `NetNode`, `SolveStats`, `linkGeom`, `computeBudget`, `losCheck`, `computeProfile` |
| `src/steiner.h` | `tm_core` | Detección de cumbres candidatas en $O(W \cdot H)$ (`slidingExt`), construcción del grafo de visibilidad, heurística KMB y refinamiento por búsqueda local. | `slidingExt`, `findCandidates`, `RunOutput`, `SteinerResult`, `solveNetwork` |
| `src/osm.h` | `tm_osm` | Cliente `WinHTTP` para Overpass API (con fallback multi-mirror empezando por `maps.mail.ru`), Nominatim (`Identificar`), teselas PNG del mini-mapa OSM, parser JSON recursivo en C++17 y carga de caché incrustada (`chucuito_osm.zbin`). | `OsmData`, `loadEmbeddedOSM`, `fetchOsmOverpass`, `reverseGeocode`, `fetchOsmMiniMap` |
| `src/render2d.h` | `tm_ui` | Renderizado 2D con doble búfer en `GDI+`: sombreado hipsométrico altiplánico, dibujo de capas OSM, capas algorítmicas (`Picos`, `KD-Tree`, `Visibilidad`, `Red final`) y cajón inferior del perfil Fresnel. | `LayerFlags`, `View2D`, `buildBaseBitmap`, `renderMap2D`, `renderProfilePanel` |
| `src/render3d.h` | `tm_gl` | Contexto OpenGL nativo (`WGL`, `opengl32`, `glu32`) con malla triangulada del DEM, cámara orbital controlada por mouse, torres 3D y haces RF. | `Vertex3D`, `Terrain3DView::init`, `buildMesh`, `render` |
| `src/main.cpp` | Global | Ventana principal Win32 (`TiticacaMeshMainWnd`), ventana hija OpenGL (`TiticacaMeshGLWnd`), panel lateral dibujado en GDI+, sliders, hilos de trabajo (`std::thread`) para cálculo/OSM, diálogo de renombrado y exportación a portapapeles/CSV. | `AppState G`, `startSolve`, `WndProc`, `GLWndProc`, `exportRadioMobile`, `exportCSV` |

---

## 3. Convenciones críticas del código

### Coordenadas y proyección (`src/dem.h`)
- El origen `(lon0, lat0)` corresponde a la **esquina superior izquierda** (noroeste) del raster: `x` crece hacia el este (`+dlon`) y `y` crece hacia el sur (`-dlat`).
- Las coordenadas de celda `(fx, fy)` usan centro de píxel (`- 0.5` en `toCell` y `+ 0.5` en `toLL`).
- El tamaño métrico por celda `(mx, my)` se calcula con la fórmula elipsoidal WGS84 evaluada en la latitud central del DEM (`finalizeStats()`).

### Manejo estricto de `NoData`
- En `DEM::data`, cualquier celda inválida o sin dato se almacena como `NaN`.
- `DEM::at(fx, fy)` propaga `NaN` si cualquiera de los 4 vecinos bilineales con peso $> 10^{-10}$ no es finito.
- En `MaxPyramid::build()`, cualquier bloque $2 \times 2$ con una celda no finita se marca con `+∞`. Así, en `losCheck()`, la condición de poda `if (mx < LB) continue;` nunca descarta un bloque que contenga huecos `NoData`, forzando su evaluación y rechazando el enlace si el rayo cruza un hueco.

### Formato de recursos binarios incrustados (`resources.rc`)
1. **`assets/chucuito_dem.zbin` (`IDR_DEM_ZBIN = 101`):**
   - Matriz `2082 × 1662` de enteros `int16_t` codificados mediante **diferencia horizontal por fila** (`deltas[x] = elev[x] - elev[x-1]`) y comprimidos con `zlib`.
   - Metadatos fijos en `loadEmbeddedDEM()`: `lon0 = -69.7115802351862`, `lat0 = -16.014650923934628`, `dlon = dlat = 1/3600°` (~30 m).
2. **`assets/chucuito_osm.zbin` (`IDR_OSM_ZBIN = 102`):**
   - Respuesta JSON de Overpass API comprimida con `zlib` para arrancar con el Lago Titicaca, ríos, vías y localidades de Chucuito disponibles incluso **sin conexión a internet**.

---

## 4. Modelo físico y parámetros por defecto (`RFOptions` en `src/fresnel.h`)

| Parámetro | Campo | Valor por defecto | Significado |
|---|---|---:|---|
| Frecuencia | `fMHz` | `5800.0` MHz | Opciones UI: `915 MHz (LoRa)`, `2.4 GHz`, `5.8 GHz` |
| Factor de tierra efectiva | `k` | `4/3` (`1.333`) | Opciones UI: `4/3`, `1.0`, `2/3` |
| Fracción de 1.ª Zona de Fresnel | `fresnel` | `0.60` (60 %) | Despeje mínimo exigido sobre el terreno efectivo |
| Altura de torre terminal | `hTerm` | `15.0` m | Altura de antena en cada localidad |
| Altura de torre repetidora | `hRep` | `30.0` m | Altura de mástil en cumbres candidatas |
| Alcance máximo RF | `rMax` | `12000.0` m | Radio de consulta del KD-Tree 2D |
| Ventana de pico / prominencia / sep. | `peakWin` / `minProm` / `minSep` | `450 m` / `25 m` / `700 m` | Filtros de selección de cumbres candidatas |
| Máximo de picos candidatos | `maxCand` | `140` | Tope de nodos Steiner candidatos |
| Link budget | `ptx` / `gant` / `loss` / `sens` | `27 dBm` / `23 dBi` / `3 dB` / `-80 dBm` | Cálculo de `FSPL`, $P_{rx}$ y margen en dB |

Ecuaciones implementadas en `losCheck()` y `computeProfile()`:
- **Abultamiento terrestre:** $h_{\text{bulge}} = \dfrac{d_1 \cdot d_2}{2 \, k \, R_\oplus}$, con $R_\oplus = 6\,371\,000\text{ m}$.
- **1.ª Zona de Fresnel:** $r_1 = \sqrt{\dfrac{\lambda \, d_1 \, d_2}{D}}$, con $\lambda = \dfrac{c}{f}$.
- **Condición de visibilidad:** $Z_{\text{ray}}(t) - \big(Z_{\text{terr}}(t) + h_{\text{bulge}}(t)\big) \ge f_{\text{req}} \cdot r_1(t)$ para todo punto a más de $15\text{ m}$ de los extremos.
- **Pérdida en espacio libre:** $\text{FSPL} = 20 \log_{10}(D_{\text{km}}) + 20 \log_{10}(f_{\text{MHz}}) + 32.45$.

---

## 5. Concurrencia e interfaz (`src/main.cpp`)

- **Arranque limpio:** al iniciar no se ejecuta `startSolve()` automáticamente; el usuario visualiza primero el relieve + OSM, ajusta localidades o parámetros y dispara el cálculo de forma explícita.
- **Hilos en segundo plano:** el cálculo de red (`startSolve`), la consulta Overpass, la geolocalización y la descarga del mini-mapa corren en hilos separados (`std::thread`) y notifican a la ventana principal mediante mensajes Win32 personalizados (`PostMessageW`), evitando congelar la UI.
- **Estado global centralizado:** `AppState G` agrupa el `DEM`, `MaxPyramid`, `OsmData`, `RunOutput`, estado de vista 2D/3D y banderas de capas.

---

## 6. Ideas sugeridas para futuras mejoras

Si más adelante deseas continuar evolucionando el proyecto, los puntos de mayor impacto son:
1. **Paralelización de `losCheck`:** la evaluación de pares candidatos del KD-Tree es completamente independiente y puede paralelizarse con `std::thread` o OpenMP (`-fopenmp`) para acelerar escenarios con $> 300$ picos.
2. **Modelos de propagación avanzados:** agregar pérdidas por difracción (Bullington / Epstein-Peterson) o modelo Longley-Rice (ITM) en `src/fresnel.h`.
3. **Compresión GeoTIFF adicional:** ampliar `src/dem_io.h` para soportar `LZW` o `PackBits` además de `sin compresión` y `DEFLATE`.
4. **Restricciones de costo por cumbre:** ponderar nodos Steiner según distancia a vías OSM (`OsmData::roads`) o pendiente del terreno para priorizar cumbres accesibles para instalación y mantenimiento.
5. **Persistencia de proyectos:** guardar y reabrir proyectos completos (DEM + localidades + parámetros + resultados) en un archivo `.tmesh` JSON.
