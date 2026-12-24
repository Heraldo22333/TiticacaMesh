# TiticacaMesh — Planificador Automático de Redes Inalámbricas Multipunto (C++17 + WinAPI)

Aplicación de escritorio nativa para Windows escrita en **C++17 puro y WinAPI** (sin librerías externas) que carga Modelos Digitales de Elevación (**DEM** reales de 30 m, como Copernicus GLO-30 o SRTM), recibe un conjunto de localidades aisladas y calcula automáticamente la **topología mínima de torres repetidoras** respetando el despeje del **60 % de la 1.ª Zona de Fresnel** y la curvatura terrestre ($k = 4/3$).

---

## Características principales

- **Cero dependencias externas:** solo APIs nativas de Windows (`GDI+`, `OpenGL32/GLU32`, `WinHTTP`, `Comdlg32`). Incluye descompresor `DEFLATE/zlib` propio (`src/inflate.h`) y parser JSON completo para OpenStreetMap (`src/osm.h`).
- **DEM real incrustado + carga externa:** trae incrustado en el ejecutable el relieve real Copernicus GLO-30 de **Chucuito** (`2082 × 1662` celdas, 3,807–4,807 m) junto con su caché vectorial OSM, y permite cargar nuevos archivos `.tif`/`.tiff` (GeoTIFF sin compresión o DEFLATE), `.hgt` (SRTM 1" / 3"), `.asc` (ESRI ASCII Grid) y `.zip` con ensamblado automático en mosaico.
- **Motor espacial y físico de alto rendimiento:**
  - **Detección de picos candidatos** en $O(W \cdot H)$ con filtro separable de cola monotónica (`slidingExt`).
  - **KD-Tree 2D** en coordenadas métricas para podar pares fuera de $R_{\max}$ antes de consultar el relieve.
  - **Pirámide QuadTree de máximos** (12 niveles) con propagación segura de `NoData = +∞` para descartar bloques enteros sin obstrucción.
  - **Física RF:** curvatura terrestre ajustable ($k = 4/3$, $1$, $2/3$), despeje de la 1.ª Zona de Fresnel y presupuesto de enlace (`FSPL`, $P_{rx}$, margen en dB).
  - **Árbol de Steiner aproximado:** heurística **KMB** (Dijkstra + cierre métrico + Prim/Kruskal + poda de hojas) seguida de **búsqueda local** ($1\to 0$, $2\to 1$, $3\to 2$).
- **Visualización interactiva 2D y 3D:** mapa hipsométrico sombreado en `GDI+`, capas algorítmicas activables (`Picos`, `KD-Tree`, `Visibilidad`, `Red final`), capas vectoriales OpenStreetMap (`Lago`, `Ríos`, `Vías`, `Lugares`), perfil topográfico Fresnel por enlace y **Relieve 3D orbital en OpenGL32**.
- **Exportación para validación RF:** salida lista en coordenadas DMS/decimales y resumen de enlaces para contrastar en **Radio Mobile** o **CloudRF** (`Radio Mobile`, `Copiar CSV`, `Guardar CSV`).

---

## Estructura del repositorio

```text
TiticacaMesh/
├── README.md                 # Guía general, compilación rápida y resumen
├── compilar.bat              # Script de compilación (windres + g++ C++17)
├── resources.rc              # Definición de recursos binarios incrustados (RCDATA)
├── TiticacaMesh.exe          # Ejecutable portable compilado para Windows (x64)
├── libwinpthread-1.dll       # Runtime pthread de respaldo (MinGW)
├── assets/
│   ├── chucuito_dem.zbin     # DEM Copernicus GLO-30 (2082x1662, delta Int16 + zlib)
│   └── chucuito_osm.zbin     # Caché vectorial OSM de Chucuito (zlib)
├── src/
│   ├── main.cpp              # Ventana Win32, UI, hilo de cálculo, eventos y exportación
│   ├── dem.h                 # Estructura DEM, proyección métrica, bilineal y presets
│   ├── dem_io.h              # Lectores GeoTIFF, SRTM .hgt, .asc, .zip y mosaico
│   ├── inflate.h             # Descompresor RFC 1951 (DEFLATE) / RFC 1950 (zlib)
│   ├── kdtree.h              # KD-Tree 2D con consulta por rango radial R_max
│   ├── quadtree.h            # Pirámide QuadTree de elevaciones máximas (bottom-up)
│   ├── fresnel.h             # Curvatura k, 60% Fresnel, losCheck jerárquico y link budget
│   ├── steiner.h             # Picos O(W*H), grafo de visibilidad, KMB y búsqueda local
│   ├── osm.h                 # Cliente WinHTTP (Overpass multi-mirror, Nominatim, tiles)
│   ├── render2d.h            # Mapa sombreado GDI+, capas OSM/RF y perfil Fresnel
│   └── render3d.h            # Vista orbital 3D en OpenGL32 / GLU32
└── docs/
    ├── ARQUITECTURA.md       # Diseño interno, pipeline, módulos y guía para retomar código
    └── GUIA_USO_Y_DATOS.md   # Manual de uso, descarga de DEMs y validación en Radio Mobile
```

---

## Compilación rápida (Windows)

### Requisitos
- **MinGW-w64** con `g++` (probado con **GCC 14.2.0**) y `windres` en el `PATH`.
- Windows 10 / 11 (x64).

### Compilar con un clic o consola
```bat
compilar.bat
```

Equivalente manual paso a paso:
```bat
windres resources.rc -O coff -o resources.res
g++ -std=c++17 -O2 -Wall -Wextra -municode -mwindows ^
    src\main.cpp resources.res -o TiticacaMesh.exe ^
    -static-libgcc -static-libstdc++ -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic ^
    -lgdiplus -lopengl32 -lglu32 -lwinhttp -lcomdlg32 -lshell32 -lole32 -lgdi32 -luser32
```

---

## Uso rápido

1. Ejecuta `TiticacaMesh.exe`. Al iniciar carga el relieve real de Chucuito junto con las capas de OpenStreetMap y espera sin calcular para que puedas configurar primero el escenario.
2. **Opcional:** carga otro relieve real con **Seleccionar DEM(s)** (`.tif`, `.hgt`, `.asc` o `.zip`) o haz clic sobre el mapa 2D para agregar/editar localidades (máximo 10; el programa bloquea automáticamente puntos sobre el lago o zonas sin datos).
3. Ajusta los **Parámetros de radio** (frecuencia, factor $k$, $R_{\max}$, alturas de torres, despeje Fresnel y número de picos candidatos).
4. Pulsa **Calcular topología mínima**.
5. Usa los botones superiores (**Picos**, **KD-Tree**, **Visibilidad**, **Red final**) para inspeccionar cada capa, haz clic en un enlace para ver su **perfil Fresnel**, o cambia a **Relieve 3D** para rotar el terreno.
6. Exporta los resultados con **Radio Mobile**, **Copiar CSV** o **Guardar CSV**.

---

## Resultados de referencia (medidos en `TiticacaMesh.exe`)

| Escenario | DEM / Resolución | Tiempo total | Repetidoras (KMB → Final) | Enlaces / Longitud | Poda KD-Tree | Aceleración QuadTree |
|---|---|---:|---:|---:|---:|---:|
| **Juli y 6 comunidades** | Chucuito `2082×1662` (30 m) | `234 ms` | `6 → 4` | `10` (`55.4 km`) | `59.8 %` | `×17.9` |
| **Ilave, Juli, Pomata + interior** | Chucuito `2082×1662` (30 m) | `563 ms` | `7 → 6` | `10` (`69.8 km`) | `69.1 %` | `×21.9` |
| **Juliaca / Lampa / Cabanillas** | Externo `S16W071.tif` (`1801×1801`) | Tiempo real | Dinámico | 100 % celdas válidas | Dinámico | Dinámico |

---

## Documentación técnica

- [Arquitectura interna y guía para retomar el código](docs/ARQUITECTURA.md)
- [Guía de uso, descarga de DEMs y validación RF](docs/GUIA_USO_Y_DATOS.md)
