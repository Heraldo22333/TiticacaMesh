# Guía de Uso, Datos DEM y Validación RF

## 1. Controles de la interfaz

### Barra superior
- **`Mapa 2D` / `Relieve 3D`:** alterna entre el mapa hipsométrico 2D (`GDI+`) y el visor orbital 3D (`OpenGL32`).
- **Capas algorítmicas (visibles tras calcular):**
  - **`Picos`:** muestra todas las cumbres candidatas detectadas sobre el relieve.
  - **`KD-Tree`:** muestra los pares de nodos filtrados dentro del radio $R_{\max}$.
  - **`Visibilidad`:** muestra únicamente los enlaces que cumplen línea de vista y despeje Fresnel.
  - **`Red final`:** muestra la topología mínima definitiva propuesta por el Árbol de Steiner.

### Interacción sobre el mapa
- **En `Mapa 2D`:**
  - **Clic izquierdo:** agrega una localidad en ese punto (máximo 10; bloquea agua o `NoData`) o selecciona un enlace para mostrar su perfil inferior.
  - **Arrastrar:** desplaza (*pan*) el mapa.
  - **Rueda del mouse:** acerca o aleja el zoom.
- **En `Relieve 3D`:**
  - **Arrastrar:** rota la cámara orbital (azimut y elevación).
  - **Rueda del mouse:** ajusta la distancia de la cámara.

### Panel derecho
1. **ZONA DE ESTUDIO:** muestra dimensiones del DEM, límites geográficos, rango de elevación y el botón **`Seleccionar DEM(s)`** para cargar archivos externos.
2. **UBICACIÓN Y REFERENCIAS GEOGRÁFICAS:**
   - **`Mi GPS`:** estima tu ubicación aproximada (requiere internet).
   - **`Identificar`:** consulta el nombre geográfico (Nominatim/OSM) del último punto donde estuvo el cursor sobre el mapa.
   - **`Mapa OSM`:** despliega un mini-mapa de teselas OpenStreetMap de la zona actual.
   - **`Cargar / actualizar capas OSM sobre 2D`:** descarga vectores actualizados de Overpass API para el DEM activo.
   - **`Lago` / `Ríos` / `Vías` / `Lugares`:** enciende o apaga cada capa vectorial OSM.
3. **LOCALIDADES A CONECTAR:** selector de escenario (`Juli y 6 comunidades`, `Ilave, Juli, Pomata + interior` o `Vacío`), lista de localidades con elevación, renombrado y eliminación.
4. **PARÁMETROS DE RADIO:** frecuencia, factor $k$ y sliders de `Alcance Rmax`, `Torre localidad`, `Torre repetidora`, `Despeje Fresnel` y `Picos candidatos`.
5. **RESULTADO Y EXPORTACIÓN:**
   - **`Calcular topología mínima`:** ejecuta el pipeline completo mostrando el avance en 4 fases.
   - **Tarjetas KPI:** repetidoras finales vs. KMB, número de enlaces y km totales, `%` de poda KD-Tree y factor de ahorro QuadTree.
   - **Lista de enlaces:** clic en cualquier fila para abrir su perfil Fresnel inferior (muestra distancia, `% F1` real y margen en dB).
   - **`Radio Mobile`:** copia al portapapeles el reporte estructurado con coordenadas DMS/decimales, alturas y enlaces.
   - **`Copiar CSV` / `Guardar CSV`:** exporta nodos y enlaces en formato tabular UTF-8.

---

## 2. Cómo obtener y cargar nuevos DEMs reales

`TiticacaMesh.exe` lee de forma nativa los siguientes formatos (incluso seleccionando **varios archivos a la vez** para formar un mosaico automático):

| Formato | Extensión | Notas de compatibilidad |
|---|---|---|
| **GeoTIFF** | `.tif`, `.tiff` | Copernicus GLO-30 / SRTM / ALOS en WGS84 (`EPSG:4326`), sin compresión o con compresión `DEFLATE` (Float32, Int16 o UInt16). |
| **SRTM HGT** | `.hgt` | Teselas estándar de 1 arco-segundo (`3601×3601`, ~30 m) o 3 arco-segundos (`1201×1201`, ~90 m). El nombre del archivo debe conservar el formato estándar (ej. `S16W070.hgt`). |
| **ESRI ASCII Grid** | `.asc` | Cabecera estándar (`ncols`, `nrows`, `xllcorner`, `yllcorner`, `cellsize`, `NODATA_value`). |
| **Paquetes ZIP** | `.zip` | Puede contener una o varias teselas `.tif`, `.hgt` o `.asc` comprimidas con DEFLATE o sin compresión. |

### Fuentes gratuitas recomendadas para Puno u otras regiones
- **OpenTopography** (Copernicus GLO-30 DEM 30 m): seleccionar región en WGS84 y descargar en formato GeoTIFF.
- **USGS EarthExplorer** (SRTM 1 Arc-Second Global): descargar en formato `.tif` o `.hgt`.

---

## 3. Validación de enlaces en Radio Mobile o CloudRF

1. Tras calcular la red, pulsa **`Radio Mobile`** (copia el reporte al portapapeles) o **`Guardar CSV`**.
2. En **Radio Mobile** (o **Radio Mobile Online**):
   - Crea las unidades copiando la latitud/longitud (DMS o decimal) y altura de torre (`15 m` para localidades, `30 m` para repetidoras, o el valor elegido en los sliders).
   - Configura la misma frecuencia (ej. `5800 MHz`) y factor de refracción $k = 4/3$ (`1.333`).
   - Evalúa los enlaces listados (`Unidad A ↔ R1`, etc.) y compara el porcentaje de despeje de la 1.ª Zona de Fresnel (`% F1`) y la pérdida en espacio libre (`FSPL`) reportados por `TiticacaMesh.exe`.
