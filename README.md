# Open-Source Automated Coffee Roaster (ESP32 + FreeRTOS + Raspberry Pi IoT)

Este repositorio contiene el desarrollo completo, la arquitectura IoT, la documentación de hardware, los esquemáticos, la lista de materiales, las evidencias de pruebas y el artículo científico del tostador automatizado de café desarrollado para la asignatura de **Sistemas Embebidos** de la **Universidad del Cauca**.

## Equipo y Distribución de Responsabilidades

* **Gabriel Fernando Aroca Albán** (`garoca@unicauca.edu.co`)  
  *Rol:* Arquitectura principal del sistema, desarrollo de firmware en ESP32 (FreeRTOS, telemetría MQTT, respaldo en MicroSD), implementación del gateway en Raspberry Pi (SQLite WAL, servidor web local e integración con ThingSpeak) y apoyo en diseño de maqueta.

* **Melissa Andrea Ordoñez Mora** (`manordonez@unicauca.edu.co`)  
  *Rol:* Desarrollo del código fuente base del firmware (primera entrega en ESP-IDF / FreeRTOS, enlace al final del documento), validación funcional y apoyo en diseño de maqueta.

* **Pablo Andrés Collazos Tobar** (`pcollazost@unicauca.edu.co`)  
  *Rol:* Apoyo parcial en el diseño físico de la maqueta y ejercicios preliminares de laboratorio en Raspberry Pi (sin participación en el desarrollo del código fuente final del proyecto).

---

## Estructura del Repositorio

> **Nota para evaluación:** La versión definitiva, funcional y unificada del proyecto se encuentra en la carpeta **`Entrega_final/`**. Las carpetas listadas en el bloque de histórico corresponden únicamente a subidas parciales o versiones intermedias con errores cargadas durante el proceso de depuración y revisión.

### Entrega Definitiva
* **`Entrega_final/`**: Código fuente final y completo del proyecto (firmware definitivo de la ESP32 sobre ESP-IDF / FreeRTOS, gateway en Python para Raspberry Pi con SQLite WAL, servidor web local con Flask, sincronizador por lotes hacia ThingSpeak, scripts de arranque reproducible y documentación final).

### Documentación, Hardware y Evidencias
* **`articulo/`**: Artículo científico completo del proyecto en formato HardwareX.
* **`esquematico/`**: Diagramas esquemáticos del circuito electrónico desarrollados en EasyEDA.
* **`cafe_bom/`**: Lista detallada de materiales (BOM), componentes y costos del prototipo.
* **`data_sheets/ docs/`**: Hojas de datos (datasheets) y documentación técnica de sensores, actuadores y módulos empleados.
* **`fotos_prototipo/`**: Registro fotográfico del montaje físico y pruebas del prototipo.
* **`archivo_csv/`**: Archivos `.csv` de telemetría y registros de respaldo capturados durante las pruebas.

### Histórico de Subidas Parciales y Revisión *(no corresponden a la versión final)*
* **`codigo_final/`**: Subida parcial previa durante iteraciones de integración (contiene código previo a correcciones finales).
* **`last_upload_trabajofinal/`**: Respaldo intermedio de código cargado para revisión antes del cierre del proyecto.
* **`code_pending_revision/`**: Borradores y fragmentos de código con errores pendientes de depuración y revisión.
* **`loggernube/`**: Versiones preliminares del script puente hacia ThingSpeak previas a la implementación completa de SQLite WAL y cola persistente.
* **`test/`**: Scripts y pruebas unitarias aisladas de periféricos y comunicaciones.
* **`verzzion_idk/`**: Respaldo temporal de pruebas intermedias durante la resolución de fallos.

---

## 1. Arquitectura del Sistema

```text
+--------------------------------------------------+
|                    ESP32 (FreeRTOS)              |
|  - MAX6675 (SPI3)        - DS3231 RTC (I2C 0x68) |
|  - LCD 16x2 + Botones    - SSR / Motor / Fan     |
|  - MicroSD (SPI2): tueste.csv / pendiente.csv    |
|                    + sync.pos (Store & Forward)  |
+-------------------------+------------------------+
                          | Wi-Fi LAN / MQTT QoS 1 (1 Hz)
                          v
+--------------------------------------------------+
|                 Raspberry Pi 3                   |
|  +--------------------------------------------+  |
|  | Broker Mosquitto (puerto 1883, LAN)        |  |
|  +---------------------+----------------------+  |
|                        | 127.0.0.1:1883          |
|                        v                         |
|  +--------------------------------------------+  |
|  | logger_nube.py (lee credenciales de .env)  |  |
|  | - Inserta cada trama (UNIQUE timestamp)    |  |
|  | - Lee pendientes WHERE enviado_ts IS NULL  |  |
|  | - Sube lotes (bulk_update.json, >= 15 s)   |  |
|  | - Backoff exponencial y vaciado rapido     |  |
|  +----------+-----------------------+---------+  |
|             |                       |            |
|             v                       |            |
|  +-----------------------+          |            |
|  | SQLite: tostadora.db  |          |            |
|  | (WAL + sync=FULL)     |          |            |
|  +----------+------------+          |            |
|             | Solo lectura (RO)     |            |
|             v                       |            |
|  +-----------------------+          |            |
|  | servidor_web.py       |          |            |
|  | Flask (:5000)         |          |            |
|  | GET /                 |          |            |
|  | GET /api/datos        |          |            |
|  +----------+------------+          |            |
+-------------|-----------------------|------------+
              | LAN (100% offline)    | HTTPS POST (lotes)
              v                       v
  +-----------------------+  +---------------------+
  | Navegador en PC/Movil |  | ThingSpeak Cloud    |
  | http://<IP_PI>:5000   |  | bulk_update.json    |
  +-----------------------+  +---------------------+
```

---

## 2. Hardware, Periféricos y Control en Tiempo Real (ESP32)

El nodo de control corre sobre **ESP-IDF + FreeRTOS**, separando el control térmico crítico (prioridades altas) de las comunicaciones Wi-Fi/MQTT y el almacenamiento en MicroSD (prioridad baja) mediante colas IPC:

* **MicroSD (`SPI2_HOST`):** `CS → GPIO 5`, `SCK → GPIO 18`, `MOSI → GPIO 23`, `MISO → GPIO 19` (formato FAT32).
* **Termocupla Tipo K + MAX6675 (`SPI3_HOST`):** `CS → GPIO 4`, `SCK → GPIO 12`, `SO (MISO) → GPIO 36 (VP)` (bus dedicado a 400 kHz para evitar contención en MISO con la MicroSD).
* **Reloj RTC DS3231 (`I2C`):** Dirección `0x68` con batería de respaldo para garantizar marcas de tiempo reales sin depender de Internet ni de la hora de la Raspberry Pi.
* **Interfaz local y actuadores:** Pantalla LCD 16x2 (modo 4 bits), botones de perfil/emergencia (GPIOs 34 y 35 con *pull-up* externo; GPIO 32 con *pull-up* interno), relé de estado sólido SSR en lógica **Active LOW**, ventilador de enfriamiento, motor agitador y buzzer de alarma.
* **Seguridad térmica (FSM):** Estados `IDLE`, `ROAST_ACTIVE` y `EMERGENCY`, control por histéresis (`±2.0 °C`), parada de emergencia *fail-safe* ante sobretemperatura (`MAX_SAFE_TEMP_C`) o falla de sonda abierta (`0x04`), y retorno seguro de objetivos a `0` al finalizar o abortar el ciclo.

---

## 3. Estrategia de Persistencia, Seguridad y Tolerancia a Fallos

* **Nivel ESP32 (corte de Wi-Fi o apagado de la Raspberry Pi):** `vTaskSDLogger` registra el histórico completo en `/sdcard/tueste.csv`. Si falla la confirmación MQTT **QoS 1 (`PUBACK`)**, las tramas se encolan en `/sdcard/pendiente.csv` usando `/sdcard/sync.pos` como puntero persistente y se drenan en estricto orden cronológico al restablecer la conexión.
* **Nivel Raspberry Pi (corte de Internet o apagado abrupto de la RPi):** `logger_nube.py` persiste cada trama en `tostadora.db` con `PRAGMA journal_mode = WAL`, `PRAGMA synchronous = FULL` y restricción `UNIQUE(timestamp)` con `INSERT OR IGNORE` (cero duplicados). La cola de publicación reside en disco mediante la columna `enviado_ts`, nunca únicamente en RAM.
* **Publicación en ThingSpeak (`logger_nube.py`):** Corre desacoplada del suscriptor MQTT y sube lotes de hasta **960 muestras** mediante `bulk_update.json`, respetando el intervalo mínimo de 15 s del plan gratuito y preservando el `created_at` del DS3231. Marca `enviado_ts` únicamente tras confirmar **HTTP 200 o 202**; maneja explícitamente rechazos (`0`), errores `401`, `429` y *timeouts*, aplicando **backoff exponencial** (hasta 120 s) y despacho rápido ante desconexión de la ESP32.
* **Seguridad de credenciales (`.env`):** El `Channel ID` y la `Write API Key` de ThingSpeak se cargan desde un archivo externo `.env` (con permisos `chmod 600`), excluido del control de versiones mediante `.gitignore`.
* **Servidor Web Local (`servidor_web.py` + `templates/index.html`):** Expone el panel en el puerto `5000` y el endpoint `GET /api/datos?desde_id=N` con consultas parametrizadas (`?`) y conexión de solo lectura (`PRAGMA query_only = ON`). La interfaz opera **100 % offline** (sin CDNs externos), actualiza gráfica (`<canvas>`) y tabla incremental (últimas 50 filas), muestra la hora de última actualización, el contador en vivo de registros **enviados/pendientes** hacia ThingSpeak y se recupera automáticamente ante caídas del servidor sin recargar la página.

---

## 4. Mapeo de Campos en ThingSpeak

| Campo | Nombre y Unidad | Variable en SQLite / JSON | Rango / Valores |
| :--- | :--- | :--- | :--- |
| **Field 1** | Temperatura (°C) | `temp_c` | `float` (°C) |
| **Field 2** | Temperatura Objetivo (°C) | `target_c` | `float` (°C) según perfil |
| **Field 3** | Calefactor SSR (0/1) | `heater` | `0 = OFF`, `1 = ON` |
| **Field 4** | Ventilador (0/1) | `fan` | `0 = OFF`, `1 = ON` |
| **Field 5** | Motor Agitador (0/1) | `motor` | `0 = OFF`, `1 = ON` |
| **Field 6** | Estado FSM (0=IDLE, 1=TUESTE, 2=EMERG) | `state` | `0`, `1`, `2` |
| **Field 7** | Perfil Activo (0-3) | `profile` | `0` a `3` |
| **Field 8** | Tiempo Restante (s) | `remaining_s` | `0` a `120` s |
| **Status** | Diagnóstico del sistema (`Show Status`) | `status` | `OK`, `EMERGENCIA`, `ERR_MAX6675`, `ERR_RTC` |

---

## 5. Esquema de la Base de Datos SQLite (`tostadora.db`)

Configuración de integridad y concurrencia aplicada al inicializar la base:
* `PRAGMA journal_mode = WAL;` (lecturas concurrentes desde Flask sin bloquear al suscriptor MQTT)
* `PRAGMA synchronous = FULL;` (protección frente a cortes abruptos de energía)
* `PRAGMA busy_timeout = 5000;`

```sql
CREATE TABLE IF NOT EXISTS telemetria (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    timestamp TEXT NOT NULL UNIQUE,
    temp_c REAL,
    target_c REAL,
    heater INTEGER,
    fan INTEGER,
    motor INTEGER,
    state INTEGER,
    profile INTEGER,
    remaining_s INTEGER,
    status TEXT,
    trama_json TEXT,
    enviado_ts TEXT DEFAULT NULL
);

CREATE INDEX IF NOT EXISTS idx_telemetria_pendientes
ON telemetria (id) WHERE enviado_ts IS NULL;
```

* **`timestamp` (`UNIQUE`):** Marca de tiempo ISO 8601 originada en el RTC DS3231 de la ESP32; junto con `INSERT OR IGNORE` impide duplicados.
* **`enviado_ts`:** Permanece `NULL` mientras el registro está pendiente de publicación; se registra la marca temporal únicamente tras recibir HTTP `200`/`202` desde ThingSpeak.

---

## 6. Dependencias y Configuración

### Dependencias Python (Raspberry Pi — `requirements.txt`)
```bash
python3 -m venv ~/prueba_bmp280_env
source ~/prueba_bmp280_env/bin/activate
pip install -r ~/estacion_i2c/logger/requirements.txt
```
Librerías principales: `Flask`, `paho-mqtt` y `requests`.

### Dependencias ESP-IDF (`idf_component.yml`)
* `espressif/mqtt`

### Variables de Entorno (`~/estacion_i2c/logger/.env`)
Crear el archivo `.env` a partir de la plantilla y restringir sus permisos con `chmod 600 .env` (nunca subir a Git):

```env
MQTT_BROKER=127.0.0.1
MQTT_PORT=1883
MQTT_TOPIC=sensores/esp32/max6675
THINGSPEAK_CHANNEL_ID=TU_CHANNEL_ID
THINGSPEAK_WRITE_API_KEY=TU_WRITE_API_KEY
INTERVALO_ENVIO_SEG=16
```

---

## 7. Procedimiento de Arranque Reproducible (tras apagado)

### Opción A — Arranque automatizado con script (recomendado)
```bash
cd ~/estacion_i2c/logger
./iniciar.sh
```

Consultar logs en vivo:
```bash
tail -f ~/estacion_i2c/logger/logs/logger_nube.log
```

Detener ambos servicios:
```bash
~/estacion_i2c/logger/detener.sh
```

### Opción B — Arranque manual paso a paso (en orden)
1. **Verificar o iniciar Mosquitto:**
   ```bash
   sudo systemctl start mosquitto
   sudo systemctl status mosquitto --no-pager
   ```
2. **Terminal 1 — Activar entorno virtual e iniciar `logger_nube.py`:**
   ```bash
   source ~/prueba_bmp280_env/bin/activate
   cd ~/estacion_i2c/logger
   python3 logger_nube.py
   ```
3. **Terminal 2 — Activar entorno virtual e iniciar `servidor_web.py`:**
   ```bash
   source ~/prueba_bmp280_env/bin/activate
   cd ~/estacion_i2c/logger
   python3 servidor_web.py
   ```
4. **Obtener la IP de la Raspberry Pi y abrir el monitor en el navegador (`http://<IP_PI>:5000`):**
   ```bash
   hostname -I
   ```

---

## 8. Comandos de Verificación

* **Integridad de SQLite, modo WAL y conteos de sincronización:**
  ```bash
  python3 -c "import sqlite3, os; c=sqlite3.connect(os.path.expanduser('~/estacion_i2c/logger/tostadora.db')); print('Integridad:', c.execute('PRAGMA integrity_check;').fetchone()[0]); print('Journal:', c.execute('PRAGMA journal_mode;').fetchone()[0]); print('Total:', c.execute('SELECT COUNT(*) FROM telemetria').fetchone()[0]); print('Enviados:', c.execute('SELECT COUNT(*) FROM telemetria WHERE enviado_ts IS NOT NULL').fetchone()[0]); print('Pendientes:', c.execute('SELECT COUNT(*) FROM telemetria WHERE enviado_ts IS NULL').fetchone()[0])"
  ```
* **Probar endpoint JSON de la API local:**
  ```bash
  curl -s "[http://127.0.0.1:5000/api/datos?desde_id=0&limite=5](http://127.0.0.1:5000/api/datos?desde_id=0&limite=5)"
  ```
* **Inspeccionar tramas MQTT en vivo:**
  ```bash
  mosquitto_sub -h localhost -t "#" -v
  ```

---

## 9. Resultados de Pruebas de Continuidad (Extremo a Extremo)

Ensayos ejecutados sobre red local Wi-Fi con muestreo de 1 Hz (ESP32 + DS3231) y sincronización por lotes hacia ThingSpeak:

| Caso de prueba | Duración del corte | Registros SQLite (`COUNT(*)`) | Registros ThingSpeak (`Entries`) | Duplicados | Tiempo de puesta al día | Integridad SQLite (`PRAGMA integrity_check`) | Observaciones reales de la prueba |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **P2 — Corte de Internet (LAN activa)** | 5 min 12 s | 378 | 378 | 0 | 43 s | `ok` (`wal`) | La página local siguió actualizando en LAN mientras el contador de pendientes subió hasta 312. Al volver Internet, el *backoff* completó el ciclo activo y subió el lote por `bulk_update.json` (HTTP 202); por congestión en la red Wi-Fi los puntos tardaron ~6 s adicionales en reflejarse en ThingSpeak. |
| **P3 — Desconexión abrupta de la Raspberry Pi** | 5 min 04 s | 369 | 369 | 0 | 1 min 07 s (4 ciclos) | `ok` (`wal`) | La ESP32 continuó operando y respaldó en `/sdcard/pendiente.csv` + `sync.pos`. Tras energizar la RPi y ejecutar `./iniciar.sh`, el drenado por MQTT QoS 1 y la subida a ThingSpeak tomaron 4 ciclos; el último bloque tardó ~5 s extra por carga de red, conservando los `created_at` del DS3231. |
| **W3 — Caída del servidor web local** | 15 s | N/A | N/A | 0 | 2 s tras relanzar | `ok` (`wal`) | Al detener `servidor_web.py`, la interfaz mostró aviso de sin conexión sin errores en la consola del navegador; al relanzar se recuperó automáticamente sin recargar la página. |
| **T3 — Auditoría de fidelidad (5 registros al azar)** | — | 5 / 5 coinciden | 5 / 5 coinciden | 0 | — | `ok` (`wal`) | Comparación de 5 filas aleatorias de `tostadora.db` contra `feeds.csv` exportado de ThingSpeak: valores idénticos y marcas de tiempo consistentes (UTC = hora local + 5 h). |

---

## Código Fuente Base (Firmware — Primera Entrega)

El código fuente inicial en C desarrollado sobre ESP-IDF / FreeRTOS se encuentra alojado en el siguiente repositorio:  
👉 [Repositorio de Firmware Base - ESP32 Coffee Roaster](https://github.com/Melissa-Ordonez/sample_project_prueba_sd_max_reloj.git)
