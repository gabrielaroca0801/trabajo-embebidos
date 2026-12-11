# Open-Source Automated Coffee Roaster (ESP32 + FreeRTOS)

Este repositorio contiene la arquitectura IoT, documentación de hardware, esquemáticos, lista de materiales y el artículo científico del tostador automatizado de café desarrollado para la asignatura de Sistemas Embebidos de la Universidad del Cauca.

## Equipo y Distribución de Responsabilidades

* **Gabriel Fernando Aroca Albán** (`garoca@unicauca.edu.co`)  
  *Rol:* Arquitectura principal del sistema, desarrollo de firmware en ESP32 (FreeRTOS, telemetría MQTT, respaldo en MicroSD), implementación del gateway en Raspberry Pi (SQLite WAL, servidor web local e integración con ThingSpeak) y apoyo en diseño de maqueta.

* **Melissa Andrea Ordoñez Mora** (`manordonez@unicauca.edu.co`)  
  *Rol:* Desarrollo del código fuente base del firmware (primera entrega en ESP-IDF / FreeRTOS, enlace al final del documento), validación funcional y apoyo en diseño de maqueta.

* **Pablo Andrés Collazos Tobar** (`pcollazost@unicauca.edu.co`)  
  *Rol:* Apoyo parcial en el diseño físico de la maqueta y ejercicios preliminares de laboratorio en Raspberry Pi (sin participación en el desarrollo del código fuente final del proyecto).

## Estructura del Repositorio
* `/esp32`: Firmware final en C sobre ESP-IDF / FreeRTOS (control térmico, reloj RTC, MicroSD *Store-and-Forward* y cliente MQTT).
* `/raspberry_pi`: Gateway en Python (`logger_nube.py`), base de datos SQLite en modo WAL, servidor web local (`servidor_web.py`) e interfaz en vivo.
* `/HardwareX_Tostador_Cafe.pdf`: Artículo completo formato HardwareX.
* `/SCH_Schematic1.png`: Diagrama esquemático en EasyEDA.
* `/BOM_Tostador.xlsx`: Lista detallada de componentes y costos.

## Código Fuente Base (Firmware — Primera Entrega)
El código fuente inicial en C desarrollado sobre ESP-IDF / FreeRTOS se encuentra alojado en el siguiente repositorio:
👉 [Repositorio de Firmware Base - ESP32 Coffee Roaster](https://github.com/Melissa-Ordonez/sample_project_prueba_sd_max_reloj.git)
