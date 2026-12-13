# Tostador de Café ESP32 - IoT Level 1

Proyecto ESP-IDF para tostadora de café de bajo costo con ESP32, FreeRTOS, arquitectura de 3 capas, seguridad funcional básica, registro en SD y documentación Doxygen.

## Hardware base
- ESP32 DevKit 30 pines
- MAX6675 + termocupla tipo K
- SSR-40DA + placa calefactora 110 VAC
- Motorreductor N20 12 V + módulo MOSFET LR7843
- Ventilador 12 V + MOSFET
- MicroSD SPI
- Fuente 12 V + LM2596 5 V

## Compilar
```bash
idf.py set-target esp32
idf.py build
idf.py flash monitor
```

## Capas
- Interacción: consola serial provisional. Se puede ampliar a LCD/botones.
- Procesamiento/Servicios: configuración, proceso, monitoreo, control, seguridad, registro, supervisión.
- Física: drivers MAX6675, SSR, motor, ventilador y SD.

## Estado actual del proyecto

El proyecto consiste en una tostadora de café instrumentada mediante un ESP32, utilizando ESP-IDF y FreeRTOS para la adquisición de variables, gestión del proceso de tostión, almacenamiento persistente y comunicación con una Raspberry Pi, lo anteriormente mencionado adicionado al proyecto base, las adiciones se hicieron de acuerdo a lo visto en la segunda parte del curso SISTEMAS EMBEBIDOS Y TIEMPO REAL .

El sistema integra una arquitectura IoT que permite la supervisión local y remota de las variables del proceso, manteniendo la adquisición y el almacenamiento de información incluso ante interrupciones de conectividad.

### Estado de los subsistemas

|      Subsistema   |                     Implementación               | 
|-------------------|--------------------------------------------------|
|        ESP32      |          Adquisición, procesamiento y control    | 
|       FreeRTOS    |            Gestión de tareas concurrentes        | 
|       MAX6675     |          Temperatura del café y del tambor       | 
|        HX711      |              Medición del peso del café          | 
|     OLED SH1106   |                   Visualización local            | 
|      RTC DS3231   |                 Referencia temporal UTC          | 
|        SNTP       |          Sincronización automática del reloj     | 
|      microSD      |        Almacenamiento persistente de mediciones  | 
|        NVS        |         Persistencia de secuencias confirmadas   | 
|        WiFi       |             Conectividad del nodo embebido       | 
|        MQTT       |           Transmisión de telemetría con QoS 1    |  
|     Mosquitto     |              Broker con autenticación y ACL      | 
|    Raspberry Pi   |                       Gateway IoT                | 
|       SQLite      |           Almacenamiento local y deduplicación   | 
|       systemd     |              Administración de servicios         | 
|      Dashboard    |         Monitorización local cada 5 segundos     | 
|     ThingSpeak    |         Publicación remota mediante HTTPS        | 
| Etapa de potencia | Accionamiento de resistencia, motor y ventilador |
| Esquemático KiCad |        Documentación del diseño electrónico      | 

### Características implementadas

- Adquisición de temperatura del café, temperatura del tambor y peso.
- Máquina de estados para reposo, tostión, enfriamiento, alarma y finalización.
- Separación de buses SPI para las termocuplas y la microSD.
- Sincronización temporal mediante RTC DS3231 y SNTP.
- Uso de UTC como referencia temporal común en toda la arquitectura.
- Almacenamiento persistente mediante microSD, NVS y SQLite.
- Comunicación MQTT con QoS 1, LWT y reconexión automática.
- Mecanismo store-and-forward para recuperar mediciones pendientes.
- Confirmación de almacenamiento mediante ACK de aplicación.
- Prevención de registros duplicados mediante identificador de nodo y secuencia.
- Autenticación MQTT mediante usuarios, contraseñas y listas de control de acceso.
- Dashboard local con actualización incremental mediante HTTP.
- Publicación independiente en ThingSpeak mediante HTTPS y envío por lotes.
- Gestión de servicios y respaldos mediante systemd.

### Resultados de integración

Resultados registrados durante la demostración del 10 de diciembre de 2026:

|                Indicador                 |  Resultado  |
|------------------------------------------|------------:|
|      Mediciones almacenadas en SQLite    |    11.975   |
|   Mediciones confirmadas en ThingSpeak   |    9.941    |
|   Mediciones pendientes de publicación   |    1.891    |
|       Mediciones sin fecha válida        |     143     |
| Conflictos de sincronización registrados |      0      |
|   Porcentaje de publicación confirmada   |    83,01 %  |
|     Periodo de adquisición configurado   |  1 segundos |
| Intervalo de actualización del dashboard |  5 segundos |
|            Temperatura objetivo          |    205 °C   |
|          Protocolo de telemetría         |  MQTT QoS 1 |
|           Referencia temporal            |     UTC     |

Los resultados corresponden a una captura del sistema durante su funcionamiento y no representan necesariamente el estado actual de la base de datos.

### Resiliencia y continuidad del servicio

El sistema fue diseñado para reducir la dependencia de la conexión a Internet. La adquisición de datos, la comunicación MQTT, el almacenamiento en SQLite y la visualización local pueden funcionar dentro de la red LAN.

Cuando se interrumpe la conexión a Internet, las mediciones pendientes permanecen almacenadas en SQLite. Al recuperar la conectividad, el publicador independiente reanuda la sincronización con ThingSpeak, conservando el timestamp original generado por el ESP32.

Si se interrumpe la comunicación entre el ESP32 y la Raspberry Pi, el mecanismo store-and-forward permite conservar mediciones en la microSD para su posterior transmisión.

### Aspectos por mejorar

- Ajustar la calibración y tara de la celda de carga.
- Validar integralmente el comportamiento térmico y la etapa de potencia.
- Optimizar y evaluar el tiempo de sincronización de grandes cantidades de registros históricos.

### Estado general

El proyecto cuenta con una arquitectura IoT funcional para la adquisición, almacenamiento, comunicación y monitorización de las variables de una tostadora de café. La integración del ESP32, Raspberry Pi, SQLite, dashboard y ThingSpeak demuestra la implementación de una solución distribuida con mecanismos de persistencia, sincronización temporal y recuperación de datos.

El sistema se encuentra en una etapa de prototipo funcional, con oportunidades de mejora relacionadas con la calibración y validación térmica.
