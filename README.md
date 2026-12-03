# TinyML Study Behavior Recognition

Real-time recognition of study behavior at a desk with on-device machine learning.
An ESP32-S3 classifies desk sounds with an INT8 1D-CNN and fuses the result with
desk vibration, seat presence and room conditions measured by an STM32 sensor hub.
The fused state (typing, writing, thinking, passive learning, music, empty seat) is
published over MQTT to a browser dashboard with a Pomodoro timer and daily statistics.

![ESP32-S3](https://img.shields.io/badge/ESP32--S3-ESP--IDF%205.5-red) ![STM32](https://img.shields.io/badge/STM32F103-HAL-03234B) ![TFLM](https://img.shields.io/badge/TinyML-TFLite%20Micro%20INT8-orange) ![MQTT](https://img.shields.io/badge/MQTT-TLS-660066) ![License](https://img.shields.io/badge/license-MIT-green)

## System overview

```mermaid
flowchart LR
    subgraph HUB[STM32F103 sensor hub]
        IMU[MPU6050<br/>desk vibration]
        RAD[LD2410<br/>24 GHz presence]
        DHT[DHT22<br/>temp / humidity]
        BH[BH1750<br/>light]
    end
    subgraph AI[ESP32-S3 inference node]
        MIC[INMP441 I2S mic] --> MFCC[MFCC 198 x 20] --> CNN[INT8 1D-CNN<br/>5 classes] --> SM[EMA + hysteresis]
        SM --> FUS[Fusion state machine]
    end
    HUB -- "UART 921600<br/>status line / 100 ms" --> FUS
    FUS -- "MQTT over TLS<br/>JSON" --> BRK[(Mosquitto)]
    BRK -- "MQTT over WebSocket" --> WEB[Browser dashboard]
    WEB -- "HTTP /cmd" --> SRV[ESP32-S3 dashboard server<br/>RGB status LED]
    SRV -. "serves index.html" .-> WEB
```

| Node | Role |
|---|---|
| `firmware/stm32_sensor_hub` | Samples the MPU6050 at 100 Hz and computes a 0.5 s vibration RMS. Reads LD2410 per-gate energies, DHT22 and BH1750. Streams a status line with per-sensor fault flags every 100 ms. |
| `firmware/esp32s3_inference_node` | Captures audio, extracts MFCCs (ESP-DL), runs the TFLite Micro model, fuses audio, vibration and presence, and publishes the result over MQTT. |
| `firmware/esp32s3_dashboard_server` | Serves the dashboard page and shows Pomodoro events (study, break, finished, warning) on the on-board RGB LED. |
| `broker/` | Mosquitto configuration (TLS for the ESP32, WebSocket for the browser) and a certificate generator. |

## Audio model

| Item | Value |
|---|---|
| Input | 2 s at 16 kHz, hop 0.5 s, MFCC 198 frames x 20 coefficients |
| MFCC | 25 ms Hann window, 10 ms hop, 40 mel bins (50-7600 Hz), pre-emphasis 0.97, lifter 22 |
| Model | 1D-CNN, full INT8 quantisation, 172 KB (`model/model_1dcnn_int8.tflite`) |
| Classes | `type`, `writing`, `music`, `speech`, `noise` |
| Runtime | TensorFlow Lite Micro with ESP-NN kernels, 900 KB tensor arena in PSRAM |

The microphone driver applies the same gain, DC blocker and limiter that were used
to record the training set, and the MFCC pre-emphasis state is reset for every window,
as in training.

## Sensor fusion

Raw class probabilities are smoothed with an EMA (alpha 0.3). The label switches only
after 3 consecutive windows above 60 % confidence, and is then held for 2 windows.

| Stable audio class | Desk vibration | Presence | State |
|---|---|---|---|
| any | any | no | `Empty` |
| `music` | any | yes | `Music` |
| `type` / `writing` | yes | yes | `Typing` / `Writing` |
| `type` / `writing` | no | yes | `Thinking` (or held, see below) |
| `speech` | any | yes | `PassiveLearning` |
| `noise`, silence | any | yes | `Thinking` |

- Typing and writing are held for 1.5 s through short pauses, so that a brief gap
  between keystrokes is not reported as thinking.
- The vibration threshold is calibrated automatically: while the radar reports an
  empty seat, the node tracks the vibration noise floor and adds a margin.
- The node also tracks **focus time**. This is continuous study time that starts at the
  first typing or writing and survives short thinking or listening periods. Focus time
  above 15 minutes (configurable) is flagged as `deep_work`.

## Fault handling

Each sensor is supervised, and the system keeps running in a degraded mode instead of
reporting a wrong state.

| Fault | Detection | Reaction |
|---|---|---|
| MPU6050 missing / I2C error | 10 failed reads in a row (100 ms) | IMU flag set. Failed reads are never fed to the filter (`\|a\| = 0` would look like a 1 g shock). The I2C peripheral is reset and the IMU re-initialised every second. |
| LD2410 silent or in basic mode | No valid frame for 1 s; frames are checked for header, length, type, markers and footer | Radar flag set. Engineering mode is requested again every 5 s. The ESP32 assumes the seat is occupied and runs on audio only. |
| UART error on the radar link | HAL error callback | DMA reception restarts. |
| DHT22 | 3 failed reads (timeout on every edge, checksum, range) | DHT flag set, temperature and humidity omitted. |
| BH1750 | 3 failed reads | Light flag set, bus reset, re-init every 5 s. |
| STM32 hang | Independent watchdog, 1 s | MCU reset. |
| Hub link lost | No valid line for 1 s on the ESP32 | Audio-only mode, `link: false`. |
| Microphone missing | I2S timeouts or a constant data word for 2 s | Classifier skipped, `mic: false`. |

## MQTT payload

Topic `study/behavior`. A message is sent on every state change, and every 500 ms
otherwise.

```json
{
  "state": "Typing", "ai": "type", "conf": 87.3,
  "focus_s": 1260, "deep_work": true,
  "health": {"mic": true, "link": true, "radar": true, "imu": true, "dht": true, "light": true},
  "env": {"t": 27.5, "h": 61.0, "lux": 320}
}
```

## Hardware

| Signal | STM32F103C8 (Blue Pill) | ESP32-S3 inference node |
|---|---|---|
| MPU6050 SCL / SDA | PB6 / PB7 (I2C1) | |
| BH1750 SCL / SDA (ADDR to GND) | PB10 / PB11 (I2C2) | |
| DHT22 data | PB0 | |
| LD2410 TX / RX (256000 baud) | PA3 / PA2 (USART2, RX on circular DMA) | |
| Hub link (921600 baud) | PA9 TX / PA10 RX (USART1) | GPIO18 RX / GPIO17 TX (UART1) |
| INMP441 WS / SCK / SD (L/R to GND) | | GPIO4 / GPIO5 / GPIO6 |

The inference node needs an ESP32-S3 module with PSRAM (developed on ESP32-S3-N16R8).
The dashboard server runs on any ESP32-S3 DevKitC; its WS2812 LED is on GPIO48
(set `CONFIG_DASH_RGB_LED_GPIO` for other boards).

## Repository layout

```
tinyml-study-behavior-recognition/
├── firmware/
│   ├── stm32_sensor_hub/          STM32CubeMX + Keil MDK project, GCC/CMake build
│   │   ├── Core/                  CubeMX-generated startup code (main.c, ISRs, MSP)
│   │   ├── app/                   sensor_hub.c: scheduling, supervision, link protocol
│   │   ├── sensors/               mpu6050, ld2410, dht22, bh1750 drivers
│   │   ├── gcc/                   toolchain file, linker script, newlib stubs
│   │   └── MDK-ARM/               Keil project
│   ├── esp32s3_inference_node/    ESP-IDF project
│   │   ├── main/                  pipeline, fusion, MQTT, Kconfig
│   │   └── components/            inmp441, mfcc_espdl, tflm_mfcc_model, stm32_link, mqtt_cert
│   └── esp32s3_dashboard_server/  ESP-IDF project, main/web/index.html, rgb_led
├── model/                         model_1dcnn_int8.tflite
├── broker/                        mosquitto.conf, generate_certs.sh
└── test/                          host unit test of the link parser
```

## Build and run

**1. Broker.** Create the certificates with the broker address, then start Mosquitto.

```bash
cd broker
./generate_certs.sh 192.168.137.1
mosquitto -c mosquitto.conf -v
```

**2. Inference node** (ESP-IDF 5.5). ESP-DL, TFLite Micro and ESP-NN are downloaded by
the component manager. `broker/certs/ca.crt` is embedded at build time.

```bash
cd firmware/esp32s3_inference_node
idf.py set-target esp32s3
idf.py menuconfig        # Study monitor: Wi-Fi, broker URI, topic, deep-work threshold
idf.py build flash monitor
```

**3. Dashboard server.**

```bash
cd firmware/esp32s3_dashboard_server
idf.py set-target esp32s3
idf.py menuconfig        # Study dashboard: Wi-Fi, LED GPIO
idf.py build flash monitor
```

Open `http://<board-ip>/`. The broker and the Pomodoro lengths can be changed with URL
parameters, for example
`http://<board-ip>/?broker=ws://192.168.137.1:9001&study=1500&break=300`.

**4. STM32 sensor hub.** Open `firmware/stm32_sensor_hub/MDK-ARM/stm32_sensor_hub.uvprojx`
in Keil MDK 5, or build with GCC:

```bash
cmake -S firmware/stm32_sensor_hub -B build/stm32 -G Ninja
cmake --build build/stm32        # stm32_sensor_hub.elf / .hex / .bin
```

CI builds all three firmware images (ESP-IDF v5.5.1 and arm-none-eabi-gcc) and runs the
host unit test on every push. The dashboard server also builds with ESP-IDF 6.x; the
inference node needs 5.x until ESP-DL and ESP-DSP support the GCC 15 toolchain.

## Limitations

- The model was trained on recordings from one desk and one microphone placement;
  other rooms need new data.
- Presence uses radar gates 0 to 4 (up to 3.75 m), so other people in that range count
  as present.
- The broker configuration allows anonymous clients and is intended for a closed lab
  network.

## License

MIT, see [LICENSE](LICENSE). The ST HAL and CMSIS files under `Drivers/` keep their
original licenses.
