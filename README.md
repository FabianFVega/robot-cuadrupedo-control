<div align="center">

# 🕷️ Robot cuadrúpedo con control inteligente

### Un robot araña que orbita un cilindro: PID, control difuso, redes neuronales y neurodifuso validados en la planta física

[![Informe final](https://img.shields.io/badge/📄_Informe_final-IEEE_PDF-0A66C2?style=for-the-badge)](docs/Informe_Final_IEEE_Robot_Cuadrupedo.pdf)
[![Universidad Distrital](https://img.shields.io/badge/Universidad_Distrital-Control_Inteligente-8B0000?style=for-the-badge)](#-equipo)

![ESP8266](https://img.shields.io/badge/ESP8266-Arduino-00979D?logo=arduino&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![Controladores](https://img.shields.io/badge/controladores_en_el_robot-7-2ea44f)
![Muestras reales](https://img.shields.io/badge/muestras_reales-17_096-orange)
![Órbitas](https://img.shields.io/badge/órbitas_de_90°_probadas-35-blueviolet)

<img src="docs/img/robot.jpg" alt="Robot cuadrúpedo ACEBOTT QD020 con sensores" width="460"/>

*Planta final: ACEBOTT QD020, 395.2 g, 8 servos MG90S (solo se controlan las 4 rodillas).*

</div>

---

## 📌 Contenido

- [Resumen](#-resumen)
- [Resultados principales](#-resultados-principales)
- [Arquitectura](#-arquitectura)
- [Controladores implementados](#-controladores-implementados)
- [Estructura del repositorio](#-estructura-del-repositorio)
- [Cómo usarlo](#-cómo-usarlo)
- [Galería](#-galería)
- [Equipo](#-equipo)
- [Referencias](#-referencias)

---

## 🧭 Resumen

El enunciado del curso pide controlar la posición y la velocidad angular de un bípedo que gira sobre un riel alrededor de un punto fijo (inspirado en el LegLab del MIT). Lo adaptamos a un **cuadrúpedo ACEBOTT QD020** con un grado de libertad por pata, que debe **rodear un tubo de 11.5 cm a 20 cm de distancia hasta un ángulo pedido (0–360°)**. El riel se reemplaza por sensores:

| Variable | Sensor | Caracterización |
|---|---|---|
| Ángulo φ y velocidad angular ω | MPU6050 (giroscopio) | escala ×1.0165, error < 1° en 360° |
| Distancia al tubo *d* | VL53L0X (láser) | *d* = 0.9721ℓ − 1.047 cm, ±0.3 cm |
| Ángulo de cada rodilla | 4 × AS5600 (vía TCA9548A) | tabla de 11 puntos por pata |

**Pasos principales**

1. **Modelado de la rodilla** por Euler–Lagrange y PI-D por lugar de las raíces, discretizado con Tustin (*T<sub>s</sub>* = 20 ms).
2. **Marcha alternada:** el giro, que no era repetible, se convirtió en un actuador casi lineal (*k<sub>uff</sub>* = −0.061 (°/s)/%), identificado con un solo ensayo.
3. **Control en cascada giro–distancia**, sobre el que se cambian en caliente **siete controladores** (`rn=0..8`).
4. **Redes entrenadas con 17 096 muestras reales**, cada una en menos de 5 s.
5. **35 órbitas de 90°** en el piso para compararlos.

---

## 🏆 Resultados principales

<div align="center">
<img src="docs/img/comparacion_controladores.png" alt="Comparación de los siete controladores en el robot" width="820"/>
</div>

| Controlador (`rn`) | Órbitas | Error de parada | σ<sub>φ</sub> | RMS distancia | u medio | En el piso |
|---|:-:|:-:|:-:|:-:|:-:|---|
| PID (0) | 7 | 5.3° | 4.5° | 7.6 cm | 76 % | últimas 3–4 cerca de 90° |
| MLP + PI (2) | 4 | 1.7° | 1.2° | 7.8 cm | 78 % | 3 en 90°, 1 se pasó |
| PID + perceptrón (1) | 5 | 1.9° | 2.2° | 8.4 cm | 68 % | 4 en 90°, 1 se perdió |
| **MLP + perceptrón (3)** | 5 | 1.8° | 1.7° | 9.1 cm | 72 % | **5 de 5, sin pérdidas** |
| Difuso Mamdani (6) | 5 | 2.0° | 1.2° | 9.1 cm | **59 %** | las 5 se pasaron de 90° |
| PID difuso adaptativo (7)\* | 4 | 1.4° | **1.1°** | 14.2 cm | 56 % | ganancias adaptadas en línea |
| Neurodifuso ANFIS (8)\* | 5 | **1.2°** | 1.3° | 13.9 cm | 73 % | 1 de 5 perdió el tubo |

<sub>\* Sesión con la batería descargándose; su error de distancia no es comparable con las demás filas.</sub>

> **Conclusiones clave**
> - Los controladores inteligentes paran a **1.2–2.0°** del objetivo (PID: 5.3°) y son más repetibles.
> - El error de distancia es casi igual para todos (7.6–9.1 cm). El análisis de Routh lo explica: el lazo de distancia es lento (~115 s frente a ~25 s de órbita) y con *k<sub>ie</sub>* = 0.02 queda al límite de estabilidad (*k<sub>ie</sub>* < 0.0177).
> - La mejora debe venir del actuador (girar más mientras avanza) o de reducir *k<sub>ie</sub>*, no de otra técnica de control.
> - Todos los controladores juntos ocupan **0.6–2.6 %** del ciclo de 20 ms en la ESP8266.

---

## 🧩 Arquitectura

### Control de la órbita en cascada

<div align="center">
<img src="docs/img/control_cascada.png" alt="Diagrama de control en cascada" width="820"/>
</div>

- **Lazo interno (giro):** PI · perceptrón · Mamdani incremental. Su salida *u* es el porcentaje de un ciclo de 2 s en marcha de giro.
- **Lazo externo (distancia):** PID · MLP 2-8-1 · Mamdani · PID difuso adaptativo · ANFIS. Su salida *corr* corrige la velocidad angular deseada.
- **Rodillas:** PI-D discreto a 20 ms (polos |z| ≤ 0.709, MF 68.6°, MG 9.5 dB).

### Electrónica

<div align="center">
<img src="docs/img/diagrama_electrico.png" alt="Diagrama eléctrico con dos dominios de alimentación" width="820"/>
</div>

Hay dos dominios de alimentación con tierra común. La **ESP8266 principal** ejecuta la marcha, el PID, la órbita y el WiFi. La **ESP8266 de sensores** lee los sensores cada 20 ms y los envía por UART (115 200 Bd, 50 líneas/s, con suma XOR). La PC se conecta por WiFi al AP `RobotPID` (192.168.4.1:80).

---

## 🧠 Controladores implementados

| `rn` | Controlador | Lazo | Detalle |
|:-:|---|---|---|
| 0 | **PID en cascada** | giro + distancia | PI de giro + PD+I de distancia |
| 1 | **Perceptrón** | giro | salida incremental con tanh, regla delta |
| 2 | **MLP 2-8-1** | distancia | retropropagación con parada temprana |
| 3 | **Perceptrón + MLP** | ambos | — |
| 6 | **Difuso Mamdani** | ambos | 5 triángulos por variable, 25 reglas, centroide |
| 7 | **PID difuso adaptativo** | distancia | Takagi–Sugeno de orden 0 que ajusta *K<sub>p</sub>*, *K<sub>i</sub>*, *K<sub>d</sub>* en línea |
| 8 | **Neurodifuso ANFIS** | distancia | Sugeno de primer orden, 9 reglas, aprendizaje híbrido (LSE + gradiente) |

<details>
<summary><b>📈 Entrenamiento con datos reales</b></summary>

| Red | Datos (ent./val.) | Épocas | Tiempo | R² val. |
|---|---|:-:|:-:|:-:|
| Perceptrón tanh | 8548 / 8548 | 40 | 1.9 s | 0.965 |
| Perceptrón lineal | 8548 / 8548 | 40 | 1.4 s | 0.984 |
| MLP 2-8-1 | 7006 / 7005 | 1500 | 4.6 s | 0.9999 |
| ANFIS 9 reglas | 7005 / 7006 | 500 | 3.8 s | 0.9999 |

Las redes se entrenan en la PC y la ESP solo propaga hacia adelante. El código en C coincide con Python (diferencia < 10⁻⁴).

<img src="docs/img/entrenamiento_sim_vs_real.png" alt="Entrenamiento con datos simulados frente a reales" width="820"/>
</details>

---

## 📁 Estructura del repositorio

```
robot-cuadrupedo-control/
├── 📄 docs/
│   ├── Informe_Final_IEEE_Robot_Cuadrupedo.pdf   ← informe final (5-dic-2026)
│   ├── Caracterizacion_de_sensores.xlsx
│   ├── Cronograma_Proyecto_Control_Inteligente.xlsx
│   ├── cambios_16nov_sensores.md
│   └── img/                                      ← figuras del README
├── ⚙️ firmware/
│   ├── esp_principal_pid_4patas_v2/              ← ESP principal: marcha, PID, órbita, redes, WiFi
│   ├── esp_principal_octubre/                    ← misma base con la configuración de octubre
│   ├── esp_sensores_pata_v2/                     ← ESP de sensores: 4×AS5600, MPU6050, VL53L0X
│   ├── marcha_basica/
│   └── prueba_iman_as5600/
├── 🧮 modelado/                                  ← PID de la pata, simulación de la órbita, entrenamiento de redes
├── 💻 pc/                                        ← monitor en tiempo real y consola de comandos (Python)
└── 📊 resultados/                                ← gráficas y tablas de las pruebas
```

> Cada `.ino` está en una carpeta con su mismo nombre, como lo exige el IDE de Arduino.

---

## 🚀 Cómo usarlo

**1. Firmware.** Cargue `firmware/esp_sensores_pata_v2` en la ESP de sensores y `firmware/esp_principal_pid_4patas_v2` en la ESP principal (Arduino IDE, placa ESP8266).

**Conexiones:**
- TX de la ESP de sensores → RX de la ESP principal, GND común, 115 200 Bd.
- Servos de rodilla (FI, FD, TI, TD): pines D8, D4, D5, D0.
- Canales del multiplexor para los AS5600 (FI, FD, TI, TD): 0, 7, 1, 2. MPU6050 en el canal 5 y VL53L0X en el canal 6.

**2. PC.** Conecte la PC a la red WiFi `RobotPID` y ejecute:

```bash
pip install -r pc/requirements.txt
cd pc
python monitor_presentacion.py      # monitor en tiempo real (órbita, redes en vivo, CSV)
# o bien
python pc_pid_4patas.py             # consola de comandos y calibración de las rodillas
```

**3. Ensayo de órbita.** Ponga el robot a 20 cm del tubo sobre la línea de 0°. Envíe la configuración (`control=0`, ganancias, `actuador=2`, límites de *u*, `rn=`, ángulo objetivo) y pulse **INICIAR**. Todo queda registrado en `resultados/*.csv`.

**Comandos útiles:** `ref=`, `kp=`/`ki=`/`kd=` (o `kp1..4=` por pata), `modo=pid|abierto`, `marcha=1|0`, `rn=`, `rnact=sigmoide|tanh|lineal`, `pidtipo=pid|pi-d`, `vel=`, `kuff=`, `escalon`, `calibrar`.

---

## 🖼️ Galería

<table>
<tr>
<td align="center" width="50%"><img src="docs/img/orbitas_reales.png" alt="Órbitas reales de 90 grados"/><br/><sub>Órbitas reales de 90°: ángulo, distancia y acción (PID, MLP + PI, Mamdani)</sub></td>
<td align="center" width="50%"><img src="docs/img/superficies_control.png" alt="Superficies de control"/><br/><sub>Superficies de control: Mamdani frente a PID y ANFIS aprendido con datos reales</sub></td>
</tr>
<tr>
<td align="center"><img src="docs/img/pid_difuso_adaptativo.png" alt="PID difuso adaptativo"/><br/><sub>PID difuso adaptativo en 6 órbitas reales: factores f<sub>p</sub>, f<sub>i</sub>, f<sub>d</sub></sub></td>
<td align="center"><img src="docs/img/monitor_tiempo_real.png" alt="Monitor en tiempo real"/><br/><sub>Supervisión en tiempo real (rn=7, reproducida desde el CSV)</sub></td>
</tr>
</table>

---

## 👥 Equipo

<div align="center">

| | |
|---|---|
| **Fabian Segura** | **Brandon Bernal** |
| **Juan Beltran** | |

**Control Inteligente** — Prof. Jorge Andrés Puerto Acosta, Ph.D.<br/>
Universidad Distrital Francisco José de Caldas · Bogotá · 2026

</div>

---

## 📚 Referencias

1. J. A. Puerto Acosta, *Proyecto de Control Inteligente*, enunciado, Univ. Distrital F.J.C., 2026.
2. M. H. Raibert, *Legged Robots That Balance*. MIT Press, 1986.
3. E. H. Mamdani y S. Assilian, "An experiment in linguistic synthesis with a fuzzy logic controller," *Int. J. Man-Mach. Stud.*, vol. 7, n.º 1, pp. 1–13, 1975.
4. Z.-Y. Zhao, M. Tomizuka y S. Isaka, "Fuzzy gain scheduling of PID controllers," *IEEE Trans. SMC*, vol. 23, n.º 5, pp. 1392–1398, 1993.
5. J.-S. R. Jang, "ANFIS: Adaptive-network-based fuzzy inference system," *IEEE Trans. SMC*, vol. 23, n.º 3, pp. 665–685, 1993.

La lista completa está en el [informe final](docs/Informe_Final_IEEE_Robot_Cuadrupedo.pdf).

<details>
<summary><b>📝 Cómo citar</b></summary>

```bibtex
@misc{segura2026cuadrupedo,
  author = {Segura, Fabian and Bernal, Brandon and Beltran, Juan},
  title  = {Robot cuadrúpedo que orbita un cilindro: PID, control difuso,
            redes neuronales y neurodifuso validados en la planta física},
  year   = {2026},
  note   = {Informe final, Control Inteligente, Universidad Distrital F.J.C.},
  url    = {https://github.com/FabianFVega/robot-cuadrupedo-control}
}
```
</details>

<div align="center">
<sub>Hecho con ☕, servos MG90S y muchas órbitas alrededor de un tubo.</sub>
</div>
