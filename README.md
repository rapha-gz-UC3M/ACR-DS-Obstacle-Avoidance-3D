# 3D Obstacle Avoidance and Control using Dynamical Systems

**Proyecto final de laboratorio · Arquitecturas de Control de Robots · Universidad Carlos III de Madrid (curso 2026-27)**

Control reactivo de un brazo de 7 GDL (KUKA LWR 4+) mediante **sistemas dinámicos autónomos** $\dot{x} = f(x)$ aprendidos de demostraciones, con **evitación de obstáculos 3D por modulación** del campo de velocidades: sin replanificar trayectorias y con convergencia global al atractor garantizada por Lyapunov.

![MATLAB](https://img.shields.io/badge/MATLAB-R2016b%2B-orange) ![Licencia](https://img.shields.io/badge/licencia-GPL--3.0-blue)

<p align="center">
  <img src="docs/img/demo_E3.gif" width="49%" alt="E3: cápsula y pared en L cóncava"/>
  <img src="docs/img/demo_E2.gif" width="49%" alt="E2: obstáculo dinámico"/>
</p>
<p align="center"><i>Izquierda: el brazo rodea una cápsula inclinada y una pared en L cóncava (E3). Derecha: esquiva una caja que se mueve por la mesa (E2).</i></p>

**Vídeo de demostración:** _(añade aquí el enlace de YouTube)_ · **Memoria:** _(añade aquí el enlace al PDF)_

---

## Índice
1. [Qué hace](#qué-hace)
2. [Instalación y ejecución](#instalación-y-ejecución)
3. [Estructura del repositorio](#estructura-del-repositorio)
4. [Correspondencia con el enunciado](#correspondencia-con-el-enunciado)
5. [Formulación matemática](#formulación-matemática)
6. [Escenarios y resultados](#escenarios-y-resultados)
7. [Visualización: visor 3D, vídeos y modelos .glb](#visualización-visor-3d-vídeos-y-modelos-glb)
8. [Limitaciones](#limitaciones)
9. [Uso de IA generativa y código de terceros](#uso-de-ia-generativa-y-código-de-terceros)
10. [Referencias](#referencias)

---

## Qué hace

```mermaid
flowchart LR
    A["Demostraciones 3D<br/>(KUKA LWR)"] --> B["PC-GMM"]
    B --> C["LPV-DS estable f(x)<br/>(P-QLF)"]
    C --> D["Modulación<br/>M(x) = E D E⁻¹"]
    O["Obstáculos 3D<br/>Γ(x), n(x)"] --> D
    D --> E["ẋ_mod saturada<br/>‖ẋ‖ ≤ v_max"]
    E --> F["Cinemática inversa<br/>q̇ = J† [ẋ_mod ; ω] + N q̇₀"]
    R["DS de orientación<br/>SO(3)"] --> F
    G["Repulsión del<br/>cuerpo del brazo"] --> F
    F --> H["Brazo LWR 7 GDL<br/>(Robotics Toolbox)"]
```

1. **Aprende** un sistema dinámico no lineal globalmente estable (LPV-DS) a partir de demostraciones reales grabadas con un KUKA LWR (dataset *via-point* de `ds-opt`).
2. **Modela obstáculos 3D** (esferas, elipsoides, cajas redondeadas, cápsulas y formas cóncavas por composición) mediante su función de distancia $\Gamma(x)$.
3. **Modula** la velocidad del DS cerca de los obstáculos para rodearlos, también si se mueven, y conserva la convergencia al atractor.
4. **Controla el brazo** usando el DS como generador de trayectorias del efector. Se usa cinemática inversa diferencial con límites articulares reales, control de la orientación en SE(3) y evitación con todo el cuerpo del brazo gracias a su redundancia.
5. **Extra:** controlador de impedancia pasivo con la dinámica completa del robot, capaz de absorber empujones externos.

---

## Instalación y ejecución

### Requisitos
- **MATLAB R2016b o posterior.**
- Toolboxes: **Statistics and Machine Learning** (`pdist`, para PC-GMM) y **Optimization** (`fmincon`, para la matriz P de la función de Lyapunov). Sin la Optimization Toolbox el código funciona igual, pero con P = I.
- No hace falta instalar nada más: YALMIP, PENLAB, SeDuMi, ds-opt, phys-gmm y la Robotics Toolbox 9.10 vienen en [`third_party/`](third_party/README.md).

### Ejecución
```bash
git clone https://github.com/<tu-usuario>/<nombre-del-repo>.git
```
1. Abre MATLAB en la carpeta del repositorio.
2. Ejecuta **`main.m`** (F5), o por secciones con Ctrl+Enter. El script añade las rutas solo, llamando a `setup_paths.m`.
3. Las figuras, los vídeos y los modelos 3D se guardan en `resultados/`.

### Opciones (sección 1 de `main.m`)

| Opción | Valores | Qué hace |
|---|---|---|
| `DS_TIPO` | `'lpvds'` / `'lineal'` | DS no lineal aprendido o DS lineal $\dot x = A(x - x^*)$ |
| `APRENDER_DS` | `true` / `false` | Aprende el LPV-DS (PC-GMM + P-QLF) o usa el modelo pre-aprendido de `ds-opt/models`. Si el aprendizaje falla, usa el pre-aprendido automáticamente |
| `DATASET`, `TRAYECTORIAS`, `SUBMUESTREO` | | Demostraciones usadas (por defecto `3D_viapoint_3.mat`, trayectorias 1, 3, 5, 7 y 9) |
| `ESCENARIOS` | subconjunto de `[0 1 2 3 4]` | Simulaciones del brazo que se lanzan |
| `ANIMAR` | `true` / `false` | Animación 3D de cada escenario |
| `ESTILO_ROBOT` | `'toolbox'` / `'solido'` | Brazo dibujado con `robot.plot` de la toolbox o con cilindros de radio real |
| `INTERACTIVO` | `true` / `false` | Visor 3D tras cada animación (girar cámara, pausa, barra de tiempo) |
| `GUARDAR_VIDEO` | `true` / `false` | Graba un `.mp4` de cada animación |
| `EXPORTAR_GLB` | `true` / `false` | Exporta cada escenario como modelo 3D animado `.glb` + visor `.html` |
| `V_MAX` | m/s | Saturación de la velocidad cartesiana del efector |

**Tiempo de cálculo:** los escenarios cinemáticos (E0–E3) tardan unos segundos cada uno. E4 integra la dinámica completa (`robot.accel`) y tarda de 1 a 3 minutos. Con `INTERACTIVO = true` el script espera a que pulses **Continuar** en cada visor.

---

## Estructura del repositorio

```
.
├── main.m                        Script principal: reproduce TODAS las figuras y simulaciones
├── setup_paths.m                 Añade src/ y third_party/ al path
├── src/
│   ├── ds/                       Sistemas dinámicos
│   │   ├── load_3D_demos.m           carga de demostraciones 3D
│   │   ├── learn_lpvds_3D.m          aprendizaje LPV-DS (PC-GMM + P-QLF)
│   │   ├── crear_ds_lineal.m         DS lineal  ẋ = A(x − x*)
│   │   ├── integrar_ds.m             integración de Euler de un DS
│   │   ├── analizar_estabilidad.m    Lyapunov: prueba analítica y empírica
│   │   └── ds_orientacion.m          DS de orientación en SO(3)
│   ├── obstaculos/               Modelado de obstáculos y modulación
│   │   ├── crear_obstaculo.m         superelipsoide, cápsula, compuesto (cóncavo)
│   │   ├── gamma_obstaculo.m         Γ(x), normal n(x) y distancia
│   │   ├── estado_obstaculo.m        posición/velocidad c(t) de obstáculos móviles
│   │   ├── mov_oscilante.m           trayectoria x_obs(t) de vaivén
│   │   ├── ds_modulado.m             M(x) = E D E⁻¹, varios obstáculos, saturación
│   │   └── puntos_alrededor.m        puntos iniciales arriba/abajo/lados
│   ├── robot/                    Modelo del brazo
│   │   ├── crear_robot_lwr.m         KUKA LWR 4+ (D-H, dinámica, límites reales)
│   │   ├── ik_dls.m                  cinemática inversa numérica (configuración inicial)
│   │   ├── error_orientacion.m       error eje-ángulo log(R_d Rᵀ)
│   │   ├── puntos_brazo.m            puntos de los eslabones
│   │   └── repulsion_brazo.m         repulsión del cuerpo del brazo
│   ├── control/                  Controladores y simulación
│   │   ├── simular_robot_cinematico.m  q̇ = J† [ẋ_mod; ω] + N q̇₀  (E0–E3)
│   │   ├── controlador_pasivo_ds.m     impedancia pasiva basada en DS
│   │   └── simular_robot_ds.m          simulación dinámica (E4)
│   └── visualizacion/            Figuras, animación y exportación 3D
│       ├── figura_trayectorias.m     DS nominal vs modulado desde varios puntos
│       ├── graficas_escenario.m      figura resumen de cada escenario
│       ├── animar_simulacion.m       animación + visor 3D interactivo
│       ├── dibujar_obstaculo.m  dibujar_brazo.m  dibujar_brazo_solido.m  dibujar_gmm3D.m
│       ├── exportar_glb.m            exportador glTF 2.0 (.glb) + visor HTML
│       ├── mallas_obstaculo.m
│       └── guardar_figura.m          guarda las figuras en PNG
├── third_party/
│   ├── README.md                 Origen y licencias de las dependencias
│   └── exercise1_learning/       Paquete de la práctica (sin modificar)
├── docs/
│   └── img/                      Figuras y GIF de este README (ejecución de referencia)
├── resultados/                   Salida de main.m (ignorada por git)
├── LICENSE
└── README.md
```

---

## Correspondencia con el enunciado

### Requisitos obligatorios (hasta 8,0)

| Requisito | Implementación | Evidencia |
|---|---|---|
| **2.1** DS autónomo $\dot x = f(x)$ en $\mathbb{R}^3$ | `src/ds/learn_lpvds_3D.m` (no lineal), `src/ds/crear_ds_lineal.m` (lineal) | Fig. 1 |
| **2.1** Estabilidad de Lyapunov, analítica y empírica | `src/ds/analizar_estabilidad.m` | Fig. 2 |
| **2.2** Obstáculo 3D con $\Gamma(x) \ge 1$ | `src/obstaculos/gamma_obstaculo.m`, `crear_obstaculo.m` | Fig. 3 |
| **2.2** Normal $n = \nabla\Gamma$ y base ortonormal $[n, e_1, e_2]$ | `gamma_obstaculo.m` (gradiente), `ds_modulado.m` (`base_tangente`) | |
| **2.3** $M(x) = E D E^{-1}$, $D = \mathrm{diag}(\lambda_1,\lambda_2,\lambda_3)$, $\dot x_{mod} = M f(x)$ | `src/obstaculos/ds_modulado.m` | |
| **2.4** Escena 3D con atractor, superficie y ≥ 5 trayectorias (encima, debajo, lados) | `src/visualizacion/figura_trayectorias.m` | Fig. 3: 8 trayectorias |
| **2.4** Control del brazo con $\dot q = J^\dagger(q)\,\dot x_{mod}$ | `src/control/simular_robot_cinematico.m` | Escenarios E0–E3 |

### Extras (hasta +3,0)

| Nivel | Extra | Implementación | Evidencia |
|---|---|---|---|
| L1 | Varios obstáculos con ponderación por distancia | `ds_modulado.m` (pesos $\omega_k$) | Fig. 4, E1, E3, E4 |
| L1 | Obstáculo dinámico con trayectoria $x_{obs}(t)$ continua | `mov_oscilante.m`, `ds_modulado.m` | E2 |
| L2 | Saturación de velocidad conservando la dirección, con los **límites reales del LWR 4+** | `ds_modulado.m`, `simular_robot_cinematico.m`, `simular_robot_ds.m` | panel de velocidades de E0–E4 |
| L2 | Geometrías no esféricas: paralelepípedo, **cápsula** y **cóncava** por composición de elipsoides | `crear_obstaculo.m`, `gamma_obstaculo.m` | Fig. 4, E3 |
| L3 | Evitación con todo el brazo (no solo el efector) | `repulsion_brazo.m`, en el espacio nulo | curvas "brazo" de E1–E4 |
| L3 | Control en SE(3) (posición + orientación) | `ds_orientacion.m` | curva θ de E0–E4 |
| (+) | Control de impedancia pasivo con dinámica completa y perturbación externa | `controlador_pasivo_ds.m`, `simular_robot_ds.m` | E4 |

---

## Formulación matemática

### 1. Sistema dinámico estable (LPV-DS)

```math
\dot{x} = f(x) = \sum_{k=1}^{K} \gamma_k(x)\,\big(A_k x + b_k\big), \qquad
\gamma_k(x) = \frac{\pi_k\,\mathcal{N}(x \mid \mu_k, \Sigma_k)}{\sum_j \pi_j\,\mathcal{N}(x \mid \mu_j, \Sigma_j)}
```

- Las $\gamma_k$ salen de un **PC-GMM**, un GMM bayesiano no paramétrico con un prior "físicamente consistente" que agrupa los puntos por posición y por dirección de velocidad.
- $A_k$ y $b_k$ se obtienen con una optimización semidefinida (YALMIP + PENLAB) sujeta a las restricciones **P-QLF**:

```math
A_k^\top P + P A_k = Q_k \prec 0, \qquad b_k = -A_k x^* \qquad \forall k
```

**Estabilidad (analítica).** Con $V(x) = (x - x^*)^\top P\,(x - x^*)$ y $b_k = -A_k x^*$:

```math
\dot V = 2(x-x^*)^\top P f(x) = \sum_k \gamma_k(x)\,(x-x^*)^\top \big(A_k^\top P + P A_k\big)(x-x^*) < 0 \quad \forall x \neq x^*
```

porque $\gamma_k \ge 0$ y $\sum_k \gamma_k = 1$. Por tanto $x^*$ es **globalmente asintóticamente estable**.

**Estabilidad (empírica).** `analizar_estabilidad.m` comprueba tres cosas: que $\lambda_{max}(A_k^\top P + P A_k) < 0$ para todo $k$, que $\dot V < 0$ en 4000 puntos aleatorios (Monte Carlo) y que $V(x(t))$ decrece a 0 a lo largo de trayectorias simuladas.

### 2. Obstáculos en $\mathbb{R}^3$

En coordenadas del obstáculo, $\tilde x = R^\top (x - c(t))$:

| Tipo | $\Gamma(x)$ |
|---|---|
| Elipsoide / esfera ($p_i = 1$), paralelepípedo redondeado ($p_i = 2$–$4$) | $\Gamma = \sum_{i=1}^{3} \left( \tilde x_i / a_i \right)^{2 p_i}$ |
| Cápsula (segmento $[P_1, P_2]$ y radio $r$) | $\Gamma = \left( d(x, [P_1 P_2]) / r \right)^2$ |
| Compuesto, p. ej. cóncavo en L | $\Gamma = \min_i \Gamma_i(x)$ |

En todos los casos $\Gamma < 1$ significa dentro, $\Gamma = 1$ en la superficie y $\Gamma > 1$ fuera. A los semiejes se les suma un **margen de seguridad** (el radio de la pinza).

- **Normal:** $n(x) = \nabla \Gamma / \lVert \nabla \Gamma \rVert$.
- **Base ortonormal:** $E(x) = [\,n,\ e_1,\ e_2\,]$, con $e_1 \perp n$ y $e_2 = n \times e_1$.

### 3. Matriz de modulación

```math
M(x) = E(x)\,D(x)\,E(x)^{-1}, \qquad
D(x) = \mathrm{diag}\!\left(1 - \frac{\omega}{\Gamma^{1/\rho}},\ 1 + \frac{\omega}{\Gamma^{1/\rho}},\ 1 + \frac{\omega}{\Gamma^{1/\rho}}\right)
```

```math
\dot{x}_{mod} = M(x)\,\big(f(x) - \dot x_o\big) + \dot x_o
```

- El autovalor **normal** vale 0 en la frontera, así que no se puede atravesar. Los **tangenciales** (> 1) aceleran el rodeo.
- Lejos del obstáculo ($\Gamma \to \infty$), $M \to I$ y se recupera el DS aprendido.
- Sin "efecto cola": cuando el robot ya se aleja del obstáculo ($n^\top f \ge 0$) no se frena.
- **Varios obstáculos:** $M = \prod_k M_k$, con pesos $\omega_k = \prod_{i \ne k} \frac{\Gamma_i - 1}{(\Gamma_k - 1) + (\Gamma_i - 1)}$.
- **Obstáculos móviles:** se modula la velocidad relativa al obstáculo, $f - \dot x_o$.
- **Saturación:** si $\lVert \dot x \rVert > v_{max}$, se escala $\dot x \leftarrow \dot x \, v_{max}/\lVert \dot x \rVert$, lo que conserva la dirección.

### 4. Control del brazo (cinemático)

```math
\dot q = J^{\#}(q) \begin{bmatrix} \dot x_{mod} \\ \omega_{des} \end{bmatrix} + \big(I - J^{+} J\big)\,\dot q_0,
\qquad J^{\#} = J^\top (J J^\top + \lambda^2 I)^{-1}
```

- **Orientación (SE(3)):** $\omega_{des} = k_\omega\, \log(R^* R^\top)^\vee = k_\omega\,\theta\,k$. Con $V_o = \theta^2$ se obtiene $\dot\theta = -k_\omega \theta$, es decir, convergencia exponencial.
- **Espacio nulo** (7 − 6 = 1 GDL redundante): $\dot q_0 = -K_n (q - q_{rest}) + \sum_i J_i^\top F_i$. Aquí $F_i = k_{rep}(d_0 - d_i)\, n_i$ es la repulsión sobre puntos de los eslabones que están a menos de $d_0$ de un obstáculo.
- **Límites reales del LWR 4+:** si algún $|\dot q_i| > \dot q_{i,max}$ (110, 110, 128, 128, 204, 184 y 184 °/s), se escala todo $\dot q$ por el mismo factor.

### 5. Extra: control de impedancia pasivo (dinámica completa)

```math
\tau = J_p^\top \big(-D(x)\,(\dot x - \dot x_{mod})\big) + J_o^\top D_o(\omega_{des} - \omega) + N\,\tau_0 + g(q) + C(q,\dot q)\,\dot q
```

$D(x) = Q\,\mathrm{diag}(\lambda_1, \lambda_2, \lambda_2)\,Q^\top$ tiene como primer eje $f/\lVert f \rVert$ (Kronander & Billard, 2016). No hay rigidez hacia una trayectoria fija: si se empuja al robot, el DS da la nueva velocidad desde donde esté. Los pares se saturan con los límites reales (176, 176, 100, 100, 100, 38 y 38 N·m), y se integra $\ddot q$ = `robot.accel`.

---

## Escenarios y resultados

Los obstáculos del robot se colocan **sobre la trayectoria nominal** del DS (a un porcentaje de su longitud), así que interfieren sea cual sea el DS aprendido. Se apoyan en una mesa a z = 0,15 m y sobresalen 3 cm por encima de esa trayectoria.

| Escenario | Control | Descripción |
|---|---|---|
| **E0** | cinemático | DS **sin** modulación (línea base): el brazo atraviesa los obstáculos |
| **E1** | cinemático | Cilindro + caja: varios obstáculos estáticos |
| **E2** | cinemático | Caja que va y viene por la mesa (±12 cm, periodo de 5 s) y cruza la trayectoria cuando llega la pinza |
| **E3** | cinemático | Cápsula inclinada + pared en L cóncava |
| **E4** | pasivo (dinámica) | Cilindro + caja y un empujón de 25 N hacia abajo durante 0,3 s |

En todos los escenarios la pinza empieza apuntando hacia abajo y el DS de orientación la gira 90° sobre su eje mientras se mueve.

### Sistema dinámico aprendido y estabilidad

En la ejecución de referencia, el LPV-DS se aprendió con PC-GMM + P-QLF y salieron **K = 7** componentes. La condición de Lyapunov se cumple en todas: $\max_k \lambda_{max}(A_k^\top P + P A_k) = -10^{-3} < 0$. Además, $\dot V < 0$ en el **100 %** de los 4000 puntos Monte Carlo.

| Fig. 1 · Demostraciones, gaussianas y flujo del DS | Fig. 2 · Estabilidad de Lyapunov |
|---|---|
| ![](docs/img/01_ds_aprendido.png) | ![](docs/img/02_estabilidad_lyapunov.png) |

### Evitación de obstáculos (requisito 2.4 y extras L1–L2)

Hay 8 puntos iniciales detrás del obstáculo: encima, debajo, a los lados y en las diagonales. Las líneas discontinuas son el DS sin modular, que atraviesa el obstáculo; las continuas, el DS modulado, que lo rodea y llega siempre al atractor.

**Fig. 3a** · Elipsoide con el DS aprendido
![](docs/img/03a_elipsoide_lpvds.png)

**Fig. 3b** · Elipsoide con un DS lineal (flujo recto: se aprecia mejor el efecto de $M(x)$)
![](docs/img/03b_elipsoide_ds_lineal.png)

**Fig. 4** · Cápsula + obstáculo cóncavo en L (composición de elipsoides), combinando dos obstáculos
![](docs/img/04_capsula_y_concavo.png)

### Brazo robótico

Holgura mínima = distancia a la superficie **real** del obstáculo (< 0 significa colisión). En el brazo se descuenta el radio de los eslabones (6 cm). Los resultados son de la ejecución de referencia en MATLAB con el DS aprendido.

| Escenario | Control | ¿Llega al atractor? | Duración | Holgura mín. pinza | Holgura mín. brazo |
|---|---|---|---|---|---|
| E0 · sin modulación | cinemático | sí | 10,5 s | **−3,7 / −6,7 cm (colisión)** | **−0,8 / −5,8 cm (colisión)** |
| E1 · cilindro + caja | cinemático | sí | 7,2 s | 6,3 / 10,8 cm | 10,3 / 11,6 cm |
| E2 · caja móvil | cinemático | sí | 9,0 s | 6,8 cm | 3,9 cm |
| E3 · cápsula + pared en L | cinemático | sí | 8,3 s | 6,9 / 9,4 cm | 8,9 / 7,2 cm |
| E4 · pasivo + empujón de 25 N | pasivo (dinámica) | sí | 8,0 s | 6,3 / 11,0 cm | 10,3 / 11,2 cm |

- Error final de orientación < 0,4° en todos los escenarios.
- Ninguna articulación llegó a saturar su límite real de velocidad.
- En E4 el par máximo fue de 50,8 N·m, por debajo de los 176 N·m de los ejes 1–2.

| E0 · sin modulación (línea base) | E1 · varios obstáculos estáticos |
|---|---|
| ![](docs/img/E0_sin_modulacion.png) | ![](docs/img/E1_obstaculos_estaticos.png) |
| **E2 · obstáculo dinámico** | **E3 · cápsula + pared en L cóncava** |
| ![](docs/img/E2_obstaculo_dinamico.png) | ![](docs/img/E3_capsula_pared_L.png) |

Cada figura muestra:
- la escena 3D con varias posturas del brazo;
- la holgura de la pinza y del brazo con cada obstáculo;
- la convergencia en posición, $V(x)$ y orientación;
- el seguimiento de la velocidad del DS;
- las velocidades articulares normalizadas por su límite real (o los pares, en E4).

---

## Visualización: visor 3D, vídeos y modelos .glb

| Salida | Cómo verla |
|---|---|
| **Visor interactivo en MATLAB** (`INTERACTIVO = true`) | Arrastra con el ratón para girar la cámara (también durante la animación), usa la rueda para el zoom. Tiene Reproducir/Pausa en bucle, barra de tiempo, vistas predefinidas, órbita automática y velocidad de x0,25 a x2 |
| **Vídeos** `resultados/anim_E*.mp4` (`GUARDAR_VIDEO = true`) | Si giras la cámara durante la primera reproducción, el giro queda grabado |
| **Modelos 3D animados** `resultados/anim_E*.glb` + `anim_E*.html` (`EXPORTAR_GLB = true`) | Doble clic en el `.html` abre la escena en el navegador (cámara libre, pausa y velocidad). El `.glb` (glTF 2.0) se abre también en Blender o en [gltf-viewer.donmccurdy.com](https://gltf-viewer.donmccurdy.com) |

El exportador `.glb` está escrito en MATLAB puro y no necesita toolboxes. Los archivos que genera pasan el validador oficial de Khronos sin errores.

---

## Limitaciones

- **Seguridad del cuerpo del brazo.** Con la tarea en SE(3) (6 GDL) solo queda 1 GDL redundante, así que la repulsión del brazo es limitada. Un obstáculo alto entre la base y la pinza podría llegar a tocar el antebrazo.
- **Obstáculos "flotantes".** La modulación protege la punta de la pinza. Si un obstáculo no llega a la mesa, el DS podría pasar por debajo y el vástago vertical de la herramienta lo atravesaría. Por eso los obstáculos del robot se apoyan en la mesa.
- **Obstáculos solapados.** Los pesos $\omega_k$ suponen regiones de seguridad disjuntas. Si se solapan, la modulación se debilita entre ellos y conviene fusionarlos en uno solo.
- **Concavidades y puntos de silla.** $\Gamma = \min_i \Gamma_i$ funciona mientras la trayectoria no entre en la concavidad. Para concavidades profundas habría que usar la referencia *star-shaped* de Huber et al. (2019). Si $f(x)$ apunta exactamente al centro del obstáculo aparece un punto de silla (conjunto de medida nula).
- **Perturbaciones fuertes.** La modulación actúa sobre la velocidad *deseada* y no es una restricción dura: un empujón fuerte puede meter la pinza dentro del margen.
- **Modelo del robot.** La cinemática es la D-H del LWR 4+, pero la dinámica es aproximada (no son parámetros identificados). Los límites de velocidad y par son los que se suelen citar para el LWR 4+ y conviene contrastarlos con la hoja técnica oficial de KUKA.

---

## Uso de IA generativa y código de terceros

**IA generativa.** Este proyecto se desarrolló con la ayuda de **Claude (Anthropic)**, que se usó para:
- generar y depurar el código MATLAB (modulación 3D, control cinemático y pasivo, visor 3D, exportador glTF);
- plantear y revisar las formulaciones matemáticas;
- redactar la documentación.

<!-- Completa este apartado con cómo lo habéis usado en el grupo (enunciado, apartado 1). -->

**Código de terceros** (incluido en [`third_party/`](third_party/README.md) sin modificar):
- [ds-opt](https://github.com/nbfigueroa/ds-opt) y [phys-gmm](https://github.com/nbfigueroa/phys-gmm), de N. Figueroa (LASA-EPFL);
- YALMIP (J. Löfberg), PENLAB y SeDuMi;
- Robotics Toolbox for MATLAB 9.10 (P. Corke).

Proceden del tutorial [epfl-lasa/icra19-lfd-tutorial-exercises](https://github.com/epfl-lasa/icra19-lfd-tutorial-exercises), usado en las sesiones de laboratorio. Los datasets 3D son de `ds-opt`.

---

## Referencias

1. S. M. Khansari-Zadeh y A. Billard, "Learning stable nonlinear dynamical systems with Gaussian mixture models", *IEEE Transactions on Robotics*, 27(5), 943–957, 2011.
2. S. M. Khansari-Zadeh y A. Billard, "A dynamical system approach to realtime obstacle avoidance", *Autonomous Robots*, 32(4), 433–454, 2012.
3. N. Figueroa y A. Billard, "A Physically-Consistent Bayesian Non-Parametric Mixture Model for Dynamical System Learning", *CoRL*, 2018.
4. L. Huber, A. Billard y N. Figueroa, "Avoidance of Convex and Concave Obstacles with Convergence ensured through Contraction", *IEEE RA-L*, 4(2), 1462–1469, 2019.
5. K. Kronander y A. Billard, "Passive Interaction Control with Dynamical Systems", *IEEE RA-L*, 1(1), 106–113, 2016.
6. P. Corke, *Robotics Toolbox for MATLAB*, v9.10.
7. J. Löfberg, "YALMIP: A toolbox for modeling and optimization in MATLAB", *Proc. CACSD*, 2004.

---

## Autores

- Raphael García Zapata
<!-- Añade aquí al resto del grupo -->

Asignatura *Arquitecturas de Control de Robots*, Grado en Ingeniería Robótica, Universidad Carlos III de Madrid. Profesores: Adrián Prados Carrasco y Luis Moreno Lorente.

## Licencia

[GPL-3.0](LICENSE), por compatibilidad con las dependencias incluidas (ds-opt, phys-gmm y PENLAB son GPL-3.0). Cada componente de `third_party/` conserva su propia licencia.
