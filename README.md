# 3D Obstacle Avoidance and Control using Dynamical Systems

**Proyecto final de laboratorio · Arquitecturas de Control de Robots · Universidad Carlos III de Madrid (curso 2026-27)**

Control reactivo de un brazo de 7 GDL (KUKA LWR 4+) mediante **sistemas dinámicos autónomos** $\dot{x} = f(x)$ aprendidos de demostraciones, con **evitación de obstáculos 3D por modulación** del campo de velocidades: sin replanificar trayectorias y con convergencia global al atractor garantizada por Lyapunov.

El proyecto lleva a 3D y une los dos ejercicios de laboratorio de la asignatura:
- el **ejercicio 1** (*learning*): aprendizaje de un LPV-DS estable con PC-GMM;
- el **ejercicio 2** (*obstacle*): modulación del DS alrededor de obstáculos con la matriz basada en un punto de referencia (CEM) de Huber et al.

El ejercicio 2 estaba en Python y solo en 2D. Aquí se ha portado a MATLAB y extendido a 3D.

![MATLAB](https://img.shields.io/badge/MATLAB-R2016b%2B-orange) ![Licencia](https://img.shields.io/badge/licencia-GPL--3.0-blue)

<p align="center">
  <img src="docs/img/demo_E3.gif" width="49%" alt="E3: cápsula y pared en L cóncava"/>
  <img src="docs/img/demo_E2.gif" width="49%" alt="E2: obstáculo dinámico"/>
</p>
<p align="center"><i>Izquierda: el brazo rodea una cápsula inclinada y una pared en L cóncava (E3). Derecha: esquiva una caja que se mueve por la mesa y gira (E2).</i></p>

**Vídeo de demostración:** _(añade aquí el enlace de YouTube)_ · **Memoria:** _(añade aquí el enlace al PDF)_

---

**Memoria del trabajo:** [`docs/memoria/memoria.pdf`](docs/memoria/memoria.pdf) (en inglés; versión en español: [`memoria_es.pdf`](docs/memoria/memoria_es.pdf)) · **Vídeo de demostración:** [carpeta de Google Drive](https://drive.google.com/drive/folders/1UEdFEteQnF_4jjAYp-ksQAhOEcohuSER)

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
    C --> D["Modulación CEM<br/>M(x) = E D E⁻¹<br/>(ejercicio 2)"]
    O["Obstáculos 3D<br/>Γ(x), n(x), punto de referencia"] --> D
    K["Teclado (E2 interactivo)<br/>flechas → velocidad del obstáculo"] --> O
    D --> E["ẋ_mod suavizada y saturada<br/>‖M f‖ ≤ ‖f‖, ‖dv/dt‖ ≤ a_max, ‖ẋ‖ ≤ v_max"]
    E --> F["Cinemática inversa<br/>q̇ = J† [ẋ_mod ; ω] + N q̇₀"]
    R["DS de orientación<br/>SO(3)"] --> F
    G["Repulsión del<br/>cuerpo del brazo"] --> F
    F --> H["Brazo LWR 7 GDL<br/>(Robotics Toolbox)"]
```

1. **Aprende** un sistema dinámico no lineal globalmente estable (LPV-DS) a partir de demostraciones reales grabadas con un KUKA LWR (dataset *via-point* de `ds-opt`).
2. **Modela obstáculos 3D** (esferas, elipsoides, cajas redondeadas, cápsulas y formas cóncavas por composición) mediante su función de distancia $\Gamma(x)$.
3. **Modula** la velocidad del DS cerca de los obstáculos para rodearlos, también si se mueven o giran, como en el ejercicio 2:
   - matriz basada en un punto de referencia (CEM), que evita los mínimos locales de la matriz ortogonal original (OEM);
   - interpolación ponderada entre obstáculos de la magnitud y la dirección de la velocidad.
4. **Controla el brazo** usando el DS como generador de trayectorias del efector. Se usa cinemática inversa diferencial con límites articulares reales, control de la orientación en SE(3) y evitación con todo el cuerpo del brazo gracias a su redundancia.
5. **Suaviza la velocidad**: la pinza no acelera al bordear un obstáculo (el módulo de $M f$ no supera $\lVert f\rVert$) y la velocidad comandada tiene la aceleración limitada.
6. **Modo interactivo:** en E2 puedes mover el obstáculo dinámico con las **flechas del teclado** mientras el brazo lo esquiva en tiempo real.
7. **Extra:** controlador de impedancia pasivo con la dinámica completa del robot, capaz de absorber empujones externos.

---

## Instalación y ejecución

### Requisitos
- **MATLAB R2016b o posterior.**
- Toolboxes: **Statistics and Machine Learning** (`pdist`, para PC-GMM) y **Optimization** (`fmincon`, para la matriz P de la función de Lyapunov). Sin la Optimization Toolbox el código funciona igual, pero con P = I.
- No hace falta instalar nada más: YALMIP, PENLAB, SeDuMi, ds-opt, phys-gmm y la Robotics Toolbox 9.10 vienen en [`third_party/`](third_party/README.md).

### Ejecución
```bash
git clone https://github.com/rapha-gz-UC3M/ACR-DS-Obstacle-Avoidance-3D.git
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
| `E2_TECLADO` | `true` / `false` | Al final, E2 en tiempo real: el obstáculo móvil se controla con las flechas (ver [E2 interactivo](#e2-interactivo-mover-el-obstáculo-con-las-flechas)) |
| `V_MAX` | m/s | Saturación de la velocidad cartesiana del efector |
| `METODO_MOD` | `'CEM'` / `'OEM'` | Matriz de modulación: basada en el punto de referencia (ejercicio 2, por defecto) u ortogonal (Khansari-Zadeh & Billard, 2012) |

**Tiempo de cálculo:** los escenarios cinemáticos (E0–E3) tardan unos segundos cada uno. E4 integra la dinámica completa (`robot.accel`) y tarda de 1 a 3 minutos. Con `INTERACTIVO = true` el script espera a que pulses **Continuar** en cada visor. Con `E2_TECLADO = true`, al final queda abierta la ventana de E2 interactivo hasta que pulses **Q**.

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
│   │   ├── integrar_ds.m             integración Runge-Kutta 4 de un DS
│   │   ├── analizar_estabilidad.m    Lyapunov: prueba analítica y empírica
│   │   └── ds_orientacion.m          DS de orientación en SO(3)
│   ├── obstaculos/               Modelado de obstáculos y modulación
│   │   ├── crear_obstaculo.m         superelipsoide, cápsula, compuesto (cóncavo), punto de referencia
│   │   ├── gamma_obstaculo.m         Γ(x), normal n(x), dirección de referencia r(x) y distancia
│   │   ├── estado_obstaculo.m        pose c(t), R(t) y velocidades de obstáculos móviles/giratorios
│   │   ├── mov_oscilante.m           trayectoria x_obs(t) de vaivén
│   │   ├── ds_modulado.m             CEM/OEM, interpolación entre obstáculos, saturación (port del ejercicio 2)
│   │   └── puntos_alrededor.m        puntos iniciales arriba/abajo/lados
│   ├── robot/                    Modelo del brazo
│   │   ├── crear_robot_lwr.m         KUKA LWR 4+ (D-H, dinámica, límites reales)
│   │   ├── ik_dls.m                  cinemática inversa numérica (configuración inicial)
│   │   ├── error_orientacion.m       error eje-ángulo log(R_d Rᵀ)
│   │   ├── puntos_brazo.m            puntos de los eslabones
│   │   └── repulsion_brazo.m         repulsión del cuerpo del brazo
│   ├── control/                  Controladores y simulación
│   │   ├── simular_robot_cinematico.m  q̇ = J† [ẋ_mod; ω] + N q̇₀, límite de aceleración (E0–E3)
│   │   ├── controlador_pasivo_ds.m     impedancia pasiva basada en DS
│   │   └── simular_robot_ds.m          simulación dinámica (E4)
│   └── visualizacion/            Figuras, animación y exportación 3D
│       ├── figura_trayectorias.m     DS nominal vs modulado desde varios puntos
│       ├── figura_oem_cem.m          comparación OEM vs CEM (mínimos locales)
│       ├── graficas_escenario.m      figura resumen de cada escenario
│       ├── animar_simulacion.m       animación + visor 3D interactivo
│       ├── simulacion_interactiva.m  E2 en tiempo real con el obstáculo movido por teclado
│       ├── dibujar_obstaculo.m  dibujar_brazo.m  dibujar_brazo_solido.m  dibujar_gmm3D.m
│       ├── exportar_glb.m            exportador glTF 2.0 (.glb) + visor HTML
│       ├── mallas_obstaculo.m
│       └── guardar_figura.m          guarda las figuras en PNG
├── third_party/
│   ├── README.md                 Origen y licencias de las dependencias
│   └── exercise1_learning/       Paquete de la práctica (sin modificar)
├── docs/
│   ├── img/                      Figuras y GIF de este README (ejecución de referencia)
│   └── memoria/                  Memoria en PDF y su fuente LaTeX (memoria.tex + img/)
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
| **2.3** $M(x) = E D E^{-1}$, $D = \mathrm{diag}(\lambda_1,\lambda_2,\lambda_3)$, $\dot x_{mod} = M f(x)$ | `src/obstaculos/ds_modulado.m`, con $E$ ortogonal (OEM) o basada en el punto de referencia (CEM) | Fig. 5 |
| **2.4** Escena 3D con atractor, superficie y ≥ 5 trayectorias (encima, debajo, lados) | `src/visualizacion/figura_trayectorias.m` | Fig. 3: 8 trayectorias |
| **2.4** Control del brazo con $\dot q = J^\dagger(q)\,\dot x_{mod}$ | `src/control/simular_robot_cinematico.m` | Escenarios E0–E3 |

### Extras (hasta +3,0)

| Nivel | Extra | Implementación | Evidencia |
|---|---|---|---|
| L1 | Varios obstáculos: interpolación de magnitud y dirección ponderada por $\Gamma$ (ejercicio 2, extendida a 3D) | `ds_modulado.m` | Fig. 4, E1, E3, E4 |
| L1 | Obstáculo dinámico con trayectoria $x_{obs}(t)$ continua que además gira (velocidad lineal y angular) | `mov_oscilante.m`, `estado_obstaculo.m`, `ds_modulado.m` | E2 |
| L1 | Obstáculo dinámico **controlado con el teclado** en tiempo real | `simulacion_interactiva.m` | E2 interactivo |
| L2 | Saturación de velocidad conservando la dirección, con los **límites reales del LWR 4+** | `ds_modulado.m`, `simular_robot_cinematico.m`, `simular_robot_ds.m` | panel de velocidades de E0–E4 |
| L2 | **Suavizado de la velocidad**: sin acelerones al bordear ($\lVert M f\rVert \le \lVert f\rVert$) y aceleración cartesiana limitada | `ds_modulado.m`, `simular_robot_cinematico.m` | Fig. 6 |
| L2 | Geometrías no esféricas: paralelepípedo, **cápsula** y **cóncava** por composición de elipsoides, con punto de referencia común | `crear_obstaculo.m`, `gamma_obstaculo.m` | Fig. 4, E3 |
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

En coordenadas del obstáculo, $\tilde x = R(t)^\top (x - c(t))$:

| Tipo | $\Gamma(x)$ |
|---|---|
| Elipsoide / esfera ($p_i = 1$), paralelepípedo redondeado ($p_i = 2$–$4$) | $\Gamma = \sum_{i=1}^{3} \lvert \tilde x_i / a_i \rvert^{2 p_i}$ |
| Cápsula (segmento $[P_1, P_2]$ y radio $r$) | $\Gamma = \left( d(x, [P_1 P_2]) / r \right)^2$ |
| Compuesto, p. ej. cóncavo en L | $\Gamma = \min_i \Gamma_i(x)$ |

En todos los casos $\Gamma < 1$ significa dentro, $\Gamma = 1$ en la superficie y $\Gamma > 1$ fuera. A los semiejes se les suma un **margen de seguridad** (el radio de la pinza). Es la misma función que `compute_modulation_matrix()` del ejercicio 2, más la cápsula y la composición.

- **Normal:** $n(x) = \nabla \Gamma / \lVert \nabla \Gamma \rVert$.
- **Base ortonormal:** $[\,n,\ e_1,\ e_2\,]$, con $e_1 \perp n$ y $e_2 = n \times e_1$ (plano tangente).
- **Punto de referencia** $x_r$ dentro del obstáculo (por defecto, el centro) y **dirección de referencia** $r(x) = (x - x_r)/\lVert x - x_r \rVert$. El obstáculo debe ser *star-shaped* respecto a $x_r$: desde $x_r$ cada dirección corta la frontera una sola vez. En la L cóncava, $x_r$ se coloca en la zona común de sus dos partes.

### 3. Matriz de modulación

```math
\dot{x}_{mod} = M(x)\,\big(f(x) - \dot x_o\big) + \dot x_o, \qquad
M(x) = E(x)\,D(x)\,E(x)^{-1}
```

```math
D(x) = \mathrm{diag}\!\left(1 - \frac{1}{\Gamma^{1/\rho}},\ 1 + \frac{1}{\Gamma^{1/\rho}},\ 1 + \frac{1}{\Gamma^{1/\rho}}\right)
```

Hay dos formas de construir $E$, las de la sesión de laboratorio:

| Matriz | $E(x)$ | Comportamiento |
|---|---|---|
| **OEM** (*orthogonal eigenvector matrix*, Khansari-Zadeh & Billard 2012) | $[\,n,\ e_1,\ e_2\,]$, ortogonal | Funciona con esferas. Con obstáculos alargados aparecen **mínimos locales**: sobre una cara plana el flujo desliza hasta el punto donde $f \parallel n$ y se queda parado |
| **CEM** (*center-based eigenvector matrix*, Huber et al. 2019, ejercicio 2) — **por defecto** | $[\,r,\ e_1,\ e_2\,]$, no ortogonal pero de rango completo | Converge al atractor desde todas partes salvo un conjunto de medida nula, para cualquier obstáculo *star-shaped* |

- El autovalor de la dirección de referencia vale 0 en la frontera, así que no se puede atravesar. Los **tangenciales** (> 1) aceleran el rodeo; ver *Rapidez suave* más abajo.
- Lejos del obstáculo ($\Gamma \to \infty$), $M \to I$ y se recupera el DS aprendido.
- Sin "efecto cola": si la componente de $f$ sobre $r$ (en la base $E$) ya es positiva, es decir, el robot se aleja, esa dirección no se comprime.
- Si el robot llega a entrar en el margen ($\Gamma < 1$), se añade una velocidad repulsiva a lo largo de $r$, como en el ejercicio 2.

**Varios obstáculos (interpolación ponderada, ejercicio 2).** No se multiplican las matrices. Cada obstáculo $k$ modula $f$ por separado, $\dot x_k = M_k f$, y se combinan **la magnitud y la dirección por separado**:

```math
w_k = \frac{(\Gamma_k - 1)^{-2}}{\sum_j (\Gamma_j - 1)^{-2}}, \qquad
\lVert \dot x \rVert = \sum_k w_k \lVert \dot x_k \rVert, \qquad
\kappa = \sum_k w_k\, \kappa_k
```

Si algún $\Gamma_k \le 1$, ese obstáculo pesa 1. La dirección se interpola en el espacio tangente a la esfera unidad alrededor de $\hat f = f/\lVert f \rVert$ ("$\kappa$-space"):
- cada $\dot x_k$ se representa por $\kappa_k = \arccos(\hat{\dot x}_k^\top \hat f)\, \hat t_k$, con $\hat t_k$ su dirección proyectada en el plano perpendicular a $\hat f$;
- la dirección resultante es $\cos\lVert\kappa\rVert\,\hat f + \sin\lVert\kappa\rVert\, \kappa/\lVert\kappa\rVert$.

En el código del ejercicio 2 esta interpolación solo estaba implementada en 2D; aquí se ha extendido a 3D con una base del plano perpendicular a $\hat f$.

**Obstáculos móviles y que giran.** Se modula la velocidad relativa al obstáculo y luego se le suma de nuevo:

```math
\dot x_o = \sum_k w_k\, e^{-(\Gamma_k - 1)/\sigma_k}\, \big(\dot c_k + \omega_k \times (x - c_k)\big)
```

**Rapidez suave.** Con $\lambda_t = 1 + 1/\Gamma^{1/\rho}$ la componente tangencial se multiplica hasta por 2 en la frontera, y la pinza aceleraba justo al bordear el obstáculo. Por defecto (`limitar_rapidez`) se conserva la **dirección** de $M_k(f - \dot x_o)$ pero su módulo se limita a $\lVert f - \dot x_o \rVert$. Solo cambia la rapidez, no el camino, y la impenetrabilidad se mantiene porque la componente normal solo se reduce.

**Saturación.** Si $\lVert \dot x \rVert > v_{max}$, se escala $\dot x \leftarrow \dot x \, v_{max}/\lVert \dot x \rVert$, lo que conserva la dirección. Las trayectorias de las figuras se integran con Runge-Kutta de 4º orden, como `obs_avoidance_rk4()` del ejercicio 2.

### 4. Control del brazo (cinemático)

```math
\dot q = J^{\#}(q) \begin{bmatrix} \dot x_{mod} \\ \omega_{des} \end{bmatrix} + \big(I - J^{+} J\big)\,\dot q_0,
\qquad J^{\#} = J^\top (J J^\top + \lambda^2 I)^{-1}
```

- **Orientación (SE(3)):** $\omega_{des} = k_\omega\, \log(R^* R^\top)^\vee = k_\omega\,\theta\,k$. Con $V_o = \theta^2$ se obtiene $\dot\theta = -k_\omega \theta$, es decir, convergencia exponencial.
- **Espacio nulo** (7 − 6 = 1 GDL redundante): $\dot q_0 = -K_n (q - q_{rest}) + \sum_i J_i^\top F_i$. Aquí $F_i = k_{rep}(d_0 - d_i)\, n_i$ es la repulsión sobre puntos de los eslabones que están a menos de $d_0$ de un obstáculo.
- **Límite de aceleración:** la velocidad comandada sigue a la del DS con $\lVert \dot v_{cmd} \rVert \le a_{max}$ = 1,5 m/s² (y 3 rad/s² en el giro): $v_{cmd,k} = v_{cmd,k-1} + \mathrm{sat}(\dot x_{mod} - v_{cmd,k-1},\ a_{max}\,\Delta t)$. El robot arranca desde el reposo y los cambios bruscos del campo al entrar en la zona de influencia de un obstáculo se reparten en el tiempo.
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
| **E2** | cinemático | Caja que va y viene por la mesa (±12 cm, periodo de 5 s) y gira sobre su eje vertical (0,6 rad/s), cruzando la trayectoria cuando llega la pinza |
| **E3** | cinemático | Cápsula inclinada + pared en L cóncava (punto de referencia en la esquina interior) |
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

**Fig. 4** · Cápsula + obstáculo cóncavo en L (composición de elipsoides), combinando dos obstáculos con la interpolación ponderada
![](docs/img/04_capsula_y_concavo.png)

**Fig. 5** · OEM frente a CEM (diapositivas 20–22 de la sesión): elipsoide fino perpendicular al flujo, DS lineal $f = -(x - x^*)$ como en el ejercicio 2, y 25 puntos iniciales detrás del obstáculo. Con la matriz ortogonal, **5 de 25 trayectorias se quedan atascadas** en la cara plana (mínimos locales, en rojo). Con la matriz basada en el punto de referencia **llegan las 25**.
![](docs/img/05_oem_vs_cem.png)

### Brazo robótico

Holgura mínima = distancia a la superficie **real** del obstáculo (< 0 significa colisión). En el brazo se descuenta el radio de los eslabones (6 cm). Resultados con el DS aprendido (K = 7) y la modulación CEM.

| Escenario | Control | ¿Llega al atractor? | Duración | Holgura mín. pinza | Holgura mín. brazo |
|---|---|---|---|---|---|
| E0 · sin modulación | cinemático | sí | 10,5 s | **−3,6 / −6,7 cm (colisión)** | **−0,8 / −5,9 cm (colisión)** |
| E1 · cilindro + caja | cinemático | sí | 8,5 s | 6,3 / 10,8 cm | 10,2 / 10,9 cm |
| E2 · caja móvil y giratoria | cinemático | sí | 9,0 s | 4,6 cm | 4,6 cm |
| E3 · cápsula + pared en L | cinemático | sí | 8,8 s | 8,3 / 10,2 cm | 11,2 / 8,4 cm |
| E4 · pasivo + empujón de 25 N | pasivo (dinámica) | sí | 9,4 s | 6,3 / 11,0 cm | 10,3 / 10,8 cm |

- Error final de orientación < 0,4° en todos los escenarios.
- Ninguna articulación llegó a saturar su límite real de velocidad.
- En E4 el par máximo fue de 51,2 N·m, por debajo de los 176 N·m de los ejes 1–2.

| E0 · sin modulación (línea base) | E1 · varios obstáculos estáticos |
|---|---|
| ![](docs/img/E0_sin_modulacion.png) | ![](docs/img/E1_obstaculos_estaticos.png) |
| **E2 · obstáculo móvil y giratorio** | **E3 · cápsula + pared en L cóncava** |
| ![](docs/img/E2_obstaculo_dinamico.png) | ![](docs/img/E3_capsula_pared_L.png) |
| **E4 · control pasivo + empujón** | |
| ![](docs/img/E4_control_pasivo.png) | |

Cada figura muestra:
- la escena 3D con varias posturas del brazo;
- la holgura de la pinza y del brazo con cada obstáculo;
- la convergencia en posición, $V(x)$ y orientación;
- el seguimiento de la velocidad del DS;
- las velocidades articulares normalizadas por su límite real (o los pares, en E4).

### Suavizado de la velocidad

El límite $\lVert M f \rVert \le \lVert f \rVert$ en la modulación y el límite de aceleración del controlador quitan los acelerones al bordear los obstáculos. El camino apenas cambia; a cambio, cada escenario dura algo más de un segundo más y en E2 la holgura baja de 7,6 a 4,6 cm (sigue siendo positiva), porque la pinza sigue al DS con un pequeño retraso.

| Escenario | Velocidad máx. antes → después | Aceleración máx. antes → después (t > 0,3 s) |
|---|---|---|
| E1 | 0,39 → 0,28 m/s | 1,87 → 0,85 m/s² |
| E2 | 0,50 → 0,46 m/s | 5,22 → 1,50 m/s² |
| E3 | 0,33 → 0,30 m/s | 1,40 → 0,82 m/s² |

En E2 la velocidad máxima casi no baja porque a la del DS se suma la del obstáculo que se acerca: es la que hace falta para apartarse.

**Fig. 6** · Velocidad (arriba) y aceleración (abajo) de la pinza antes (naranja) y después (azul) del suavizado
![](docs/img/06_suavizado_velocidad.png)

### E2 interactivo: mover el obstáculo con las flechas

Con `E2_TECLADO = true`, al final de `main.m` se abre una ventana en tiempo real con el escenario E2. Haz clic en ella y mueve la caja con las **flechas** (relativas a la cámara: ↑ = hacia dentro de la pantalla). El brazo la esquiva sobre la marcha con el mismo controlador; la velocidad que le das a la caja entra en la modulación como $\dot c$.

| Tecla | Acción |
|---|---|
| ← ↑ → ↓ | Mover el obstáculo sobre la mesa (0,15 m/s, arranque y frenada suaves) |
| A / D, W / S | Girar la cámara (en R2019a+ también con el ratón) |
| Espacio o P | Pausa |
| R | Reiniciar el brazo en la postura inicial |
| Q o Esc | Salir; se guarda `resultados/fig_E2_interactivo.png` con holguras y velocidad |

En la prueba grabada se cortó el paso a la pinza tres veces y el brazo llegó al objetivo con una holgura mínima de 7,4 cm (pinza) y 5,6 cm (brazo).

<p align="center"><img src="docs/img/demo_E2_teclado.gif" width="60%" alt="E2 interactivo"/></p>

**Fig. 7** · Fotograma de la sesión y gráfica de holguras y velocidad
![](docs/img/07_E2_interactivo.png)

---

## Visualización: visor 3D, vídeos y modelos .glb

| Salida | Cómo verla |
|---|---|
| **E2 interactivo** (`E2_TECLADO = true`) | Haz clic en la figura y mueve el obstáculo con las flechas. A/D y W/S giran la cámara, Espacio pausa, R reinicia el brazo, Q sale |
| **Visor interactivo en MATLAB** (`INTERACTIVO = true`) | Arrastra con el ratón para girar la cámara (también durante la animación), usa la rueda para el zoom. Tiene Reproducir/Pausa en bucle, barra de tiempo, vistas predefinidas, órbita automática y velocidad de x0,25 a x2 |
| **Vídeos** `resultados/anim_E*.mp4` (`GUARDAR_VIDEO = true`) | Si giras la cámara durante la primera reproducción, el giro queda grabado |
| **Modelos 3D animados** `resultados/anim_E*.glb` + `anim_E*.html` (`EXPORTAR_GLB = true`) | Doble clic en el `.html` abre la escena en el navegador (cámara libre, pausa y velocidad). El `.glb` (glTF 2.0) se abre también en Blender o en [gltf-viewer.donmccurdy.com](https://gltf-viewer.donmccurdy.com) |

El exportador `.glb` está escrito en MATLAB puro y no necesita toolboxes. Los archivos que genera pasan el validador oficial de Khronos sin errores.

---

## Limitaciones

- **Seguridad del cuerpo del brazo.** Con la tarea en SE(3) (6 GDL) solo queda 1 GDL redundante, así que la repulsión del brazo es limitada. Un obstáculo alto entre la base y la pinza podría llegar a tocar el antebrazo.
- **Obstáculos "flotantes".** La modulación protege la punta de la pinza. Si un obstáculo no llega a la mesa, el DS podría pasar por debajo y el vástago vertical de la herramienta lo atravesaría. Por eso los obstáculos del robot se apoyan en la mesa.
- **Convergencia con un DS no lineal.** La CEM garantiza que no se entra en el obstáculo para cualquier DS, pero las garantías de convergencia de Huber et al. (2019) están demostradas para el DS lineal. Con el LPV-DS aprendido, una trayectoria podría quedarse parada junto a un obstáculo; en todas nuestras pruebas llegan al atractor. La guía del ejercicio 2 lo advierte y remite a la evitación por rotación de DS no lineales (Huber, Slotine y Billard), que sería la continuación natural.
- **Obstáculos que se cortan.** En el ejercicio 2, varios obstáculos que se intersecan comparten un punto de referencia dinámico (`obs_common_section.py`, `obs_dynamic_center_3d.py`). Aquí ese caso se resuelve con un único obstáculo compuesto ($\Gamma = \min_i \Gamma_i$) con punto de referencia fijo en la zona común. No se ha portado el cálculo automático del centro dinámico.
- **Concavidades profundas y puntos de silla.** La composición solo sirve si el resultado es *star-shaped* respecto a $x_r$; una U profunda no lo es. Además, si $f(x)$ apunta exactamente a $x_r$ hay una línea de silla (conjunto de medida nula).
- **Perturbaciones fuertes.** La modulación actúa sobre la velocidad *deseada* y no es una restricción dura: un empujón fuerte puede meter la pinza dentro del margen.
- **Modelo del robot.** La cinemática es la D-H del LWR 4+, pero la dinámica es aproximada (no son parámetros identificados). Los límites de velocidad y par son los que se suelen citar para el LWR 4+ y conviene contrastarlos con la hoja técnica oficial de KUKA.

---

## Uso de IA generativa y código de terceros

**IA generativa.** Este proyecto se ha desarrollado en colaboración con **Claude (Anthropic; modelos Claude Opus 5.5 y Claude Fable 5.2)**, que se usó para:
- generar y depurar el código MATLAB: port a 3D de la modulación del ejercicio 2 (OEM/CEM, interpolación, obstáculos móviles), control cinemático y pasivo, suavizado de velocidad, modo interactivo con teclado, visor 3D y exportador glTF;
- plantear y revisar la formulación matemática (Lyapunov, $\Gamma$, $M = E D E^{-1}$);
- ejecutar simulaciones de prueba (en Octave) y generar los GIF y las figuras 6 y 7 de `docs/img`; el resto de figuras son de la ejecución de `main.m` en MATLAB;
- redactar este README y la memoria.

Los autores definieron los objetivos y los requisitos, tomaron las decisiones de diseño, ejecutaron y revisaron los resultados en MATLAB y son responsables del contenido entregado.

**Código de terceros** (incluido en [`third_party/`](third_party/README.md) sin modificar):
- [ds-opt](https://github.com/nbfigueroa/ds-opt) y [phys-gmm](https://github.com/nbfigueroa/phys-gmm), de N. Figueroa (LASA-EPFL);
- YALMIP (J. Löfberg), PENLAB y SeDuMi;
- Robotics Toolbox for MATLAB 9.10 (P. Corke).

Proceden del tutorial [epfl-lasa/icra19-lfd-tutorial-exercises](https://github.com/epfl-lasa/icra19-lfd-tutorial-exercises), usado en las sesiones de laboratorio. Los datasets 3D son de `ds-opt`.

**Código en el que se basa la modulación** (no incluido, solo portado): el paquete `exercise2_obstacle` del segundo laboratorio, `dynamic_obstacle_avoidance`, de L. Huber ([hubernikus/dynamic_obstacle_avoidance_python](https://github.com/hubernikus/dynamic_obstacle_avoidance_python), GPL). `ds_modulado.m` reproduce en MATLAB y en 3D:
- `compute_modulation_matrix()` y `obs_avoidance_interpolation_moving()` (`linear_modulations.py`);
- `compute_weights()` (`modulation.py`);
- el tratamiento de la velocidad lineal y angular de los obstáculos de la clase `Obstacle`.

---

## Referencias

1. S. M. Khansari-Zadeh y A. Billard, "Learning stable nonlinear dynamical systems with Gaussian mixture models", *IEEE Transactions on Robotics*, 27(5), 943–957, 2011.
2. S. M. Khansari-Zadeh y A. Billard, "A dynamical system approach to realtime obstacle avoidance", *Autonomous Robots*, 32(4), 433–454, 2012.
3. N. Figueroa y A. Billard, "A Physically-Consistent Bayesian Non-Parametric Mixture Model for Dynamical System Learning", *CoRL*, 2018.
4. L. Huber, A. Billard y J.-J. E. Slotine, "Avoidance of Convex and Concave Obstacles with Convergence ensured through Contraction", *IEEE Robotics and Automation Letters*, 4(2), 1462–1469, 2019.
5. K. Kronander y A. Billard, "Passive Interaction Control with Dynamical Systems", *IEEE RA-L*, 1(1), 106–113, 2016.
6. P. Corke, *Robotics Toolbox for MATLAB*, v9.10.
7. J. Löfberg, "YALMIP: A toolbox for modeling and optimization in MATLAB", *Proc. CACSD*, 2004.
8. L. Huber, J.-J. E. Slotine y A. Billard, "Avoidance of Concave Obstacles Through Rotation of Nonlinear Dynamics", *IEEE Transactions on Robotics*.
9. A. Prados, "Lab Session: Obstacle Avoidance applied to Dynamical Systems" y "Guide to exercise 2 (exercise2_obstacle)", *Arquitecturas de Control de Robots*, UC3M, 2026.

---

## Autores

- Raphael García Zapata
- Ignacio González Meléndez
- Vasil Ivanov Stantchev Raev

Asignatura *Arquitecturas de Control de Robots*, Grado en Ingeniería Robótica, Universidad Carlos III de Madrid. Profesores: Adrián Prados Carrasco y Luis Moreno Lorente.

## Licencia

[GPL-3.0](LICENSE), por compatibilidad con las dependencias incluidas (ds-opt, phys-gmm y PENLAB son GPL-3.0). Cada componente de `third_party/` conserva su propia licencia.
