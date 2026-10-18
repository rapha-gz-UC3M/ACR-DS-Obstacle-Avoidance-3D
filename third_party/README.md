# Dependencias de terceros

Esta carpeta contiene, **sin modificar**, el paquete `exercise1_learning` de la práctica de laboratorio de *Arquitecturas de Control de Robots* (UC3M). Ese paquete procede del tutorial público del LASA (EPFL), [epfl-lasa/icra19-lfd-tutorial-exercises](https://github.com/epfl-lasa/icra19-lfd-tutorial-exercises).

Se incluye para que el repositorio funcione tal cual, sin descargas adicionales. `setup_paths.m` la añade al path de MATLAB.

| Componente | Ruta | Autor / origen | Licencia |
|---|---|---|---|
| ds-opt (LPV-DS, SEDS, datasets 3D) | `exercise1_learning/ds-opt` | N. Figueroa, LASA-EPFL | GPL-3.0 |
| phys-gmm (PC-GMM) | `exercise1_learning/phys-gmm` | N. Figueroa, LASA-EPFL | GPL-3.0 |
| YALMIP | `exercise1_learning/ds-opt/thirdparty/yalmip` | J. Löfberg | licencia propia (uso libre, cita obligatoria) |
| PENLAB 1.04 | `exercise1_learning/ds-opt/thirdparty/yalmip/PENLABv104` | J. Fiala, M. Kočvara, M. Stingl | GPL-3.0 |
| SeDuMi 1.3 | `exercise1_learning/ds-opt/thirdparty/yalmip/SeDuMi_1_3` | J. F. Sturm et al. | GPL-2.0 |
| lightspeed | `exercise1_learning/phys-gmm/thirdparty/lightspeed` | T. Minka (Microsoft Research) | MSR-SSLA (no comercial) |
| Robotics Toolbox for MATLAB 9.10 | `exercise1_learning/simple-robot-tools/robot-9.10` | P. Corke | LGPL-3.0 |
| Herramientas del robot simple y GUIs de la práctica | `exercise1_learning/` | LASA-EPFL / UC3M | GPL-3.0 |

Cada componente conserva su propio fichero de licencia dentro de su carpeta.
