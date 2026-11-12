# Third-party dependencies

This folder contains, **unmodified**, the `exercise1_learning` package from the *Robot Control Architectures* lab (UC3M). That package comes from the public LASA (EPFL) tutorial [epfl-lasa/icra19-lfd-tutorial-exercises](https://github.com/epfl-lasa/icra19-lfd-tutorial-exercises).

It is included so that the repository works as is, with no extra downloads. `setup_paths.m` adds it to the MATLAB path.

| Component | Path | Author / origin | Licence |
|---|---|---|---|
| ds-opt (LPV-DS, SEDS, 3D datasets) | `exercise1_learning/ds-opt` | N. Figueroa, LASA-EPFL | GPL-3.0 |
| phys-gmm (PC-GMM) | `exercise1_learning/phys-gmm` | N. Figueroa, LASA-EPFL | GPL-3.0 |
| YALMIP | `exercise1_learning/ds-opt/thirdparty/yalmip` | J. Löfberg | own licence (free use, citation required) |
| PENLAB 1.04 | `exercise1_learning/ds-opt/thirdparty/yalmip/PENLABv104` | J. Fiala, M. Kočvara, M. Stingl | GPL-3.0 |
| SeDuMi 1.3 | `exercise1_learning/ds-opt/thirdparty/yalmip/SeDuMi_1_3` | J. F. Sturm et al. | GPL-2.0 |
| lightspeed | `exercise1_learning/phys-gmm/thirdparty/lightspeed` | T. Minka (Microsoft Research) | MSR-SSLA (non-commercial) |
| Robotics Toolbox for MATLAB 9.10 | `exercise1_learning/simple-robot-tools/robot-9.10` | P. Corke | LGPL-3.0 |
| Simple robot tools and lab GUIs | `exercise1_learning/` | LASA-EPFL / UC3M | GPL-3.0 |

Each component keeps its own licence file inside its folder.
