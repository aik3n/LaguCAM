# LaguCAM — contexto vigente para continuar el desarrollo

Este documento describe las decisiones vigentes del proyecto. Verificar el HEAD y los archivos reales al reanudar; la inspección estática no acredita la ejecución de Windows.

## 1. Qué queremos construir

LaguCAM es una aplicación **CAM libre (licencia MIT)** para preparar mecanizados CNC. El primer producto útil es un flujo de **fresado de 3 ejes sobre modelos STL grandes**, empezando por el **acabado paralelo**, con herramientas de biblioteca, trayectorias, G-code y una vista orientativa del resultado. El caso fundador incluye relieves/topografía en madera, pero LaguCAM **no debe limitarse a madera ni topografía**.

Se priorizan **simplicidad de uso, rendimiento, robustez, mantenimiento y portabilidad**. Otras estrategias, formatos como STEP y 4/5 ejes son posibilidades futuras, **no objetivos actuales**. No hay gestión de fijaciones en la primera etapa.

## 2. Flujo funcional y arquitectura

```text
STL externo -> proyecto (.lagucam) -> bruto / origen de trabajo
             -> biblioteca de fresas -> operaciones CAM activas
             -> estrategias / trayectorias neutrales
             -> planificador (orden y enlaces entre operaciones)
             -> postprocesador -> G-code NC definitivo
             -> interprete NC -> verificacion parcial + simulacion orientativa
             -> exportacion NC
```

La aplicación usa **Rust 2024**, `egui/eframe`, `glow/OpenGL` y configuración portable. El paquete Cargo se llama `cam-libre-visor`, aunque la aplicación se denomina LaguCAM.

| Subsistema | Fuente principal | Responsabilidad |
| --- | --- | --- |
| STL y visor | `stl.rs`, `preview.rs`, `render.rs`, `navigation.rs` | Cargar y navegar mallas grandes sin convertir la aproximación gráfica en geometría CAM |
| Proyecto y coordenadas | `project/*`, `project/persistence.rs` | Bruto, origen, operaciones, transformación STL no destructiva, persistencia `.lagucam` |
| Herramientas | `tools/*`, `tools_ui.rs` | Biblioteca global UUID y huella geométrica; selección por operación |
| Geometría CAM | `cam_geometry/*` | ContactSolver sobre geometría original y consultas espaciales |
| Estrategia | `test_parallel.rs`, `toolpath*.rs` | Acabado paralelo y trayectorias neutrales |
| Planificación y NC | `cam_plan.rs`, `nc_post.rs`, `cam_combined_nc.rs`, `nc_export_ui.rs` | Enlaces entre operaciones, NC individual/conjunto, post y exportación |
| Interpretación y verificación | `nc_interpreter.rs`, `nc_verify.rs` | Reconstrucción del NC final y comprobaciones parciales |
| Simulación | `sparse_material.rs`, `sparse_runtime.rs`, `material_ui.rs`, `nc_playback_ui.rs`, `sparse_scene_gpu.rs` | Heightfield de material restante, cálculo final o reproducción, visualización por bloques |
| Configuración de máquina | `machine_ui.rs`, `post_ui.rs`, `portable.rs` | Datos de máquina y post independientes del proyecto |

## 3. Decisiones de producto que deben respetarse

- **Una operación / varias operaciones:** pueden calcularse individualmente o en conjunto según la selección. La **activación** de una operación determina su participación en el cálculo/NC y es independiente de la **visibilidad** de su trayectoria.
- **Operación CAM:** cada estrategia define su primer XY y su propia Z de seguridad; las aproximaciones, retiradas y enlaces internos son su responsabilidad.
- **Entre operaciones:** el planificador produce transiciones neutrales y solicita herramientas; no se modifican trayectorias de corte para resolver enlaces. El post no inventa enlaces geométricos.
- **NC individual y conjunto:** deben compartir motor interno sin imponer al individual restricciones del conjunto. Mantener las dos interfaces públicas, sus reglas de Start/End, despejes, T/M6 y la precedencia de errores.
- **Exportación NC:** bloquear errores reales, no exigir casillas para aceptar riesgos; regenerar antes de guardar. El operador es responsable de máquina, origen, herramientas y fijaciones.
- **Persistencia:** proyecto `.lagucam` con referencia externa al STL; no copiar gigabytes de malla en el proyecto ni crear backups automáticos de proyectos.
- **Bibliotecas:** fresa global con UUID y SHA-256 de geometría; configuración portable y separada de máquina y postprocesador. En desarrollo, config/ en la raíz del proyecto, fuera de target y excluida de Git; en distribución, junto al ejecutable.
- **Ayuda contextual:** un icono Lucide con tooltip abre una modal independiente, sin expandir el editor.
- **Resumen CAM:** una modal muestra las estadísticas del cálculo aceptado (motor, trabajadores, parámetros, contactos y tiempos), con detalles técnicos desplegables y copia completa al portapapeles. Para un lote muestra los informes nuevos al terminar, sin interrumpir las operaciones. El último resumen se puede abrir desde Vista; es transitorio y no se guarda en el proyecto. Se conserva el diagnóstico de consola.
- **Seguridad:** una trayectoria o un G-code que pasa pruebas estructurales **no demuestra** ausencia de colisiones ni autoriza mecanizado real.

Los límites exactos entre estrategia, planificador, post, intérprete, simulador, verificador, UI y operador están en [`RESPONSABILIDADES_CAM_NC.md`](RESPONSABILIDADES_CAM_NC.md).

## 4. Simulación: decisión vigente

**Un único motor principal: Heightfield 2,5D disperso con interpolación entre alturas vecinas y renderizado por bloques.** Se descarta el prototipo Tri-Dexel como motor activo.

La UI compacta del commit inspeccionado tiene dos modos:

- **Resultado final (principal):** aplica toda la trayectoria interpretada y presenta el material restante de una vez, sin historial de rebobinado.
- **Reproducción progresiva:** usa el mismo Heightfield, con trabajador asíncrono, herramienta visual, controles de reproducción/pausa/reinicio y velocidad.

La eliminación se calcula a partir del **NC interpretado**, no del dibujo de la trayectoria. El material se representa mediante una altura por punto XY, con tiles de 128 × 128 muestras; la GPU actualiza regiones modificadas. La resolución XY es configurable (valor por defecto observado: **0,05 mm**); **no implica una garantía metrológica de 0,05 mm** ni escalabilidad ilimitada. El visor tiene límites de rejilla/memoria que deben medirse con piezas reales.

**Limitaciones aceptadas:** vista orientativa de fresado vertical 3 ejes; no representa socavados, superficies con múltiples cotas Z por XY, colisiones, soportes, portaherramientas ni efectos reales de máquina. El cálculo de material en la implementación actual admite geometrías **plana y esférica**; la geometría CAM usa los seis perfiles. No confundir ambos alcances.

No crear otro motor volumétrico por inercia. **Validar y mejorar la solución existente primero.**

## 5. Qué hay y qué falta comprobar

**Observado en el código del commit:** visor STL, transformación no destructiva, bruto, origen, operaciones y biblioteca, acabado paralelo experimental, planificación/NC individual y conjunto, post configurable, intérprete NC, verificación parcial y las dos modalidades de simulación Heightfield.

**No acreditado por esta revisión:** compilación y pruebas completas de este SHA en Windows, calidad visual final con casos reales grandes, rendimiento CPU/GPU y RAM a distintas resoluciones, ausencia de regresiones en la GUI, colisiones físicas reales, compatibilidad completa con FluidNC o seguridad de máquina. La validación de un subsistema no certifica el resto.

Se ha observado anteriormente que `cargo test --locked --all-targets` puede fallar en ejemplos auxiliares de diagnóstico por imports `crate::nc_interpreter` propios de los ejemplos. Comprobar si sigue ocurriendo antes de atribuir un fallo al motor CAM; **no omitir silenciosamente los errores**.

## 6. Próxima prioridad de trabajo

**Prioridad principal: completar y optimizar el núcleo geométrico CAM.** El acabado paralelo debe admitir separaciones entre pasadas de 0,1 mm o inferiores en modelos grandes. El paso transversal y el longitudinal son independientes entre sí y de la resolución geométrica y de simulación.

Decisión vigente de arquitectura:

- Dos motores seleccionables únicamente en las opciones generales: BVH (geometría continua del STL) y Z-grid (geometría discretizada). La resolución geométrica de Z-grid también es una preferencia general, independiente de la estrategia.
- Una biblioteca matemática continua para los seis perfiles: plana, esférica, toroidal, V-bit, cónica plana y cónica esférica; sobrematerial radial y axial del mismo valor y referencia en la punta nominal. Para un perfil f(r), el perfil efectivo es f(max(0,r-a))-a con alcance R+a. Es conservador respecto a un offset uniforme ideal; un plano a 45° recibe una separación normal de a·sqrt(2). Z-grid discretiza esta definición y BVH la utiliza directamente.
- BVH usa el solucionador continuo genérico para las seis herramientas. La tolerancia objetivo de contacto es 0,000001 mm, no una tolerancia de máquina ni trayectoria. Validar geometría, rendimiento y comportamiento real antes de retirar las referencias nominales de comparación.
- BVH descarta nodos y primitivas mediante cotas superiores de contacto dependientes del perfil y de la distancia XY mínima. Comparar contra contacto exhaustivo dentro de la tolerancia antes de acreditar rendimiento.
- Z-grid utiliza una jerarquía de máximos de celdas (bloques base de 4×4 y niveles de 2×2 hijos). Cada cota resta del máximo de la región el mínimo del kernel de fase almacenado; el índice de filas verifica la monotonía de las muestras antes de usarla para descartar. Las hojas conservan la reducción exacta de las celdas originales. Los kernels pequeños o sin monotonía comprobada utilizan el mismo cálculo mediante recorrido lineal. La memoria de la jerarquía y las filas forma parte del presupuesto CAM. Validar equivalencia con el recorrido exhaustivo, medir el rendimiento y reutilizar las estructuras con invalidación correcta. No reducir artificialmente el diámetro de corte.

- Ambos motores reparten consultas por franjas de pasadas, con 1 a 8 trabajadores y ensamblado en orden original. Z-grid comparte la rejilla, su jerarquía y las fases de herramienta en solo lectura; la rasterización de la rejilla reparte lotes acotados de triángulos entre 1 y 8 trabajadores que actualizan máximos atómicos sobre una única rejilla. El escaneo de límites y la construcción de jerarquía siguen siendo monohilo. El presupuesto de trabajo existente cubre los lotes y las pilas de rasterización, que no coinciden temporalmente con los buffers de contactos. El diagnóstico `LAGUCAM_CAM_THREADS` permite fijar el número de trabajadores de ambos motores.

Los objetivos de desarrollo no son capacidades acreditadas. Preservar determinismo, cancelación, portabilidad y separación de responsabilidades CAM/NC; comparar resultados antes y después de cada optimización.

Validaciones pendientes del simulador:

1. **Comprobar en Windows** las dos vistas Heightfield con el mismo NC: que el resultado final sea consistente con el final de la reproducción.
2. Medir en STL reales grandes **tiempo de cálculo, memoria y FPS**, separados por CPU del cálculo de material y GPU/visor. Anotar tamaño de bruto, paso XY, herramienta y número de movimientos.
3. Corregir primero defectos reproducibles (saltos de cursor, actualizaciones de tiles, comportamiento al cancelar o cambiar operación), preservando los contratos y sin rediseñar por defecto la tecnología.
4. Mantener independientes la simulación orientativa y la validación técnica del NC. No presentar el resultado visual como comprobación de seguridad.

**Regla de documentación:** actualizar este archivo solo cuando cambien el objetivo, una decisión vigente, las capacidades efectivamente comprobadas o la prioridad inmediata. No incluir cronologías, parches sucesivos, cifras de tests antiguas, listas de SHA anteriores ni registros de conversaciones.

## 7. Cómo trabajar desde otro ordenador o chat

La copia local es `$HOME\Desktop\LaguCAM` en PowerShell 7. Los parches descargados se guardan en `$HOME\Desktop`, fuera del repositorio; los comandos de ejecución usan esa ubicación por defecto. No usar rutas que incluyan un nombre de usuario concreto. El usuario ejecuta parches autocontenidos `.ps1` con `-CheckOnly` y gestiona Git, incluida la recuperación de versiones. No se generan carpetas de rescate.

**Primer paso del chat nuevo:** leer `README.md`, `AGENTS.md`, este `CONTEXTO.md` y `RESPONSABILIDADES_CAM_NC.md`; verificar el SHA actual y abrir los archivos de código afectados antes de afirmar qué está implementado o preparar un parche.
