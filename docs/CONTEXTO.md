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
- **Operación CAM:** cada estrategia define su primer XY y su aproximación; la Z de seguridad es global del proyecto (despeje positivo sobre el mayor Z superior del STL y bruto). Los extremos de cada operación se sitúan en esa cota. El acabado paralelo usa la Z de aproximación para las travesías internas y solo asciende a la Z global al terminar. Las demás estrategias decidirán sus propios movimientos internos. Si los contactos y la aproximación no caben debajo de ella, rechazar la trayectoria, no elevar la cota silenciosamente. Modificar el despeje invalida las trayectorias y el material derivado, no el índice geométrico objetivo.
- **Entre operaciones:** el planificador produce transiciones neutrales y solicita herramientas; no se modifican trayectorias de corte para resolver enlaces. El post no inventa enlaces geométricos. Cada operación establece explícitamente Z antes de XY, después de la preparación de herramienta; los enlaces de entrada pertenecen a la operación de destino. La simulación nominal parte del primer XY a la Z de entrada redondeada según el post, sin inventar un desplazamiento desde una posición física desconocida. El visor CAM muestra los enlaces neutrales en verde, con Vista > Mostrar enlaces (activo por defecto, independiente de la visibilidad de operaciones); una operación activa pendiente interrumpe la cadena. No representa desplazamientos iniciales desconocidos ni movimientos nulos. No se admite código NC libre por operación; se conservan Start/End del perfil global con sus restricciones actuales. No iniciar nuevas estrategias todavía.
- **NC individual y conjunto:** deben compartir motor interno sin imponer al individual restricciones del conjunto. Mantener las dos interfaces públicas, sus reglas de Start/End, despejes, T/M6 y la precedencia de errores.
- **Exportación NC:** bloquear errores reales, no exigir casillas para aceptar riesgos; regenerar antes de guardar. El operador es responsable de máquina, origen, herramientas y fijaciones.
- **Persistencia:** proyecto `.lagucam` con referencia externa al STL; no copiar gigabytes de malla en el proyecto ni crear backups automáticos de proyectos. El formato v3 guarda un único despeje; al leer v2 se adopta el mayor despeje anterior (incluidos los valores por defecto cuando no se guardaban) y no se modifica el archivo hasta guardarlo explícitamente. Revisar la cota antes de mecanizar.
- **Bibliotecas:** fresa global con UUID y SHA-256 de geometría; configuración portable y separada de máquina y postprocesador. En desarrollo, config/ en la raíz del proyecto, fuera de target y excluida de Git; en distribución, junto al ejecutable.
- **Ayuda contextual:** un icono Lucide con tooltip abre una modal independiente, sin expandir el editor.
- **Resumen CAM:** una modal muestra las estadísticas del cálculo aceptado (motor, trabajadores, parámetros, contactos y tiempos), con detalles técnicos desplegables y copia completa al portapapeles. Para un lote muestra los informes nuevos al terminar, sin interrumpir las operaciones. El último resumen se puede abrir desde Vista; es transitorio y no se guarda en el proyecto. Se conserva el diagnóstico de consola.
- **Seguridad:** una trayectoria o un G-code que pasa pruebas estructurales **no demuestra** ausencia de colisiones ni autoriza mecanizado real.

Los límites exactos entre estrategia, planificador, post, intérprete, simulador, verificador, UI y operador están en [`RESPONSABILIDADES_CAM_NC.md`](RESPONSABILIDADES_CAM_NC.md).

## 4. Simulación: decisión vigente

**Un único motor principal: Heightfield 2,5D disperso con interpolación entre alturas vecinas y renderizado por bloques.** Se descarta el prototipo Tri-Dexel como motor activo.

La UI compacta del commit inspeccionado tiene dos modos:

- **Resultado final (principal):** aplica toda la trayectoria interpretada y presenta el material restante de una vez, sin historial de rebobinado.
- **Reproducción progresiva:** usa el mismo Heightfield, con trabajador asíncrono, herramienta visual, controles de reproducción/pausa/reinicio y velocidad. Valida una sola vez los movimientos NC inmutables y publica lotes adaptativos (objetivo inicial de 25 ms); la herramienta visual sigue el cursor confirmado. La velocidad nominal depende de la capacidad de cálculo.

La eliminación se calcula a partir del **NC interpretado**, no del dibujo de la trayectoria. El material se representa mediante una altura por punto XY, con tiles de 128 × 128 muestras; la GPU actualiza regiones modificadas. La resolución XY es configurable (valor por defecto observado: **0,05 mm**); **no implica una garantía metrológica de 0,05 mm** ni escalabilidad ilimitada. El visor tiene límites de rejilla/memoria que deben medirse con piezas reales.

**Limitaciones aceptadas:** vista orientativa de fresado vertical 3 ejes; no representa socavados, superficies con múltiples cotas Z por XY, colisiones, soportes, portaherramientas ni efectos reales de máquina. El cálculo de material admite los seis perfiles nominales compartidos: plana, esférica, toroidal, V-bit, cónica plana y cónica esférica. El NC CAM generado admite varias herramientas y conserva el material acumulado entre operaciones; los tramos se resuelven por procedencia CAM, sin depender de M6.

El resultado final selecciona automáticamente el barrido secuencial para programas menores de 64 movimientos, o el índice por tiles con BVH para programas mayores. Para perfiles genéricos, activa el híbrido cuando hay al menos 64 movimientos compatibles que representan al menos la mitad del NC; las pasadas locales requieren continuidad exacta, dirección X/Y constante y un mínimo de ocho segmentos. Los movimientos incompatibles y casos numéricos dudosos conservan el respaldo general. Estos umbrales son heurísticos de rentabilidad, no garantías geométricas. Se seleccionan de uno a ocho trabajadores según disponibilidad y presupuesto. Los límites reconocidos de recursos del índice permiten respaldo secuencial automático, no los errores geométricos ni la cancelación.

No se calcula dos veces durante el uso normal. Se conservan las vías de referencia y diagnóstico para regresiones: `LAGUCAM_HEIGHTFIELD_TILED=0` fuerza secuencial, `LAGUCAM_HEIGHTFIELD_MONOTONE=0` fuerza la vía general dentro del cálculo por tiles, `verify` como valor de esta última variable activa comparación híbrido/referencia para perfiles admitidos, y `LAGUCAM_HEIGHTFIELD_THREADS` permite reproducir pruebas. No exponer estos controles en la interfaz habitual. Para comprobar selección automática, retirar las variables experimentales de la sesión.

La batería geométrica de 39 pruebas fue comunicada como superada. El caso real de referencia (5.116.556 movimientos, resolución 0,05 mm) obtuvo 11,595674 s con ocho trabajadores y hash `c5e29530c7653495`, coincidente con el benchmark previo. No se ha acreditado la ejecución de las 40 pruebas tras integrar el selector ni la equivalencia universal. La reproducción progresiva mejoró su cadencia de publicación; no se ha medido directamente el FPS gráfico ni garantizado la velocidad 20×.

No crear otro motor volumétrico. Priorizar funcionalidad y corregir regresiones reproducibles antes de nuevas optimizaciones.

## 5. Qué hay y qué falta comprobar

**Observado en el código del commit:** visor STL, transformación no destructiva, bruto, origen, operaciones y biblioteca, acabado paralelo experimental, planificación/NC individual y conjunto, post configurable, intérprete NC, verificación parcial y las dos modalidades de simulación Heightfield.

**No acreditado por esta revisión:** compilación y pruebas completas de este SHA en Windows, calidad visual final con casos reales grandes, rendimiento CPU/GPU y RAM a distintas resoluciones, ausencia de regresiones en la GUI, colisiones físicas reales, compatibilidad completa con FluidNC o seguridad de máquina. La validación de un subsistema no certifica el resto.

Se ha observado anteriormente que `cargo test --locked --all-targets` puede fallar en ejemplos auxiliares de diagnóstico por imports `crate::nc_interpreter` propios de los ejemplos. Comprobar si sigue ocurriendo antes de atribuir un fallo al motor CAM; **no omitir silenciosamente los errores**.

## 6. Estado del núcleo geométrico y siguiente etapa

### 6.1 Núcleo geométrico CAM: base funcional consolidada

- Dos motores seleccionables en opciones generales: BVH continuo sobre STL y Z-grid discretizado. El paso geométrico Z-grid, el paso transversal, el paso longitudinal y la resolución de simulación son independientes.
- Seis perfiles de corte compartidos: plana, esférica, toroidal, V-bit, cónica plana y cónica esférica. El sobrematerial radial y axial de valor a conserva el perfil efectivo `h(max(0,r-a))-a`, con radio R+a. No es un offset euclídeo uniforme. El Offset Z es independiente, firmado y se suma a la altura de contacto antes de planificar enlaces; no modifica perfil, radio ni origen CNC. Los valores negativos pueden provocar sobremecanizado. Los proyectos anteriores se leen con offset cero. No se reutiliza todavía la trayectoria completa al cambiar únicamente Offset Z.
- BVH usa contacto continuo y poda por cotas superiores; tolerancia objetivo de optimización 1e-6 mm, no garantía metrológica ni de máquina. El solver de arcos desplazados dispone de una vía numérica acotada y respaldo genérico. Z-grid usa jerarquía de máximos, bloques base 4x4 y niveles de 2x2 hijos, kernels de fase con reducción exacta en hojas y recorrido lineal cuando corresponde. No reducir artificialmente el diámetro de corte.
- Ambos motores reparten consultas por franjas entre 1 y 8 trabajadores, ensambladas en orden original. Z-grid rasteriza lotes acotados de triángulos en paralelo con máximos atómicos; el escaneo y la jerarquía son monohilo. BVH comparte el árbol entre trabajadores y conserva cachés de lectura independientes. `LAGUCAM_CAM_THREADS` permite reproducir las pruebas.
- Una única caché persistente de geometría objetivo por panel, BVH o Z-grid. Identidad: ruta del STL, tamaño, número de triángulos, fecha, firma muestreada, transformación, límites y motor/resolución. No es un hash completo. En Windows se mantiene la protección de escritura del STL mientras se retiene el índice. Cambios de herramienta, sobrematerial, Offset Z, origen, bruto o paso de mecanizado no requieren reconstruir la geometría objetivo. Invalidar al cambiar modelo, transformación, resolución, motor, configuración de memoria o cerrar proyecto; los resultados CAM tienen su propia procedencia. No publicar resultados cancelados ni devolver cachés obsoletas. El presupuesto automático puede ser conservador al incluir memoria ya retenida.
- Ventana de progreso única y no modal: tiempo transcurrido, porcentaje y ETA suavizado por progreso de contactos, sin imputar construcción inicial del índice. Sin opciones adicionales.
- Visor independiente del CAM: framebuffer MSAA y reutilización del resultado gráfico cuando no cambia la escena; LOD durante interacción para mallas grandes. No modificar la geometría de cálculo a partir de la visualización.

**Validación funcional comunicada por el usuario:** reutilización Z-grid al cambiar paso/sobrematerial y reconstrucción al cambiar resolución; reutilización BVH al cambiar sobrematerial; mejora de rendimiento de arcos desplazados; Offset Z positivo y negativo con comprobación visual, rendimiento sin penalización apreciable y ETA operativo. Las mediciones A/B de Z-grid mantienen contadores de contacto; los contadores BVH con solver optimizado difieren ligeramente. No acreditan igualdad de alturas, ausencia de colisiones ni todos los casos de invalidación. Pendientes: equivalencia numérica con referencia, cónica esférica en casos reales, invalidación cruzada entre motores/modelos, persistencia comprobada al reabrir, presupuesto y regresiones. No perseguir microoptimizaciones antes de completar las estrategias; corregir errores geométricos o regresiones reproducibles.

### 6.2 Material restante: base actual y objetivos posteriores

No iniciar un tercer motor. Revisar `sparse_material.rs`, `material_sim.rs`, `sparse_runtime.rs`, `material_ui.rs`, los adaptadores de herramientas y la integración NC. El motor disperso actual usa tiles 128x128 con alturas f32 relativas al fondo del bruto, bloques compartidos mediante Arc y copia al escribir, y estado final o reproducción. El núcleo disperso admite seis perfiles nominales y selección automática del cálculo final. `MaterialProgram` separa los intervalos de herramienta de los límites de operación. La caché COW guarda estados completos después de cada operación, incluidos los enlaces de entrada y excluidos los de salida. La simulación individual activa parte del material acumulado anterior; el cálculo final conjunto y la reproducción individual pueden publicar estados completos. La envolvente de barrido actual aplica reducciones de altura incluso en rápidos o con husillo parado: es una aproximación geométrica, no una certificación de colisión ni de corte físico. El límite inferior actual es el fondo del bruto; no confundirlo con la superficie objetivo.

La simulación individual/acumulada usa NC definitivo generado internamente, sin exigir exportación. Mostrar en verde el bruto de entrada de la operación seleccionada si existe un resultado anterior válido; si no existe, mostrar el bruto original en amarillo como provisional. Calcular bajo demanda, no al seleccionar; respetar orden y activación, no visibilidad. Conservar la reproducción progresiva existente; aplazar nuevas optimizaciones salvo regresiones reproducibles. Resolución visual configurable e independiente de la precisión del futuro material CAM; resolución adaptativa automática y caché persistente aplazadas. No introducir el gestor de dependencias CAM hasta necesitarlo para las estrategias correspondientes.

Diseño objetivo:

1. **Separar datos y responsabilidades.** Modelo objetivo inmutable (STL/índice geométrico); bruto inicial inmutable (dimensiones y posición); material restante mutable (Heightfield). Cada operación consume un estado inicial y produce un estado final. Un único núcleo de barrido reutilizable por CAM y simulación, con adaptadores de entrada diferentes. La simulación del programa definitivo sigue tomando sus movimientos del NC interpretado, nunca de la previsualización CAM. El estado provisional de planificación CAM no sustituye al resultado NC.
2. **Contrato y pruebas del material.** Inspeccionar primero los barridos, presupuesto, coordenadas, interpolación y cancelación existentes. Introducir actualización incremental/transaccional y snapshots acotados por operación. Comparar resultado final y reproducción con el mismo NC y resolución. Preservar el mínimo geométrico de altura alcanzado por la herramienta real; jamás elevar el material al objetivo para ocultar sobremecanizado. El límite físico de fondo de bruto debe documentarse; si se necesita medir penetración por debajo de él, registrar esa penetración por separado. No crear material durante avance de una operación; solo restaurar estado por reinicio/retroceso explícito.
3. **Perfiles y múltiples herramientas.** Usar las seis geometrías nominales de corte compartidas, sin aplicar sobrematerial virtual ni Offset Z otra vez a la herramienta de simulación: ya están incorporados en la trayectoria. Validar barridos continuos y tolerancia para cada perfil, incluida cónica esférica, tangencias, movimientos verticales e inclinados. Resolver herramienta efectiva por operación y por eventos NC; no interpretar T/M6 como verificación del cambio físico. Mantener advertencias de movimientos problemáticos y límites de longitud de corte; no simular portaherramientas como si fueran filos.
4. **Dependencias entre operaciones.** Respetar orden y activación; visibilidad no participa. Definir explícitamente cuáles consumen material previo y cuáles son independientes. Invalidar estados derivados y operaciones dependientes al modificar geometría, bruto, resolución de material, herramienta efectiva, estrategia, trayectoria u orden/activación de una operación anterior. Cambiar origen de visualización no altera contactos en coordenadas modelo. Publicar solo estados completos, con procedencia verificable. Evitar copias completas por movimiento; medir memoria, reutilizar tiles y acotar snapshots. No persistir grandes rejillas en `.lagucam` por defecto.
5. **Desbaste por niveles Z.** Diseñar estrategia neutral a partir del objetivo protegido y material restante; profundidad por pasada, zona XY, paso, herramienta, aproximación y retirada. No cortar el objetivo protegido. Probar cavidades y pendientes representables, bruto parcial y múltiples niveles. Los enlaces son responsabilidad de estrategia/planificador, no del post. La colisión completa no está resuelta.
6. **Mecanizado residual.** Detectar dónde queda material que otra herramienta puede retirar; usar alcance del perfil nominal y objetivo protegido, no solo una resta vertical de mapas como decisión de accesibilidad. Generar zonas/pasadas recortadas, conservar enlaces seguros según límites conocidos, comparar contra acabado completo. Validar que el material previsto y el simulado se correspondan dentro de la resolución aplicable.
7. **Mapa de desviaciones.** En coordenadas modelo, comparar alturas compatibles `deltaZ = Z_restante - Z_objetivo`. El módulo `target_heightfield.rs` obtiene el máximo Z puntual del STL original transformado, en las mismas muestras XY (pasos efectivos por eje) del Heightfield disperso. Guarda f32 relativo al fondo del bruto, sin limitar la altura objetivo al bruto; ausencia de cobertura tiene un estado distinto de cero. Lee triángulos en flujo, con presupuesto y cancelación, sin usar la envolvente conservadora por celdas del Z-grid CAM. El módulo `deviation.rs` compara las alturas relativas de ambas rejillas sin modificar material ni reservar una tercera rejilla. Requiere identidad física de rejilla y tolerancia finita no negativa; calcula extremos firmados y porcentajes de muestras XY con objetivo (no áreas 3D), excluyendo ausencia de cobertura. Una diferencia negativa puede existir ya en el bruto inicial y el fondo del bruto limita la profundidad simulada. La procedencia STL y el estado final deben verificarse al integrar el análisis. Pendiente: rendimiento real, caché e interfaz del resultado final. Positivo = material adicional; negativo = sobremecanizado; banda de tolerancia explícita. Distinguir ausencia de objetivo/no cobertura del valor cero. En desbaste, material extra puede ser intencional; comparar opcionalmente con el objetivo protegido planificado, sin confundir sobrematerial radial/axial con una constante Z. No ocultar valores negativos por clamp al modelo. Mapa y estadísticas son 2,5D, no distancias normales 3D ni certificación de seguridad. Mostrar en la UI de forma sencilla, con leyenda y unidades.
8. **Optimización y validación integral.** Medir tiempo/RAM del material y coste de barridos en modelos grandes, coherencia final/reproducción y cambios de herramienta. Optimizar después de establecer referencia correcta. Validar estrategia, enlaces, post, intérprete y simulación con NC real exportado; mantener independientes la verificación estructural y la seguridad física.

**Prioridad inmediata:** integrar visualización y caché del mapa de desviaciones como opción del resultado final de simulación y validar rendimiento real; después simplificar la interfaz de simulación y completar la validación integral. Mantener la separación entre trayectoria neutral, NC definitivo y simulación acumulada; no publicar material parcial ni inventar efectos NC desconocidos. No introducir desbaste ni mecanizado residual hasta consolidar estos contratos.

**Validación reproducible:** registrar versión, parámetros efectivos, modelo, resolución geométrica y de material, herramienta, trabajadores, consultas y tiempos. Para comparar solvers mantener parámetros iguales; comparar cotas y trayectorias además de contadores. Para relieves priorizar herramientas cónicas esféricas y pasos de acabado representativos. Registrar benchmarks en informes de prueba cuando sean necesarios, no acumular cronologías en este contexto.

**Regla de documentación:** actualizar este archivo al cambiar decisiones, capacidades comprobadas o prioridad inmediata; no registrar un historial de conversación. Git conserva la historia.

## 7. Cómo trabajar desde otro ordenador o chat

La copia local es `$HOME\Desktop\LaguCAM` en PowerShell 7. Los parches descargados se guardan en `$HOME\Desktop`, fuera del repositorio; los comandos de ejecución usan esa ubicación por defecto. No usar rutas que incluyan un nombre de usuario concreto. El usuario ejecuta parches autocontenidos `.ps1` con `-CheckOnly` y gestiona Git, incluida la recuperación de versiones. No se generan carpetas de rescate.

**Primer paso del chat nuevo:** leer `README.md`, `AGENTS.md`, este `CONTEXTO.md` y `RESPONSABILIDADES_CAM_NC.md`; verificar el SHA actual y abrir los archivos de código afectados antes de afirmar qué está implementado o preparar un parche.
