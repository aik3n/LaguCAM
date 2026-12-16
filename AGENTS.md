# LaguCAM — reglas para continuar el desarrollo

Estas reglas se aplican a cualquier chat nuevo. La autoridad sobre alcance, aceptación, ejecución en máquina y publicación del proyecto corresponde al usuario.

## Antes de proponer o aplicar cambios

1. Leer [`docs/CONTEXTO.md`](docs/CONTEXTO.md) y [`docs/RESPONSABILIDADES_CAM_NC.md`](docs/RESPONSABILIDADES_CAM_NC.md).
2. Revisar **los archivos reales** que se modificarán. El SHA publicado no garantiza que la copia local de otro ordenador sea idéntica.
3. Distinguir siempre **observado en código**, **validado mediante pruebas** y **pendiente**. No inventar pruebas, garantías, límites ni capacidades CNC.
4. Respetar los contratos existentes y evitar rediseños innecesarios. El usuario aprueba las decisiones de alcance.

## Entrega de modificaciones

- Por defecto, entregar **un parche autocontenido `.ps1` descargable**. El usuario lo ejecuta, valida y realiza sus operaciones Git.
- Guardar los parches descargados directamente en **`$HOME\Desktop`**, fuera de la carpeta LaguCAM. Los bloques de ejecución deben usar esa ubicación por defecto, sin depender del directorio actual.
- Resolver la ubicación del proyecto a partir de **`$HOME\Desktop\LaguCAM`**. No usar nombres de usuario fijos, rutas absolutas de un ordenador, ni depender del directorio de trabajo de la consola.
- El parche debe ofrecer **`-CheckOnly`** sin escritura, detectar diferencias y rechazar estados desconocidos. No crear carpetas de rescate ni incluir `-Restore`; la recuperación de versiones se gestiona mediante Git.
- No alterar STL, proyectos `.lagucam`, configuraciones personales ni otros archivos ajenos al cambio. No ejecutar comandos Git dentro del parche ni modificar la política de ejecución permanente.
- Los mensajes de commit describen los cambios funcionales o técnicos realizados, sin referencias a códigos o números de parches.
- Versionado de aplicación: `0.1.N`, con revisión N incremental. `Cargo.toml` es la fuente de verdad; mantener sincronizada únicamente la entrada del paquete `cam-libre-visor` en `Cargo.lock`. La ventana muestra `CARGO_PKG_VERSION` sin duplicar la versión en código.
- Cada parche que modifica código incrementa N respecto de la versión de origen, incluso durante la validación de una revisión anterior. Actualizar ambas entradas de Cargo para que cada revisión sea identificable en la barra de título de LaguCAM. El nombre del archivo será `LaguCAM_v0.1.N_Descripcion.ps1` con la versión de destino; el preflight comprueba versión de origen y firmas antes de escribir. Informar de origen y destino en la salida de `-CheckOnly` y de aplicación.
- Una revisión identifica inequívocamente un estado de código aplicado, aunque aún no esté consolidado. La consolidación exige validación, aceptación del usuario y publicación. Si un preflight falla sin escritura, puede corregirse el mismo destino; una corrección sobre código ya aplicado requiere otra revisión incremental. Recompilar o aplicar un cambio exclusivamente documental no incrementa N. No deducir N del historial de Git. El nombre del paquete, el formato `.lagucam` y las rutas de configuración son independientes de la versión de aplicación.
- Entregar un bloque de ejecución para **PowerShell 7**, encadenado con `&&`, usando `pwsh -NoProfile -ExecutionPolicy Bypass -File`.
- Compilar y probar lo que sea aplicable; un cambio solo documental no necesita ejecutar Cargo. Informar de errores reales y de lo que no se pudo validar.

## Principios técnicos

- Usar la fuente Lucide Static 0.577.0 integrada mediante `src/icons.rs` como sistema común de iconos; registrar la fuente al iniciar egui. Mantener la licencia y fijar los códigos de glifo a la versión de la fuente.

- La malla STL original y los cálculos CAM son independientes de la malla simplificada del visor.
- La estrategia produce trayectorias neutrales; el planificador crea los enlaces entre operaciones; el postprocesador genera G-code; el intérprete del **NC definitivo** alimenta verificación y simulación.
- **Independencia de estrategias por encima de la reutilización de código.** Cada núcleo de estrategia posee sus decisiones de mecanizado, parámetros, planificación, enlaces internos, entradas, representación interna de material y validación específica. No importa ni invoca otra estrategia, ni depende de UI, sesión CAM, persistencia, postprocesador, intérprete NC o simulador. Los adaptadores de integración quedan fuera del núcleo. Se permite duplicar código cuando preserve el aislamiento; no extraer abstracciones solo por similitud. Compartir servicios matemáticos, geometría, datos físicos y contratos comunes sin excepciones específicas de estrategia.
- **Simulación NC independiente de las estrategias.** El motor recibe exclusivamente los movimientos y estados interpretados del NC definitivo y las referencias físicas necesarias (bruto, herramientas, coordenadas, resolución y estado inicial); no consume trayectorias CAM ni estados internos de estrategia. El material de planificación CAM, cuando se necesite, se obtiene por un servicio independiente del simulador NC. Compartir un núcleo matemático de barrido es admisible si no acopla los consumidores ni obliga a compartir su estado. Consultar C0, C1, C6 y C6a de los contratos.
- Antes de integrar una nueva estrategia, revisar los límites de entrada/salida, dependencias cruzadas, procedencia e invalidación y pruebas de aislamiento. Los cambios necesarios en contratos comunes se aprueban y validan por separado; no anticipar refactorizaciones generales ni debilitar las validaciones para acomodar un algoritmo.
- La simulación Heightfield es **orientativa**: no verifica colisiones, fijaciones, portaherramientas ni seguridad de máquina.
- La interfaz comunica errores reales, advertencias e información sin confirmaciones de riesgo obligatorias para generar NC.
- **Editor de operaciones:** todos los parámetros específicos de cada estrategia se editan exclusivamente en la pestaña Estrategia, incluidas entradas, aproximación, enlaces internos y avances específicos. Las condiciones comunes F nominal y S permanecen en Condiciones; área, herramienta y datos generales mantienen sus controles comunes. El despeje global se configura en el nodo Operaciones. No duplicar controles ni mantener pestañas sin parámetros comunes. Los gizmos específicos siguen la pestaña Estrategia.
- Diseño minimalista: evitar textos redundantes, estados evidentes por los controles y datos técnicos de diagnóstico en la interfaz habitual. Mostrar incidencias relevantes en contexto y usar tooltips para aclarar iconos. La ayuda detallada de parámetros utiliza un icono Lucide de información y una ventana modal independiente; no expande el contenido del editor.
- Priorizar un CAM competitivo, robusto, multiplataforma y fácil de usar. Evaluar críticamente las propuestas según el producto final, justificar alternativas y evitar complejidad innecesaria.
- Retirar código, recursos y mecanismos sustituidos. Mantener una definición coherente de los contratos e invariantes comunes y evitar mecanismos obsoletos. La duplicación deliberada de lógica específica entre estrategias es admisible si preserva su independencia; no confundirla con mantener dos implementaciones activas de una misma responsabilidad dentro de una estrategia. Limpiar los artefactos generados por Cargo solo después de comprobar que la configuración personal está fuera de target. En desarrollo se guarda en config/ en la raíz del proyecto (excluida de Git); en distribución, junto al ejecutable.
- Centralizar las tareas explícitas cancelables en un componente de ventana compartido: importación STL modal, cálculo CAM no modal, progreso medido o indicador indeterminado y botón textual Cancelar. La barra inferior de altura estable informa del procesamiento interno general. El cálculo de material informa del progreso y errores en el panel del simulador si corresponde a la selección visible; de lo contrario, en la barra inferior. Cerrar el panel no cancela un cálculo explícito de material. Cancelar es una acción independiente y no se duplica la indicación.
- Documentar únicamente **el estado y el objetivo vigentes**, no el historial de iteraciones. Git conserva la historia.

## Ciclo de trabajo con IA y control de calidad

- Una tarea concreta por iteración. Acordar alcance y criterio de aceptación; no reabrir decisiones cerradas sin evidencia de defecto. Separar nuevas funcionalidades de correcciones y optimizaciones no relacionadas.
- Antes de editar, verificar commit y código real, y consultar contratos. No pedir de nuevo datos ya disponibles. Si la copia local contiene parches no publicados, confirmar sus archivos o consolidar la versión antes de editar los mismos módulos.
- Entregar en la misma respuesta un artefacto real y accesible, no un anuncio de trabajo futuro. Verificar existencia, contenido, nombre y ruta exacta antes de enlazar. Si falta capacidad de ejecución, declarar qué no se realizó; no repetir respuestas de planificación sin una entrega útil. Nunca afirmar que un parche o un test existe sin evidencia.
- Parches pequeños con preflight de todos los archivos antes de escribir, control de versión y anclajes inequívocos, `-CheckOnly` sin escritura. Mostrar comandos de aplicación y pruebas y el criterio concreto para aceptar el cambio. El usuario conserva control de Git y de la ejecución local.
- Validación: primero compilación/tests aplicables; después prueba funcional y comparación A/B con mismos parámetros cuando corresponda. Si falla, resolver la causa antes de añadir funcionalidades. No confundir validación estructural, visual, rendimiento, equivalencia numérica o seguridad de máquina.
- Al aceptar un cambio, consolidar mediante Git y actualizar documentación únicamente si cambian decisiones, capacidades o prioridades. Abrir chat nuevo al cambiar de etapa o si se pierde contexto; no depender de memoria conversacional para reconstruir el código. Usar README, AGENTS, CONTEXTO y contratos como fuente de relevo.

## Relevo a otro chat

Al empezar un chat nuevo, aportar el repositorio y, si procede, el SHA actual. La nueva sesión debe comenzar por `docs/CONTEXTO.md`, inspeccionar los archivos afectados y comprobar las diferencias respecto a la copia local antes de generar parches.
