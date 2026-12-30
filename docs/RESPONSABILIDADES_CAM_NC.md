# LaguCAM — contratos vigentes CAM / NC

Este documento especifica **responsabilidades**, no certifica su cumplimiento funcional ni la seguridad de una máquina. Flujo: **estrategia -> planificador -> postprocesador -> NC definitivo -> intérprete -> verificador y simulador**. La configuración de máquina aporta datos; la UI informa; el operador prepara la CNC.

## C0. Independencia y dirección de dependencias

**Requisito permanente:** independencia de las estrategias y del simulador NC. La reutilización de código está subordinada a estos límites. Este requisito describe la arquitectura que debe cumplirse; no acredita que el código actual ya cumpla todos los puntos.

```mermaid
flowchart TD
    I[Datos físicos y servicios comunes] --> A[Estrategia A]
    I --> B[Estrategia B]
    A --> T[Trayectoria neutral]
    B --> T
    T --> P[Planificador entre operaciones]
    P --> N[Postprocesador]
    N --> G[NC definitivo]
    G --> E[Exportación NC]
    G --> L[Intérprete NC]
    L --> S[Simulador NC]
    F[Bruto, herramientas y referencias físicas] --> S
```

Las flechas representan flujo de datos, no importaciones Rust. El adaptador de integración prepara entradas, registra la estrategia y publica resultados mediante la infraestructura CAM común. El núcleo de cálculo no conoce los adaptadores ni la aplicación que lo ejecuta.

| Dependencia del núcleo | Regla |
| --- | --- |
| Estrategia -> geometría, herramientas efectivas, montaje, bruto, matemáticas y contratos comunes | Permitida |
| Estrategia -> otra estrategia o sus tipos internos | Prohibida |
| Estrategia -> Project completo, UI, OpenGL, sesión CAM o persistencia | Prohibida; responsabilidad del adaptador |
| Estrategia -> postprocesador, intérprete, simulador NC o comunicación CNC | Prohibida |
| Simulador NC -> estrategia, parámetros o resultado neutral CAM | Prohibida |
| Simulador NC -> traza interpretada, herramienta, bruto, referencias físicas y núcleo de barrido | Permitida |

- Cada estrategia controla sus parámetros, muestreo, topología, pasadas, entradas, enlaces internos, contorneado, optimización, representación interna de material y validación específica. No se impone el algoritmo de una estrategia a otra.
- Compartir infraestructura, servicios geométricos, operaciones matemáticas y definiciones de invariantes físicos cuando tengan significado común. Un módulo común no debe contener políticas, excepciones ni ramas que dependan de una estrategia concreta. Un registro o despachador explícito de estrategias no constituye una dependencia entre sus núcleos.
- Duplicar lógica específica es aceptable si evita acoplamiento. No duplicar contratos de unidades, coordenadas, semántica de movimientos ni reglas de validación física común. Corregir una invariante común en su definición, no dispersar excepciones por estrategias.
- Las entradas de cálculo se resuelven antes de ejecutar el núcleo: geometría objetivo, bruto, herramienta efectiva, parámetros propios, restricciones de montaje aplicables y, cuando proceda, material CAM previo. Progreso, cancelación y presupuesto de recursos se suministran mediante contratos sin UI. No ocultar entradas físicas bajo estado global mutable.
- La salida contiene trayectoria neutral, estado de cálculo e informe. La publicación y elegibilidad para simulación/exportación pertenecen a los contratos comunes; no se deducen de campos de diagnóstico específicos de un algoritmo. Un resultado experimental o incompleto no adquiere permiso de exportación por poder simularse.
- Una vista diagnóstica parcial explícita (`SimulationPreview`) conserva exclusivamente movimientos estructuralmente válidos ya aceptados, con retirada final al despeje. No representa una operación completa: no es elegible para exportación ni como material CAM previo, y la simulación acumulada no puede incluir operaciones activas posteriores a ese prefijo. Los candidatos rechazados permanecen fuera de la trayectoria neutral. Cancelación y demás errores no se convierten en vistas parciales válidas.
- La procedencia incluye las entradas efectivamente utilizadas y sus identidades. Una modificación de geometría, herramienta o restricciones que afecte al resultado invalida sus derivados; visibilidad o cambios de otra estrategia independiente no deben provocar invalidaciones por sí solos. Las cachés de geometría objetivo no se invalidan por cambios de montaje que no alteren esa geometría.

### Criterios de aceptación arquitectónicos

- Ejecutar y probar el núcleo de cada estrategia sin UI, post ni simulador. Ninguna estrategia importa módulos de otra; añadir, sustituir o retirar una no exige modificar los núcleos restantes (sí pueden cambiar registro, editor común, persistencia o adaptadores necesarios).
- Cambiar una estrategia no altera las trayectorias de otra independiente con entradas idénticas. Si existe una dependencia de material entre operaciones, esta se declara en C6a y se valida por procedencia, nunca por dependencia de implementación.
- Cambiar el postprocesador o la resolución de simulación no modifica las trayectorias CAM. Para el mismo NC, estado inicial, herramientas, bruto, coordenadas y resolución, la simulación no depende de la estrategia de origen.
- Verificar continuidad, avances, límites de recursos, invalidación y cancelación conforme al contrato aplicable. Preservar pruebas de regresión de las estrategias existentes. Los datos parciales o cancelados no se publican como resultados vigentes válidos.
- Antes de integrar una estrategia, auditar los contratos de entrada/salida y la representación de movimientos. No rebajar controles ni forzar a las demás estrategias a adaptarse a las decisiones internas del nuevo algoritmo. Separar auditoría, corrección de contratos e integración en tareas verificables.

## C1. Estrategia CAM

- Produce trayectoria **neutral** con corte, aproximación, retirada y enlaces internos entre pasadas.
- Empieza y termina a la **Z de seguridad global del proyecto**, en coordenadas modelo. La entrada es su primer XY; no obliga a desplazarse primero al origen o a un aparcamiento. El despeje se mide sobre el máximo Z superior del STL y bruto. La aproximación sigue siendo propia de cada operación. El acabado paralelo enlaza sus tramos internos a la altura de aproximación y solo retira a la Z global al terminar. Si los contactos o la aproximación exceden el despeje, no se eleva automáticamente: se rechaza la planificación.
- Cada movimiento controlado admite un avance específico opcional en mm/min; None usa el avance general de la operación. G0 exige None. El avance específico no sustituye los parámetros de corte globales ni acredita seguridad.
- No emite G-code, G53, M6, homing ni transiciones entre operaciones. No conoce la posición física inicial de la CNC.

## C2. Planificador de operaciones

- Recibe operaciones **activas y ordenadas**, trayectorias válidas, fresas y condiciones de mecanizado.
- Produce enlaces neutrales entre operaciones y solicitudes de herramienta **T**, incluso repetidas, cuando correspondan. Una operación individual es un caso del mismo motor interno de planificación.
- Para enlazar operaciones usa desplazamientos **G0** y la Z de seguridad global. El planificador conserva las etapas geométricas y la cota de entrada, incluso si el desplazamiento es nulo. Cada operación emite Z antes de XY después de preparar su herramienta, también en NC individual. El enlace se asigna a la operación de destino. No asume espacio libre si no ha sido verificado.
- Conserva el avance específico opcional de cada movimiento al transformar coordenadas y enlazar operaciones. Los enlaces rápidos no tienen avance específico.
- No transforma los cortes ni inventa condiciones de despeje. La salida individual y la conjunta mantienen sus contratos específicos.

## C3. Postprocesador

- Traduce el plan neutral a **G-code definitivo** del controlador configurado (cabecera, modos, F/S, T/M6, G53 y final cuando procedan).
- Resuelve el avance efectivo de cada G1: específico si existe, general si no. Convierte a las unidades NC, rechaza avances inválidos o redondeados a cero, emite F al cambiar la palabra modal y restablece el avance general tras una excepción. Reinicia el estado modal de avance por operación; G0 no emite F.
- La precisión XYZ/F/S es exclusivamente de salida NC, no de cálculo CAM ni de resolución de material. El editor ofrece únicamente decimales XYZ 1–4; F y S se emiten como enteros en la aplicación. Los perfiles anteriores se normalizan en memoria para F/S sin reescribir el archivo; el cambio de XYZ se guarda explícitamente. El emisor no modifica la trayectoria neutral: si los extremos XYZ formateados coinciden, omite el desplazamiento, conserva F modal y las anotaciones de parada nominal, y cuenta solo desplazamientos reales del NC, también en enlaces de lote. Rechaza una operación sin ningún desplazamiento representable, movimientos CAM realmente nulos y avances no válidos. La simulación interpreta el texto NC definitivo, no una copia con más decimales. No se convierte una parada exacta solicitada en una orden no soportada por el controlador.
- **No calcula trayectorias ni enlaces**. Emitir M6 no significa ejecutar ni verificar un cambio físico de herramienta. No se admiten bloques NC libres por operación. Se conservan los bloques Start/End del perfil global y las restricciones actuales del NC individual/conjunto.
- Mantiene reglas diferenciadas para NC individual y conjunto, aunque compartan el motor interno de emisión. La macro M6 debe restablecer el sistema de trabajo y modos del perfil; la interpretación nominal supone que devuelve la punta a la misma posición y no reconstruye sus movimientos internos.

## C4. Configuración de máquina

- Describe recorridos, límites, capacidades, posiciones de retirada y procedimientos configurados; proporciona datos a planificación/post.
- Los datos descriptivos no son límites comprobados físicamente. Una configuración FluidNC/GRBL no demuestra comportamiento seguro de la CNC.
- Máquina y post son configuraciones portables independientes de `.lagucam` en el flujo actual.

## C5. Intérprete NC

- Analiza el **texto NC definitivo** y reconstruye movimientos y estados; comunica instrucciones no soportadas e inconsistencias.
- No modifica G-code ni decide cómo mecanizar; no presupone que un comando desconocido es inocuo.

## C6. Simulador

- El motor es independiente de las estrategias y del origen del programa. La única autoridad sobre los movimientos es la traza obtenida al interpretar el NC definitivo, incluidos modos, avances y redondeos soportados. El adaptador de simulación aporta bruto, herramientas resueltas, correspondencias de herramienta/operación cuando procedan, referencias de coordenadas, estado inicial y resolución. Esos metadatos no autorizan sustituir movimientos del NC por una trayectoria CAM. El visor puede asociar resultados a operaciones sin introducir una dependencia del núcleo de simulación hacia sus algoritmos.
- No se utiliza la simulación NC para decidir pasadas, entradas, carga o enlaces CAM. El mapa de desviaciones puede consultar el STL objetivo como referencia diagnóstica, sin ajustar el material restante al objetivo. La independencia deja abierta la futura simulación de NC externo dentro del subconjunto soportado, pero no la declara implementada ni amplía ese subconjunto.
- Recibe los movimientos interpretados y calcula **material restante orientativo** con un Heightfield de 3 ejes verticales. En NC CAM interno la primera entrada usa una posición inicial teórica redondeada al NC: no se inventa el recorrido desde una posición física desconocida. Las entradas nulas no añaden desplazamientos al material; los enlaces reales de entrada se simulan con la fresa de destino, independientemente de M6.
- Ofrece **resultado final** y **reproducción progresiva**, usando el mismo motor, sin alterar G-code ni trayectoria. Calcular material solicita el resultado final sin abrir necesariamente el simulador. El panel Vista > Simulador sigue la selección y recupera resultados vigentes sin barrido al seleccionar; si falta material, ofrece calcularlo explícitamente. Play usa un estado temporal independiente y puede calcular estados intermedios. Cerrar el panel no cancela el cálculo de material en curso. Final restaura el último resultado vigente retenido sin repetir el barrido. Pausar, cerrar o retroceder no invalida ese resultado; los cambios de procedencia o resolución sí. La caché de otros prefijos sigue acotada y puede desalojar estados por memoria. La vía individual no acumulable no publica prefijos activos.
- El mapa de desviaciones es una opción de visualización del resultado final (individual acumulado o conjunto), no otro motor de simulación. Su referencia es el máximo Z puntual del STL transformado en las muestras XY reales del material, no la altura de contacto de la fresa ni el máximo conservador por celda CAM. La referencia conserva ausencia de cobertura y alturas fuera del bruto; no modifica el estado material. El comparador exige la misma rejilla física y opera sobre alturas relativas al fondo del bruto. La tolerancia incluye ambos límites; los porcentajes se calculan sobre muestras XY con objetivo, no sobre áreas 3D, y los extremos mantienen el signo. Una desviación negativa no demuestra que la operación haya causado el defecto. El fondo del bruto limita las profundidades representadas. La opción del resultado final compara un estado publicado e inmutable; comprueba la identidad de sesión y STL, clasifica en segundo plano y colorea la superficie con una textura de un byte por muestra. No se clasifica la reproducción progresiva ni el bruto provisional. Cambiar tolerancia o rango de saturación no vuelve a barrer material. Los códigos R8 representan dos degradados firmados, una banda verde y ausencia de objetivo; no cuantizan las estadísticas. La referencia objetivo se retiene como una única entrada en memoria entre resultados y se comprueba por identidad de STL, transformación, bruto y rejilla; no depende de la operación. Pendientes: validación visual, rendimiento e invalidación de caché.
- No representa socavados ni colisiones completas de herramienta, mango, portaherramientas, fijaciones o máquina. No es una herramienta de certificación CNC.

## C6a. Estado de material para planificación CAM (objetivo, no implementado íntegramente)

- Modelo objetivo y bruto inicial son referencias inmutables. El estado Heightfield restante es mutable, con procedencia, resolución y herramienta nominal identificables; nunca se ajusta al objetivo para ocultar eliminación excesiva.
- El contrato `MaterialRequirement` distingue estrategias independientes del material previo y dependientes del prefijo activo anterior. El acabado paralelo es independiente de otras operaciones, no del bruto inicial ni del modelo objetivo. Su vigencia no depende del orden, activación o visibilidad de otras operaciones.
- Las estrategias dependientes recibirán estados de material de operaciones anteriores activas y ordenadas, con el bruto inicial cuando no haya predecesores. La identidad debe incluir el prefijo ordenado de resultados neutrales vigentes, geometría/bruto, resolución de material y herramientas efectivas. Un resultado ausente, inválido o cancelado no puede sustituirse por el bruto provisional ni por la simulación NC. El adaptador exige la identidad de material previo y su cálculo completo antes de ejecutar una estrategia dependiente. `cam_material.rs` proporciona un cálculo aislado de alturas superiores por celda completa sobre el bruto original y una secuencia ordenada de movimientos CAM con herramienta nominal. La estimación baja una celda solo en poses de aproximación o corte que cubren su rectángulo completo y alcanzan la altura superior anterior con la longitud cortante; puede conservar material adicional. `cam_material_prefix.rs` captura los predecesores activos vigentes con identidad geométrica, herramienta y resolución; la huella ligera puede integrarse en la procedencia sin retener alturas ni movimientos. `CamResults` verifica las dependencias en orden y `CamSession` contrasta su vigencia al sincronizar y al publicar trabajos. La invalidación transitiva no afecta a operaciones independientes ni a cambios exclusivos de visibilidad o tecnología NC sin efecto geométrico. El desbaste Z consume el prefijo en el hilo CAM cancelable, con celdas de hasta 0,25 mm por eje (independientes de la simulación), y recorta los intervalos de corte por la unión de las celdas con material al nivel Z, manteniendo el modelo protegido y los enlaces existentes. El techo inicial procede de la cota superior estimada; en Z-grid cada capa actualiza las alturas nominales de los centros barridos y conserva por separado las cotas superiores de celda completa para traslados. Con contornos habilitados, Z-grid agrupa candidatos por solapamiento sobre muestras con material. En cada región se comparan paralelas, contornos y su combinación por cobertura nominal y recorrido estimado. Con contornos activos en Z-grid, el eje elegido es preferente. Antes de generar pasadas se agrupan celdas de material pendiente por cuatro vecinos y se estiman los tramos necesarios por eje. Se propone el perpendicular si reduce en más de un 15 % la suma ponderada de inicios y la diferencia supera un diámetro. Los grupos transversales deben conservar la cobertura muestreada fuera del contorno y superar el filtro de coste local. La comparación con el eje preferido usa accesos pendientes, residual y tiempo de los movimientos XYZ a sus avances, ejecutados sobre copias independientes del material. No incluye aceleraciones ni tiempos del control CNC. Sin contornos se conserva el eje elegido. El planificador valida los accesos y vuelve a probar las filas completas si hay pendientes. Solo el barrido confirmado modifica el material. La carga geométrica se estima por área nueva dividida por diámetro y longitud. El planificador anticipa ranurado en una ventana de un diámetro, puede dividir filas y retomar el resto. Al reevaluar los movimientos XY a Z final se descarta un candidato si la media ponderada alcanza el 95 % en dos diámetros consecutivos (muestras limitadas al 100 %, continuidad entre bloques hasta otra entrada). No estima fuerzas ni la carga del descenso. En Z-grid se pueden reordenar cadenas completas de huellas independientes. Los traslados intermedios requieren comprobar material y modelo a su cota y mantienen el despeje global de reserva. Los centros altos sin retirar limitan las pasadas, entradas, enlaces y contornos del nivel siguiente. La proyección de material previo se recorta al espesor de trabajo de cada nivel sin rebajar el mapa persistente. Si la protección Z-grid cubre toda la planta del bruto, se omite la planificación de esa capa y las inferiores. Esta estimación no certifica profundidad axial real ni accesibilidad 3D. Sin material por encima del fondo se rechaza el resultado sin corte. Los techos de operación inferiores a la cara superior original todavía no se admiten. El acabado paralelo sigue independiente. Pendientes: validación funcional, rendimiento, cobertura y caché del estado de material; no se habilita exportación del desbaste. El planificador conserva el orden y enlaces; no modifica cortes para resolver estados de material.
- Compartir un núcleo matemático de barrido entre adaptador CAM y adaptador de simulación NC cuando la semántica física coincida y se preserve el aislamiento. No obliga a una estrategia a usar la representación, la resolución ni el estado de la simulación NC para su planificación interna. La estimación CAM usa trayectorias neutrales planificadas; la simulación del NC definitivo usa exclusivamente movimientos interpretados y herramientas resueltas. No sustituir una por otra ni presentar sus diferencias como certificación de seguridad.
- El sobrematerial y Offset Z pertenecen al cálculo de trayectoria; no inflar la herramienta real usada para retirar material. Una altura restante inferior al objetivo es sobremecanizado, no un valor que deba corregirse artificialmente. El mapa firmado de desviación vertical es diagnóstico 2,5D; material adicional durante desbaste puede ser intencional.
- Los cambios de entradas invalidan estados derivados según dependencias explícitas; cancelación o error no publican material parcial como resultado válido. Acotar memoria y conservar determinismo. La simulación no acredita colisiones físicas ni accesibilidad 3D completa.

## C7. Verificador NC

- Evalúa exclusivamente comprobaciones **implementadas**, devuelve errores, advertencias e información referenciados a movimientos u operaciones cuando sea posible.
- No reescribe silenciosamente el NC ni garantiza ausencia de colisiones o seguridad física sin comprobaciones suficientes.

## C8. Interfaz UI/UX

- Presenta incidencias **en contexto**, con severidad clara y sin duplicaciones innecesarias.
- Un **error real** bloquea solo la acción afectada; las advertencias informan sin requerir aceptación genérica de riesgos.
- No exige casillas de reconocimiento para generar/exportar NC; las casillas **funcionales** (activar/ocultar operación) sí son válidas.
- La **visibilidad** de una operación es independiente de su **activación** y de la inclusión en NC. Los enlaces neutrales se muestran en verde mediante el mismo planificador, con control global y visibilidad heredada de la operación de destino. Una activa oculta conserva sus extremos en la cadena; una activa pendiente la interrumpe, aunque esté oculta. El dibujo no representa desplazamientos iniciales desconocidos, movimientos nulos ni redondeo del NC definitivo.

## C9. Operador

- Es responsable del homing, origen de trabajo real, posición inicial física, herramienta montada, fijaciones, límites y preparación del controlador.
- LaguCAM no sustituye dichas comprobaciones ni convierte el G-code generado en físicamente seguro.

## Control de límites arquitectónicos

- `tests/architecture_boundaries.rs` controla referencias textuales a dependencias prohibidas en los núcleos actuales y módulos NC/material. Es una alarma conservadora sobre convenciones de código Rust, no un analizador semántico completo ni una prueba de ausencia de ciclos transitivos. Los módulos de núcleo paralelo se compilan también en las pruebas aisladas de biblioteca.
- Al añadir una estrategia, registrar sus archivos de núcleo en la prueba de límites y revisar los servicios comunes y adaptadores que consume. La lista explícita de archivos no obliga a reproducir la estructura interna del acabado paralelo.
- `tests/nc_material_authority.rs` verifica redondeo del NC definitivo, enlaces de lote y equivalencia del material con una interpretación independiente de la procedencia CAM. No implica soporte general de importación de NC externo en la UI.

## Invariantes transversales

- **CAM neutral != NC final != simulación != verificación de seguridad**. No intercambiar las responsabilidades.
- El STL original y la geometría CAM de precisión no se sustituyen por la malla de visualización.
- Las validaciones y pruebas deben asociarse a una versión y escenario concretos; una inspección estática no equivale a ejecución.
- Los cambios de contratos requieren aprobación explícita del usuario, inspección de los módulos afectados y pruebas de regresión.

Contexto de producto y prioridad actual: [`CONTEXTO.md`](CONTEXTO.md).
