# LaguCAM — Espacio de trabajo y obstáculos

**Estado:** propuesta de diseño acordada en concepto; implementación aplazada.  
**Fecha:** 2026-12-07.  
**Referencia de desarrollo:** v0.1.211 (`c48a769842a98355745f473ed060868ba9ca57cf`).  
**Ubicación propuesta:** `docs/ESPACIO_DE_TRABAJO_Y_OBSTACULOS.md`.

## 1. Objetivo

Introducir un espacio de trabajo configurable, independiente del bruto y del modelo STL, y permitir definir obstáculos mediante cajas rectangulares que representen de forma simplificada amarres, pinzas, mordazas, topes y otros elementos del montaje.

El objetivo es proporcionar restricciones geométricas comunes a todas las estrategias CAM y al planificador de movimientos, sin convertir LaguCAM en un CAD ni desarrollar un sistema de modelado de utillajes.

La funcionalidad se desarrollará en dos fases, **cuando la estrategia de desbaste esté suficientemente avanzada**. Este documento no autoriza cambios de código ni altera la prioridad de desarrollo vigente.

## 2. Conceptos y responsabilidades

| Concepto | Significado | Ámbito |
| --- | --- | --- |
| Modelo STL | Geometría objetivo que se pretende mecanizar. | Proyecto |
| Bruto | Volumen inicial de material disponible. | Proyecto |
| Área de mecanizado | Región que una operación pretende mecanizar. | Operación |
| Espacio de trabajo | Dominio geométrico permitido para los movimientos planificados. | Proyecto |
| Obstáculo | Volumen físico fijo que debe evitar la herramienta. | Proyecto |
| Recorridos físicos de máquina | Límites de los ejes respecto al sistema de coordenadas de máquina. | Configuración de máquina; concepto independiente |

El espacio de trabajo no se deduce permanentemente del bruto. Puede ser mayor, menor o estar desplazado respecto a él. El bruto no se recorta ni cambia de dimensiones al editar el espacio de trabajo. Los obstáculos tampoco forman parte del material mecanizable.

El espacio de trabajo es una restricción de planificación; no constituye por sí solo una certificación de seguridad de máquina.

## 3. Fase 1 — Definir el espacio de trabajo

### 3.1. Geometría

Una única caja rectangular alineada con los ejes del sistema físico de referencia del proyecto (AABB). No se necesitan rotaciones ni geometrías arbitrarias.

Datos mínimos:

- Posición de la esquina de coordenadas mínimas: X, Y, Z.
- Dimensiones positivas: longitud X, anchura Y, altura Z.
- Estado de habilitación de la restricción.
- Estado de visibilidad en el visor, independiente de su habilitación.

Representación interna propuesta: `min: [f64; 3]` y `max: [f64; 3]`, con coordenadas finitas y `max > min` por eje. La interfaz puede mostrar posición y dimensiones en las unidades de trabajo habituales; internamente se mantienen milímetros y `f64`.

Los límites Z deben permitir representar tanto el mecanizado como las aproximaciones, retiradas y enlaces elevados. No elevar automáticamente la Z de seguridad si ello infringe el espacio permitido.

### 3.2. Interfaz

Añadir el nodo **Área de trabajo** al árbol de proyecto, al mismo nivel que el bruto y el modelo.

- Crear o configurar el espacio de trabajo desde el árbol.
- Editar posición y dimensiones numéricamente.
- Mostrarlo como caja azul translúcida, preferiblemente con aristas visibles y sin ocultar el modelo ni el bruto.
- Permitir mostrar/ocultar su representación sin desactivar las restricciones CAM.
- Opcionalmente, ofrecer una inicialización a partir del bruto con márgenes configurables. Esta acción sería una copia puntual, no una dependencia permanente.

La creación y edición deben ser sencillas y coherentes con los controles actuales de LaguCAM. No se requiere un manipulador gráfico para la caja de trabajo en esta primera fase.

### 3.3. Integración CAM

El espacio de trabajo debe estar disponible mediante un contrato común, independiente de las estrategias.

- Las estrategias lo utilizan para limitar dominios, entradas, retiradas y movimientos internos.
- El planificador comprueba enlaces entre operaciones, incluidos movimientos rápidos.
- La validación comprueba segmentos completos; no basta con que sus extremos sean admisibles cuando existen obstáculos.
- Si una operación no puede generar una trayectoria válida, informar del motivo. No recortar movimientos arbitrariamente, omitir cortes sin diagnóstico ni publicar como válida una trayectoria que incumpla las restricciones.
- No modificar la geometría del STL, el bruto, el postprocesador ni el núcleo Heightfield por el mero hecho de definir este espacio.

**Decisión pendiente antes de implementar:** concretar si las fronteras de la caja limitan la punta/eje de referencia de la herramienta o la envolvente cortante completa. Son semánticas distintas. Se propone que el contrato represente explícitamente la elegida, sin aplicar márgenes implícitos ni confundirla con los recorridos de los ejes de máquina. Para un volumen físico que no debe ser invadido, se debe considerar el volumen de la herramienta, no únicamente su centro.

### 3.4. Criterios de aceptación

- El espacio puede definirse, editarse, visualizarse y persistirse sin alterar el bruto.
- Cambiar el cero de trabajo no desplaza físicamente el espacio.
- Mostrar u ocultar la caja no afecta a los resultados CAM.
- Se detectan límites incompatibles con aproximaciones, retiradas y enlaces.
- Una restricción activa invalida los resultados afectados y evita su uso como resultados vigentes.
- Con la restricción deshabilitada, se conserva el comportamiento anterior.

## 4. Fase 2 — Crear y gestionar obstáculos

### 4.1. Geometría admitida

Exclusivamente cajas rectangulares alineadas con los ejes (AABB). No se implementarán cilindros, rotaciones, polígonos, extrusiones, importación STL/DXF/SVG ni herramientas de modelado CAD.

Una mordaza de forma compleja puede aproximarse conservadoramente mediante varias cajas. El usuario es responsable de definir volúmenes que cubran los elementos físicos reales.

Cada obstáculo tendrá, como mínimo:

| Campo | Descripción |
| --- | --- |
| Identificador estable | Identidad independiente del nombre y posición en el árbol. |
| Nombre | Por ejemplo, «Mordaza izquierda». |
| Posición XYZ | Esquina de coordenadas mínimas. |
| Dimensiones XYZ | Longitud, anchura y altura positivas. |
| Visibilidad | Control exclusivamente gráfico. |

La geometría se guardará como dos vectores XYZ en `f64`. No se necesita una malla STL por obstáculo. La superposición de cajas se permite: representa la unión de sus volúmenes prohibidos.

Se propone que todos los obstáculos existentes actúen como restricciones cuando esta funcionalidad esté habilitada. Si en el futuro se añade una propiedad de activación por obstáculo, deberá distinguirse claramente de su visibilidad. Ocultar una mordaza nunca debe desactivar su comprobación.

### 4.2. Árbol de proyecto

```text
Proyecto
├── Modelo STL
├── Bruto
├── Área de trabajo                 [azul]
│   ├── Mordaza izquierda           [rojo]
│   ├── Pinza frontal               [rojo]
│   └── Tope trasero                 [rojo]
└── Operaciones
    ├── Desbaste
    └── Acabado
```

Menú contextual del área de trabajo: **Crear obstáculo**.

Acciones sobre un obstáculo: seleccionar, renombrar, duplicar, mostrar/ocultar y eliminar. Al crearlo, seleccionarlo y mostrar sus propiedades para que el usuario pueda ajustar posición y dimensiones.

La posición y dimensiones iniciales de una caja nueva se decidirán al implementar la interfaz. Deben ser explícitas, visibles y fáciles de modificar; no se presupone que una caja recién creada represente un amarre real válido.

### 4.3. Editor numérico y manipulación gráfica

La edición numérica permitirá introducir X, Y, Z y las tres dimensiones con precisión. Será la referencia para ajustes exactos.

Al seleccionar una caja en el árbol o en el visor, resaltarla y mostrar un manipulador 3D de traslación (*Transform Gizmo*):

```text
                     Z (azul)
                     ↑
                     │
              Y ↙    ● ─────→ X
             (verde)        (rojo)
                  [caja seleccionada]
```

- Arrastrar una flecha desplaza la caja exclusivamente en ese eje.
- No se permite rotación; la caja permanece alineada con los ejes.
- La posición numérica se actualiza durante el arrastre.
- La selección y el arrastre no deben interferir con orbitar, desplazar o ampliar la cámara.
- Durante el arrastre se usa un estado provisional; confirmar al soltar el ratón y permitir cancelar la edición, restaurando la posición original.
- No recalcular CAM por cada evento del ratón. Invalidar una vez al confirmar una modificación geométrica efectiva. Mientras exista una edición provisional, impedir usar resultados obsoletos para exportación o cálculo dependiente, o mantener explícitamente la geometría confirmada como única entrada de cálculo.
- Cambiar la cámara no modifica la caja.

La selección puede resolverse mediante intersección rayo–AABB, y el arrastre mediante proyección del ratón sobre el eje seleccionado. Es necesario tratar las vistas en las que un eje es casi paralelo a la dirección de cámara. Priorizar una interacción estable frente a incorporar múltiples modos de manipulación.

El ajuste a incrementos (*snap*) puede añadirse si resulta útil. Redimensionar arrastrando caras queda aplazado: las dimensiones se editan numéricamente.

### 4.4. Representación visual

- Espacio de trabajo: azul translúcido, aristas azules.
- Obstáculos: rojo, con resaltado del seleccionado.
- Bruto y STL: conservar su representación actual.
- Visibilidad independiente de la validez CAM.
- Reutilizar el renderizado de primitivas del visor cuando resulte adecuado; no incorporar un motor CAD ni una segunda escena geométrica.

### 4.5. Protección geométrica e integración de trayectorias

La caja física del obstáculo no es directamente la región prohibida para el centro de la fresa. Es necesario considerar el volumen de la herramienta y una holgura definida.

Para una primera implementación se propone envolver la parte de herramienta representada mediante un cilindro conservador de radio `R` y longitud axial `L`, medidos desde la punta hacia Z positiva. Con holgura no negativa `s`, puede transformarse cada obstáculo en una AABB prohibida para la posición de la punta:

```text
X prohibida = [xmin - R - s, xmax + R + s]
Y prohibida = [ymin - R - s, ymax + R + s]
Z prohibida = [zmin - L - s, zmax + s]
```

La intersección entre un segmento de trayectoria y esa caja expandida constituye una comprobación conservadora para el cilindro representado, no una comprobación exacta de todo el conjunto de herramienta. La expansión rectangular es deliberadamente más restrictiva en las esquinas que la expansión por disco.

- La holgura y el tratamiento del contacto con la frontera se definirán expresamente. En obstáculos físicos, no admitir contacto tangencial como separación suficiente.
- Utilizar dimensiones nominales de la herramienta efectiva, no su diámetro inflado por el sobrematerial CAM. El sobrematerial y la holgura de obstáculos son conceptos independientes.
- Considerar Z: una pinza no prohíbe necesariamente toda su proyección XY si la herramienta pasa por encima con separación suficiente.
- Comprobar el segmento completo (intersección segmento–AABB mediante intervalos por eje), tanto en corte como en rápidos, aproximaciones, retiradas y enlaces entre operaciones.
- Usar las mismas restricciones en generación y validación, sin duplicar la matemática de colisiones en cada estrategia.
- El NC definitivo debe respetar las restricciones tras la conversión de coordenadas y el redondeo del post; una trayectoria neutral admisible no basta para garantizar que el NC lo sea.

La primera integración puede rechazar y diagnosticar trayectorias incompatibles. **Detectar una colisión y encontrar automáticamente una ruta alternativa son problemas diferentes.** La evasión automática se incorporará de forma incremental en las estrategias y el planificador cuando exista una solución validada; no se presupone un planificador universal de colisiones.

Si la envolvente implementada no incluye mango, portaherramientas, husillo o fijaciones no modeladas, comunicar esa limitación. No presentar la protección nominal como verificación integral de seguridad física.

### 4.6. Criterios de aceptación

- Crear, seleccionar, duplicar, renombrar, ocultar y eliminar cajas desde el árbol.
- Seleccionar una caja visible desde el visor y desplazarla de forma estable por X/Y/Z.
- Confirmar o cancelar el arrastre sin alterar otras cajas ni el bruto.
- Conservar exactamente posición y dimensiones tras guardar y recuperar el proyecto.
- Detectar cruces de cajas aunque ambos extremos del segmento estén fuera de ellas.
- Diferenciar movimientos que atraviesan una caja de aquellos que pasan por encima con holgura.
- Comprobar la influencia del radio y longitud de la herramienta y los límites del espacio de trabajo.
- Ocultar una caja no elimina su restricción.
- No publicar trayectorias incompatibles como válidas ni exportar resultados invalidados.
- Sin obstáculos, conservar el comportamiento y rendimiento de referencia de las estrategias.

## 5. Recursos y rendimiento

### Memoria

Una AABB contiene seis valores `f64`: 48 bytes de geometría, sin contar nombre, identificador, capacidad del contenedor ni estructuras gráficas.

| Número de obstáculos | Geometría almacenada |
| ---: | ---: |
| 1 | 48 B |
| 10 | 480 B |
| 100 | 4.69 KiB |
| 1 000 | 46.88 KiB |

Una caja se puede representar con 12 triángulos; 20 cajas requerirían 240 triángulos, sin contar aristas ni manipuladores. El coste gráfico esperado es reducido respecto a un STL típico, pero se verificará con el visor real.

### Cálculo

Con `N` segmentos y `K` obstáculos, una comprobación directa requiere hasta `N × K` pruebas segmento–AABB. Un millón de segmentos y diez obstáculos supondrían hasta diez millones de pruebas sencillas, no diez millones de consultas STL.

Optimizaciones iniciales de bajo coste:

- Precalcular las cajas expandidas para cada herramienta efectiva y margen.
- Descartar rápidamente cajas que no afectan al rango espacial del segmento.
- En desbaste por niveles Z, reutilizar la lista de obstáculos relevantes para cada capa horizontal, sin omitir la comprobación específica de movimientos verticales o inclinados.
- No construir BVH de obstáculos ni recurrir a vóxeles, GPU o Heightfield para las cajas salvo necesidad demostrada.

No se fija un tiempo de ejecución sin mediciones. Comparar la misma operación con cero, cuatro, diez y veinte cajas, registrando tiempo de planificación, validación, número de comprobaciones y RAM. Medir también el coste de buscar rutas alternativas por separado: puede ser mucho mayor que el de detectar intersecciones.

## 6. Arquitectura, coordenadas y persistencia

- El espacio y los obstáculos pertenecen al proyecto/montaje, no a una estrategia ni al modelo STL importado.
- Guardar coordenadas físicas en una referencia común del proyecto. Cambiar el cero CNC solo modifica la representación en coordenadas de trabajo; no mueve el montaje. No aplicar automáticamente una transformación del STL a los amarres.
- Antes de implementar, comprobar las convenciones de coordenadas de `Project`, `WorkFrame` y el visor. No introducir un segundo sistema de referencia incompatible.
- La persistencia en `.lagucam` debe usar datos simples y validados. Decidir la adaptación del formato vigente al iniciar el trabajo; los proyectos sin la nueva configuración deben conservar su comportamiento anterior.
- Incluir las restricciones efectivas en la procedencia CAM. Cambiar geometría, holgura o política de límites invalida los resultados afectados y los trabajos activos incompatibles; renombrar, seleccionar u ocultar no los invalida.
- Invalidar también NC y material simulado derivados de trayectorias que hayan dejado de ser vigentes, reutilizando los mecanismos existentes.
- La geometría objetivo BVH/Z-grid no necesita reconstruirse únicamente porque se haya movido una mordaza. Mantener separada su identidad de la identidad de las restricciones de montaje.
- Compartir el contrato de restricciones entre estrategias, planificador y validación. Evitar comprobaciones divergentes en cada estrategia.
- Mantener la edición gráfica independiente del núcleo matemático y de los trabajadores CAM.

## 7. Validación técnica

Añadir pruebas pequeñas y deterministas para:

| Caso | Resultado esperado |
| --- | --- |
| Caja con tamaño nulo, negativo o coordenadas no finitas | Rechazo explícito. |
| Trayectoria que atraviesa una caja con extremos exteriores | Intersección detectada. |
| Trayectoria tangente a un obstáculo expandido | Aplicación consistente de la política de contacto. |
| Trayectoria elevada sobre una mordaza | Admisible si toda la envolvente representada mantiene la holgura. |
| Fresa grande frente a una fresa pequeña | Cambia la región prohibida de forma coherente. |
| Movimiento vertical junto a una caja | Se comprueba la longitud axial representada. |
| Dos cajas superpuestas | Protección de la unión de ambas. |
| Cambio del cero de trabajo | Misma geometría física y mismas restricciones. |
| Cambio del modelo STL | Los amarres mantienen su posición salvo edición explícita. |
| Obstáculo movido durante un cálculo | No se publica un resultado incompatible con la configuración confirmada. |
| Obstáculo oculto | Misma restricción geométrica. |
| NC redondeado en proximidad a una frontera | No aceptar una invasión introducida por el redondeo. |
| Proyecto sin restricciones | Equivalencia funcional con el comportamiento previo. |

Completar con pruebas de interfaz de selección y arrastre desde distintas orientaciones de cámara, cancelación de edición y guardado/apertura. Las pruebas de dominio no sustituyen la comprobación del montaje y la ejecución segura en una máquina real.

## 8. Alcance excluido y decisiones pendientes

**Excluido de esta funcionalidad:** modelado CAD libre, importación de geometrías de amarre, rotación de obstáculos, simulación física, colisión integral de portaherramientas y máquina, cinemáticas multieje, optimización GPU y redimensionamiento gráfico avanzado. Tampoco se requiere implementar Rest Machining para editar y comprobar cajas.

**Pendiente de acordar al retomar el desarrollo:**

1. Semántica exacta de la frontera del espacio de trabajo (referencia de herramienta o envolvente).
2. Valores iniciales, edición de márgenes y comportamiento de habilitación.
3. Envolvente nominal de herramienta que se protegerá y valor/política de holgura.
4. Nivel de integración inicial con estrategias y NC: detección, diagnóstico y, posteriormente, evasión de obstáculos.
5. Detalles de persistencia y del manipulador según el código vigente del visor.

## 9. Plan de incorporación

**Fase 1:** datos, persistencia, nodo del árbol, visualización azul, edición numérica y contrato/validación del espacio de trabajo.

**Fase 2:** datos y persistencia de obstáculos, árbol y propiedades, representación roja, selección y manipulador XYZ, comprobaciones geométricas e integración incremental con las estrategias y los enlaces.

Cada fase debe descomponerse en tareas concretas, verificables y sin refactorizaciones generales innecesarias. Antes de empezar, revisar el commit vigente, `AGENTS.md`, `docs/CONTEXTO.md` y `docs/RESPONSABILIDADES_CAM_NC.md`; acordar el alcance de cada iteración y aplicar el procedimiento habitual de parches autocontenidos con `-CheckOnly`, compilación, pruebas y consolidación mediante Git por el usuario.

**Prioridad actual:** continuar el desarrollo de las estrategias CAM. Este diseño queda reservado para una fase posterior, sin iniciar su implementación ahora.
