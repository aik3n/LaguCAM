# LaguCAM — Área de trabajo y obstáculos

**Estado vigente:** área XY y obstáculos editables, persistentes y visualizados; manipulador de traslación XYZ validado localmente por el usuario; snap, límite de edición Z e intercambio de dimensiones X/Y validados localmente por el usuario; redimensionamiento gráfico validado localmente por el usuario; etiqueta de nombre del seleccionado validada localmente por el usuario; vista conjunta de nombres y ajustes del árbol validados localmente por el usuario; activación independiente de obstáculos pendiente de validación local. Las restricciones CAM/NC son trabajos posteriores. No se acredita detección de colisiones ni seguridad de máquina.

## 1. Objetivo y responsabilidades

Definir el montaje de mecanizado con geometría simple, sin convertir LaguCAM en un CAD. El STL es el objetivo de mecanizado; el bruto es el material inicial; el área de mecanizado pertenece a cada operación. El área de trabajo y los obstáculos son configuraciones globales del proyecto. Los recorridos y límites físicos de máquina son independientes.

El montaje toma como referencia la esquina mínima del bruto, `(Xmin, Ymin, Zmin)` en coordenadas físicas del proyecto. El origen CNC no es esta referencia y no desplaza el montaje. No se alteran STL ni bruto al editar el montaje.

## 2. Área de trabajo

`src/project/workspace.rs`: `Workspace { margins: [f64; 4], visible: bool }`, márgenes exteriores finitos y no negativos en milímetros, orden X−, X+, Y−, Y+. Se resuelve con los límites físicos actuales del bruto:

```text
xmin = bruto.xmin - margen X−
xmax = bruto.xmax + margen X+
ymin = bruto.ymin - margen Y−
ymax = bruto.ymax + margen Y+
z    = bruto.zmin
```

Es un rectángulo 2D XY, **no una caja con altura Z**. No tiene centro, posición, dimensiones ni desplazamiento Z almacenados. Se actualiza al cambiar el bruto, sin botón de ajuste, eventos de sincronización ni geometría persistida redundante. Su Z solo sitúa la representación gráfica; no limita alturas de trayectoria.

El nodo Área de trabajo existe en el árbol del proyecto después de Bruto y Origen CNC. Los iconos del árbol tienen colores por categoría, con tonos adaptados al tema. Sus propiedades permiten editar los cuatro márgenes en unidades de presentación y mostrar/ocultar el plano azul translúcido. Sin bruto no se representa; por defecto los márgenes son cero y la visibilidad está desactivada. La visibilidad no es una política de activación CAM.

## 3. Obstáculos

`src/project/obstacle.rs`: cajas alineadas con los ejes, con UUID estable, nombre, offset XYZ respecto a la esquina mínima del bruto, dimensiones XYZ positivas, visibilidad y activación individuales e independientes. Los offsets X/Y finitos pueden ser negativos. Las nuevas ediciones de Z se limitan a un offset no negativo; se conservan cotas Z negativas legadas sin cambios al abrir, guardar o editar otros parámetros, con aviso en propiedades hasta editar su Z. Duplicar una caja legada con Z negativa crea una caja nueva a Z=0, sin modificar la original. Se guarda la geometría en milímetros (`f64`); los límites físicos se resuelven mediante `min = stock_min + offset`, `max = min + size`. No se guarda una segunda posición absoluta.

- Al desplazar el bruto, las cajas lo acompañan. Al redimensionarlo conservan offsets y tamaños; no se escalan ni se anclan a caras individuales. Si cambia la esquina mínima, cambia su posición física.
- Cambiar márgenes, ocultar el área o cambiar el cero CNC no altera las cajas. Se permiten cajas superpuestas, sobre el bruto o fuera del rectángulo XY.
- La colección de obstáculos es independiente de `Workspace` en `Project`; su agrupación bajo Área de trabajo es organizativa. El menú contextual crea cajas, y cada caja permite seleccionar, renombrar, duplicar, eliminar y mostrar/ocultar. El nuevo obstáculo parte de offset cero y tamaño 20 × 20 × 10 mm, valores editables, no un amarre físicamente validado.
- Se representan en rojo translúcido, con resaltado del seleccionado, mediante los shaders y buffers de `workspace_render.rs`. Doce triángulos y doce aristas por caja, sin BVH ni Heightfield de obstáculos.

La persistencia conserva márgenes, offsets, tamaños, nombres, UUID, visibilidad y activación individual. Los proyectos anteriores sin estos campos conservan la configuración por defecto; si una caja no incluye `active`, se carga activa sin modificar `visible`.

Cada caja incorpora una casilla `active` delante del ojo, como las operaciones. Nueva caja: activa y visible. Duplicar conserva ambos estados. El ojo controla exclusivamente representación, etiquetas y gizmos; la casilla registra la futura inclusión en restricciones CAM sin alterar render, edición ni geometría. Área de trabajo no es un interruptor general de las cajas y el plano mantiene su visibilidad independiente. La casilla aún no modifica ningún cálculo ni comprueba colisiones. No hay un modo de anclaje fijo a máquina; si aparece una necesidad real se evaluará aparte.

## 4. Selección y edición en visor

Seleccionar exclusivamente desde el árbol. La posición y las dimensiones se editan numéricamente en propiedades. No seleccionar cajas haciendo clic sobre la escena; conservar la interacción existente del pivote y del origen CNC.

El manipulador XYZ se muestra solo para el obstáculo seleccionado y visible, en la esquina mínima (origen físico de la caja). Se dibuja como overlay de egui con flechas de longitud constante en puntos de pantalla, alineadas con los ejes físicos, no los del cero CNC. El desplazamiento se resuelve con la proyección exacta de la recta del eje; tanto en perspectiva como en ortográfica. Los ejes con proyección inferior al 12 % de la más fuerte no se muestran; girar la cámara o editar numéricamente para moverlos. Un segundo gizmo en la esquina máxima permite variar una dimensión XYZ manteniendo la mínima fija. Tiene 38 puntos de longitud (50 % del de traslación), terminales cuadrados y colores XYZ. Se elige el tirador más próximo, priorizando el terminal cuadrado pulsado directamente; los empates favorecen redimensionar. No hay picking de cajas, rotación arbitraria o CAD. El botón de dimensiones intercambia X/Y sin mover el origen ni modificar Z. El snap de ambos gizmos se configura en Opciones > Visor 3D: Libre, 0,1, 1 o 10 mm (1 mm por defecto), persistido en la configuración portable; se redondea únicamente el eje arrastrado en la cuadrícula relativa al origen del bruto. En redimensionamiento se redondea la dimensión del eje, no la posición de la esquina máxima. El mínimo gráfico es 0,001 mm en modo libre o el paso activo si hay snap. El paso se conserva durante el gesto y un clic sin movimiento no ajusta posición ni tamaño. La edición numérica sigue sin snap. El límite inferior de edición de Z es 0 respecto al bruto; no impone una restricción de trayectoria CAM. El overlay no está sujeto a la profundidad del STL y se recorta al visor. Al seleccionar un obstáculo visible se muestra solo su nombre; al seleccionar Área de trabajo se muestran todos los nombres de obstáculos visibles sin gizmos, incluso si el plano azul está oculto. En otras selecciones no se muestran etiquetas. Cada etiqueta se proyecta desde el centro de la cara superior, con tipografía de tamaño constante y fondo oscuro semitransparente. Se pintan antes de los tiradores, no capturan eventos y siguen los cambios de geometría y nombre. Las etiquetas pueden solaparse en la vista conjunta; no se añade un gestor de distribución de textos.

Pulsar una flecha captura el gesto antes de que pueda iniciar órbita; la cámara queda estable durante el arrastre. Solo cambia el offset o la dimensión del eje elegido, en mm internos; el otro vector queda fijo. La edición actualiza el dato existente para que el panel muestre su valor; soltar confirma, Escape revierte el vector inicial y conserva la captura hasta soltar. Se identifica el obstáculo por UUID y sesión; un cambio incompatible de vista, selección o montaje cancela, sin sobrescribir una edición externa de la geometría. Guardar o iniciar una acción de archivo cancela primero el arrastre. La fase descriptiva no utiliza el montaje en CAM, por lo que no invalida trayectorias. Cuando se integre CAM será necesario mantener la geometría confirmada como entrada de cálculo y controlar la edición provisional.

Pendiente de validación local: independencia de la casilla y el ojo en las cuatro combinaciones, edición de cajas visibles inactivas, persistencia y carga de proyectos anteriores. No es una comprobación de colisiones.

## 5. Restricciones CAM y NC (pendientes, no implementadas)

El rectángulo de trabajo y las AABB físicas resueltas se podrán suministrar por un contrato común de entrada, sin que cada estrategia acceda a la interfaz o al proyecto completo. Las estrategias y el planificador deberán usar la misma semántica y comprobar segmentos completos, incluidos aproximaciones, retiradas y enlaces rápidos. El área no es el material protegido P ni el dominio del campo de contacto STL. La sección de un obstáculo depende de su altura; no extrapolar la monotonía de contacto del STL a cajas de altura finita.

Antes de integrar, acordar si los límites XY afectan al eje/punta de la herramienta o a su envolvente, cómo se habilita el límite del área y cuál es la holgura. Para los obstáculos utilizar exclusivamente `active` al resolver restricciones, nunca `visible`: ocultar una mordaza activa no debe excluirla. No imponer una frontera Z por el plano visual.

Como candidato inicial, representar la parte nominal de herramienta mediante un cilindro de radio R y longitud axial L desde la punta hacia Z positiva. Con holgura no negativa s, una caja expandida conservadora para el punto de referencia es:

```text
X prohibida = [xmin - R - s, xmax + R + s]
Y prohibida = [ymin - R - s, ymax + R + s]
Z prohibida = [zmin - L - s, zmax + s]
```

La intersección segmento–AABB expandida sería una comprobación suficiente para evitar ese cilindro, más restrictiva en esquinas. No es una comprobación exacta del conjunto completo. Definir política de contacto (no considerar tangencia física como separación) y utilizar dimensiones nominales, no sobrematerial. Verificar el NC final tras transformaciones y redondeo; no sustituir la verificación por la admisibilidad de la trayectoria neutral. Detectar/rechazar una colisión y encontrar una ruta alternativa son problemas diferentes. Incorporar diagnóstico y después evasión de forma incremental, sin recortar trayectorias u omitir cortes sin explicación.

La procedencia futura incluirá restricciones efectivas, herramienta y holgura. Un cambio en las restricciones efectivas (geometría activa o estado de activación) deberá invalidar resultados afectados y trabajos activos incompatibles, también NC y material derivados; seleccionar, renombrar u ocultar no los invalidará. No reconstruir BVH/Z-grid del STL por mover una caja. Hasta esa integración, el montaje es descriptivo y editarlo no invalida CAM.

## 6. Rendimiento y validación

La geometría de cada obstáculo ocupa seis `f64` (48 bytes, excluyendo metadatos, contenedor y render). 20 cajas tienen 240 triángulos. Los dos gizmos solo proyectan los tres ejes de cada una de las esquinas del obstáculo seleccionado; no consulta la malla ni otras cajas. Para futuras restricciones, N segmentos y K cajas implican hasta N × K pruebas de intervalos por eje; precalcular expansiones por herramienta, filtrar rangos y reutilizar las cajas relevantes por nivel Z sin omitir movimientos inclinados o verticales. No introducir GPU, rejillas ni BVH sin evidencia. Medir tiempos y memoria, con y sin cajas, por separado de la búsqueda de rutas alternativas.

Validar la persistencia, el desplazamiento relativo, los límites inválidos, la independencia del origen y visibilidad, el manipulador y la navegación. En la fase CAM, probar cruces con extremos exteriores, tangencias, movimientos elevados/verticales, radio y longitud de herramienta, cajas superpuestas, cambios de montaje durante cálculo y redondeo NC. Los proyectos sin restricciones efectivas deben conservar su comportamiento de referencia.

**Excluido:** CAD libre, importación de utillajes, rotación, simulación física y colisión integral de portaherramientas, husillo y máquina. La seguridad física sigue siendo responsabilidad del operador conforme a `docs/RESPONSABILIDADES_CAM_NC.md`.
