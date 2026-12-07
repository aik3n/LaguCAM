# LaguCAM — contratos vigentes CAM / NC

Este documento especifica **responsabilidades**, no certifica su cumplimiento funcional ni la seguridad de una máquina. Flujo: **estrategia -> planificador -> postprocesador -> NC definitivo -> intérprete -> verificador y simulador**. La configuración de máquina aporta datos; la UI informa; el operador prepara la CNC.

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

- Recibe los movimientos interpretados y calcula **material restante orientativo** con un Heightfield de 3 ejes verticales. En NC CAM interno la primera entrada usa una posición inicial teórica redondeada al NC: no se inventa el recorrido desde una posición física desconocida. Las entradas nulas no añaden desplazamientos al material; los enlaces reales de entrada se simulan con la fresa de destino, independientemente de M6.
- Ofrece **resultado final** y **reproducción progresiva**, usando el mismo motor, sin alterar G-code ni trayectoria. Calcular material solicita el resultado final sin abrir necesariamente el simulador. El panel Vista > Simulador sigue la selección y recupera resultados vigentes sin barrido al seleccionar; si falta material, ofrece calcularlo explícitamente. Play usa un estado temporal independiente y puede calcular estados intermedios. Cerrar el panel no cancela el cálculo de material en curso. Final restaura el último resultado vigente retenido sin repetir el barrido. Pausar, cerrar o retroceder no invalida ese resultado; los cambios de procedencia o resolución sí. La caché de otros prefijos sigue acotada y puede desalojar estados por memoria. La vía individual no acumulable no publica prefijos activos.
- El mapa de desviaciones es una opción de visualización del resultado final (individual acumulado o conjunto), no otro motor de simulación. Su referencia es el máximo Z puntual del STL transformado en las muestras XY reales del material, no la altura de contacto de la fresa ni el máximo conservador por celda CAM. La referencia conserva ausencia de cobertura y alturas fuera del bruto; no modifica el estado material. El comparador exige la misma rejilla física y opera sobre alturas relativas al fondo del bruto. La tolerancia incluye ambos límites; los porcentajes se calculan sobre muestras XY con objetivo, no sobre áreas 3D, y los extremos mantienen el signo. Una desviación negativa no demuestra que la operación haya causado el defecto. El fondo del bruto limita las profundidades representadas. La opción del resultado final compara un estado publicado e inmutable; comprueba la identidad de sesión y STL, clasifica en segundo plano y colorea la superficie con una textura de un byte por muestra. No se clasifica la reproducción progresiva ni el bruto provisional. Cambiar tolerancia o rango de saturación no vuelve a barrer material. Los códigos R8 representan dos degradados firmados, una banda verde y ausencia de objetivo; no cuantizan las estadísticas. La referencia objetivo se retiene como una única entrada en memoria entre resultados y se comprueba por identidad de STL, transformación, bruto y rejilla; no depende de la operación. Pendientes: validación visual, rendimiento e invalidación de caché.
- No representa socavados ni colisiones completas de herramienta, mango, portaherramientas, fijaciones o máquina. No es una herramienta de certificación CNC.

## C6a. Estado de material para planificación CAM (objetivo, no implementado íntegramente)

- Modelo objetivo y bruto inicial son referencias inmutables. El estado Heightfield restante es mutable, con procedencia, resolución y herramienta nominal identificables; nunca se ajusta al objetivo para ocultar eliminación excesiva.
- El contrato `MaterialRequirement` distingue estrategias independientes del material previo y dependientes del prefijo activo anterior. El acabado paralelo es independiente de otras operaciones, no del bruto inicial ni del modelo objetivo. Su vigencia no depende del orden, activación o visibilidad de otras operaciones.
- Las estrategias dependientes recibirán estados de material de operaciones anteriores activas y ordenadas, con el bruto inicial cuando no haya predecesores. La identidad debe incluir el prefijo ordenado de resultados neutrales vigentes, geometría/bruto, resolución de material y herramientas efectivas. Un resultado ausente, inválido o cancelado no puede sustituirse por el bruto provisional ni por la simulación NC. Mientras no exista el adaptador CAM, el requisito de prefijo se rechaza explícitamente; todavía no hay cálculo ni caché de material CAM ni invalidación transitiva implementados. El planificador conserva el orden y enlaces; no modifica cortes para resolver estados de material.
- Compartir el núcleo de barrido entre adaptador CAM y adaptador de simulación NC. La estimación CAM usa trayectorias neutrales planificadas; la simulación del NC definitivo usa exclusivamente movimientos interpretados y herramientas resueltas. No sustituir una por otra ni presentar sus diferencias como certificación de seguridad.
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

## Invariantes transversales

- **CAM neutral != NC final != simulación != verificación de seguridad**. No intercambiar las responsabilidades.
- El STL original y la geometría CAM de precisión no se sustituyen por la malla de visualización.
- Las validaciones y pruebas deben asociarse a una versión y escenario concretos; una inspección estática no equivale a ejecución.
- Los cambios de contratos requieren aprobación explícita del usuario, inspección de los módulos afectados y pruebas de regresión.

Contexto de producto y prioridad actual: [`CONTEXTO.md`](CONTEXTO.md).
