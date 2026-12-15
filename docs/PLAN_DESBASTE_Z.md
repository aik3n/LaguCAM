# Hoja de ruta — Desbaste por niveles Z

## Objetivo y alcance

Incorporar a LaguCAM una operación completa de desbaste de tres ejes sobre STL, desde el material de entrada hasta una trayectoria XYZ validada y su NC. Retirar material accesible respetando el modelo, sobrematerial, montaje, área y profundidad axial; favorecer continuidad, controlar la carga geométrica y reducir desplazamientos improductivos. La continuidad no es obligatoria cuando perjudica la validez o la cobertura. La carga estimada no equivale a fuerza, potencia ni garantía de carga constante.

Referencia funcional: [`lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html`](../lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html), blob Git `7ea1f60219d4fab3a81d22e839dfbccfea9a5d3d`. Base de desarrollo: 0.1.285. Portar directamente la lógica funcional del laboratorio a Rust y adaptar solo lo exigido por los STL reales, la certificación conservadora, el material irregular y los contratos de LaguCAM. No rediseñar soluciones ya resueltas ni introducir comparadores independientes. El informe incluido en el HTML es una referencia histórica, no una prueba nueva ni una certificación 3D.

## Requisitos acordados

Fresas planas y toroidales: para planificación, ambas se calculan como cilindros planos del diámetro nominal. Conservar la herramienta física real en los datos del proyecto y en la simulación. El material restante que se transfiera entre operaciones debe considerar el perfil físico real o una estimación conservadora que no declare retirado material que pueda seguir presente. No certificar el corte con el mango o portaherramientas.

| Grupo | Parámetro | Unidad/opciones |
| --- | --- | --- |
| Material | Material de entrada por operación | Bruto original / material restante de las operaciones anteriores activas |
| Mecanizado | Dirección principal | X / Y, sin ángulos arbitrarios |
| Mecanizado | Sentido | Unidireccional / bidireccional |
| Mecanizado | Paso lateral máximo | % del diámetro |
| Mecanizado | Paso Z máximo | mm |
| Mecanizado | Sobrematerial XYZ | mm |
| Corte | Avance nominal | mm/min |
| Corte | Avance reducido | % del nominal |
| Corte | Husillo | rpm |
| Entrada | Entrada lateral preferente | Sí / No |
| Entrada | Alternativa | Ninguna / vertical / rampa / helicoidal |
| Entrada | Avance de entrada | mm/min |
| Rampa | Longitud y descenso máximo por pasada | mm |
| Hélice | Radio y descenso máximo por vuelta | mm |
| Contorneado | Complementario y reserva lateral | Sí / No; mm |
| Desplazamientos | Elevación en vacío | % del paso Z efectivo |
| Desplazamientos | Avance en vacío | mm/min |

Reutilizar los datos existentes del proyecto: STL, herramienta, bruto, origen, área XY/Z, montaje y despeje global. No duplicarlos. X/Y restringe las pasadas principales, no los giros o entradas. En modo bidireccional no forzar enlaces. La reserva lateral se retira mediante contorneado, sin eliminar el sobrematerial XYZ. Los parámetros internos y tolerancias no se exponen sin necesidad demostrada. Los valores por defecto y rangos se concretarán al implementar y probar, sin confundir los límites del banco de ensayo con límites de máquina.

## Hoja de ruta

La fase 1 y la fase 2 quedan cerradas como núcleo experimental aislado para avanzar al multinivel. La versión 0.1.284 supera 67 pruebas unitarias del núcleo Z y la compilación release sin avisos comunicados. El banco integral aportado ejecuta 20 configuraciones en 801,91 s (800,55 s acumulados de cálculo); registra cero infracciones detectadas, cero muestras protegidas invadidas y cero muestras barridas por encima del límite axial. Cobertura axial nominal muestreada a 0,5 mm: 19 de 20 casos alcanzan al menos el 99 %, diez alcanzan el 100 %. El caso 08 sin alternativa de entrada conserva 616 mm² (88,1538 % de cobertura); el caso 20 retira el 100 % del área nominal axialmente elegible y conserva 1650 mm² por encima del límite axial. El informe registra 1032 pasadas principales, 146 complementos, 153 entradas, 381 paradas marcadas, 26 pasadas aplazadas, 1178 bloques de avance, 4539,24 mm con avance reducido, 154 cambios angulares mayores de 10°, ningún redondeo seleccionado y pico acumulado de memoria del proceso de 32,07 MiB. El tiempo de cálculo y la fluidez siguen siendo deficiencias abiertas, sin reabrir ahora el diseño del nivel individual. El banco no acredita cobertura exhaustiva, equivalencia funcional con el HTML, ejecución NC ni seguridad de máquina. Fase 3 en desarrollo; fases 4 a 6 pendientes. No asignar versiones futuras por adelantado.

| Fase | Entregable | Criterio de aceptación |
| --- | --- | --- |
| 1. Geometría y material | Dominio de centros a una Z desde STL y material inicial parametrizado | Casos analíticos: caja, isla, pendiente, terraza, cavidad, obstáculo, límites y sobrematerial; distinguir material a retirar y espacio de tránsito; rechazar datos no válidos |
| 2. Núcleo de un nivel | Pasadas X/Y, ambos sentidos, grafo, anticipación, giros, entradas, contorneado, carga y residual | Comparación con casos del HTML; verificar continuidad, cobertura accesible, interferencias, cambios de avance y entradas imposibles; probar bruto irregular |
| 3. Multinivel | Niveles, transiciones XYZ, entradas laterales, verticales, rampas, hélices, retirada final | Paso axial máximo respetado también sobre material irregular; validar barridos y accesos superiores; terrazas y pendientes; detenerse sin entrada viable |
| 4. Integración de operación | Parámetros, herramienta, persistencia, procedencia, cálculo cancelable, visualización y resultados | Calcular desde proyectos STL reales; comprobar invalidación, cancelación, límites de memoria y estados incompletos; primera integración puede limitarse al bruto original con opción restante no disponible explícitamente |
| 5. Material restante | Selector por operación y servicio de material CAM acumulado | Desbastes sucesivos con herramientas distintas; respetar perfil físico real, orden y activación; invalidar resultados dependientes y rechazar prefijos ausentes o inválidos; sin sustitución silenciosa por bruto original |
| 6. NC y aceptación final | Conversión de curvas, validación final, simulación y optimización | Comparar recorrido neutral con NC interpretado, avances y redondeos; comprobar errores de discretización, cobertura, recursos y regresiones; evaluar elegibilidad de exportación |

### Fase 1 — núcleo implementado

El núcleo `src/strategies/rough_z/geometry.rs` trabaja en mm del modelo transformado, protege la geometría superior mediante consultas de contacto continuo y separa el dominio de centros del material potencialmente presente. Admite bruto original exacto y alturas superiores conservadoras por celda, sin imponer resolución ni consumir estados de simulación NC. Incluye restricciones de montaje, área, sobrematerial y reserva radial. Véase [DESBASTE_Z_GEOMETRIA.md](DESBASTE_Z_GEOMETRIA.md) para las entradas, resultados, tolerancias, límites y pruebas de aceptación. No hay todavía trayectoria, UI ni adaptador CAM de material previo.

### Fase 2 — núcleo experimental de un nivel completado

`src/strategies/rough_z/passes.rs` construye intervalos X/Y mediante envolventes conservadoras y subdivisión adaptativa. Aplica la restricción axial del material inicial al grafo principal y al secundario antes de planificar; conserva los tramos no certificados y distingue presencia potencial de material de tránsito inicial. El grafo conecta intervalos solapados de filas adyacentes como candidatos topológicos, no como movimientos autorizados. La resolución de frontera y los límites de consultas, filas y aristas son parámetros internos; agotar recursos produce error.

`src/strategies/rough_z/material.rs` mantiene material nominal de un nivel en una rejilla interna refinada sin perder las fronteras de las celdas de entrada. Distingue la estimación por muestras de la evidencia conservadora por celdas completas y barridos registrados. Evalúa y confirma recorridos XY de segmentos rectos con validación geométrica, presupuestos y cancelación; las evaluaciones provisionales y los errores no consolidan modificaciones. La carga estimada es área nueva retirada dividida por diámetro nominal y longitud de muestra; no representa fuerzas de corte. El disco inicial se contabiliza aparte bajo una hipótesis explícita de entrada, todavía no validada en XYZ. Las áreas de material incluyen modelo, reserva y material fuera de operación, por lo que no constituyen una medida de cobertura accesible. La representación nominal no es material físico transferible entre operaciones.

`src/strategies/rough_z/planning.rs` conserva las métricas de retirada, carga y longitud, así como una única regla de histéresis del laboratorio: reducir avance si la carga supera el objetivo más cinco puntos porcentuales y recuperar el nominal cuando vuelve al objetivo o por debajo. Las métricas acumuladas distinguen ambos estados iniciales y la longitud con carga superior al 95 %. Las muestras del barrido incluyen sus extremos XY reales; el plan provisional anterior se conserva para regresiones, no es la ruta activa del plan integral.

`src/strategies/rough_z/turns.rs` aporta los giros alineados normales/compactos y enlaces tangentes entre direcciones arbitrarias, discretizados en cuerdas con radio mínimo, tolerancia y límite de longitud. Los extremos de las pasadas se ajustan antes de confirmar el giro. Se certifican los segmentos reales; no se supone que un arco o enlace sea admisible por su forma analítica. Los puntos de entrada obsoletos del plan provisional se han retirado, conservando las pruebas pertinentes.

`src/strategies/rough_z/entries.rs` selecciona semillas y candidatos de enlace del grafo mediante las políticas base/distancia del laboratorio y anticipación en eventos topológicos hasta tres pasadas. Resuelve accesos mediante descenso en vacío, aproximación lateral preferente y alternativa explícita vertical, rampa o hélice discretizada. La hélice prueba extremos y posiciones interiores del intervalo sin cambiar su radio o descenso configurados. Certifica conservadoramente la proyección XY a Z final y la restricción axial; solo confirma material del nivel desde los puntos a Z final. No estima la carga del descenso XYZ. Las pasadas no certificadas quedan pendientes y no aportan retirada ni continuidad. Los traslados entre cadenas y las transiciones multinivel siguen pendientes.

El plan integral de `src/strategies/rough_z/contours.rs` evalúa desde material inicial independiente las seis combinaciones del HTML: base/distancia, normal/compacto y densidad nominal/80 %. Utiliza `entries::plan_chains` y conserva el contorneado opcional mediante frontera implícita certificada sobre STL, con reducción progresiva de la reserva radial, y recuperación localizada del residual. Los complementos enlazan cuando es posible; distinguen vacío nominal certificado de ataque de corte. Sin contorno se agrupan por proximidad y se admiten enlaces cortos con paradas explícitas, sin retirar reserva. El filtro marginal no elimina el residual del balance. El portado de `roundTentative` y `replaySlice` ensaya redondeo a escala 1 y 0,5 de esquinas de al menos 60°, limitado por el radio mínimo y la certificación de los segmentos, en ataques laterales a Z final, enlaces con parada y tramos complementarios. No redondea descensos ni une fases con distinta reserva. Reevalúa el recorrido completo modificado sobre material inicial fresco y conserva el original si no cumple los criterios de aceptación internos. Ningún redondeo fue seleccionado en el banco integral vigente. La selección usa residual, esquinas y coste equivalente con avances configurables. Una nueva reproducción de la trayectoria seleccionada, sin regenerar candidatos, emite `FeedSchedule`: un bloque por pasada o complemento, muestras con extremos XY, carga y avance efectivo, e indicación de avance de entrada cuando corresponde. La histéresis persiste entre cadenas y la reproducción comprueba continuidad, balance de material y longitud confirmada. Los valores por defecto son 1000 mm/min nominal, 50 % reducido, 200 mm/min entrada y 2500 mm/min vacío, como en el HTML. El tiempo de avance a Z final excluye descensos y traslados. La aplicación del avance en vacío y las transiciones XYZ corresponden a la fase 3; la transmisión al NC queda pendiente. No se acredita cobertura exhaustiva, accesibilidad física ni fluidez universal.

### Fase 3 — mecanizado multinivel en desarrollo

`src/strategies/rough_z/multilevel.rs` incorpora `plan_layered`, que genera cotas descendentes hasta el limite inferior de la operacion, sin superar el paso axial configurado. Reutiliza el solver STL y el planificador de un nivel. Conserva alturas nominales superiores por celda completa y solo reduce una columna cuando su celda esta certificadamente contenida en un barrido confirmado a Z final. La rampa y la helice no se proyectan como retirada completa a esa Z. El plan devuelve movimientos XYZ continuos, avances efectivos, paradas, registros por nivel y material restante nominal; distingue llegada a la cota final, resultado incompleto y bloqueo. Los traslados locales exigen evidencia de ausencia de material y comprobacion geometrica a su altura; en caso contrario se intenta el despeje global certificado. Se conserva la retirada final. No es una certificacion de maquina ni una representacion fisica transferible entre operaciones.

La revision 0.1.285 incorpora pruebas de secuencia Z, limites de recursos, conservacion de celdas y una operacion STL sencilla de dos niveles. Se ha comunicado la superacion de las tres pruebas de arquitectura al final de la cadena de validacion. La fase 3 sigue abierta: comprobar con casos multinivel especificos las terrazas, el material irregular, la falta de acceso, la continuidad XYZ y el balance de material acumulado. El rendimiento y la fluidez siguen pendientes de evaluacion. No repetir el banco de un nivel ni adelantar la integracion en la UI. La estrategia sigue aislada, sin generar NC.

### Decisiones técnicas y condiciones de avance

- Priorizar validez geométrica y profundidad axial, después cobertura accesible, control de carga, fluidez, desplazamientos y tiempo. Separar residual físicamente inaccesible, reserva intencional y residual accesible no retirado. No declarar completo un resultado que solo agotó el grafo de pasadas.
- Separar la estimación de carga/cobertura de la evidencia conservadora de espacio libre. Validar entradas y enlaces en XYZ, incluyendo geometría superior y material pendiente. No usar una muestra vacía como certificado de una celda completa.
- Fijar referencias reproducibles del laboratorio antes de comparar; conservar sus ensayos y añadir casos STL, escalas, diámetros, tolerancias, ambos sentidos y material irregular. Medir cobertura, residual, invasiones, profundidad, carga, entradas, longitud, tiempo y memoria. Definir umbrales de aceptación con evidencia por fase, no inventar porcentajes universales.
- La elección entre G1 discretizado y G2/G3 queda delegada. Inicialmente preferir G1 si satisface tolerancia y fluidez; si se necesitan arcos nativos, validar su semántica en toda la cadena antes de habilitarlos. Preservar avances específicos; G0 no admite F. No ignorar esquinas marcadas para parada ni suponer que el controlador las ejecuta como parada exacta.
- Registrar en procedencia todos los datos que afecten a planificación, incluidos avances si influyen en la selección de alternativas, y material previo cuando corresponda. Cancelación o error no publican resultados parciales como válidos.
- Inicialmente mantener exportación bloqueada mediante SimulationOnly para resultados experimentales estructuralmente válidos. Un resultado inválido no se habilita por ser experimental. Autorizar exportación solo tras aceptación específica; no equivale a certificación de seguridad de máquina.
- Mantener los contratos vigentes de [`RESPONSABILIDADES_CAM_NC.md`](RESPONSABILIDADES_CAM_NC.md). No reabrir decisiones arquitectónicas cerradas salvo impedimento concreto.

## Seguimiento y cierre

Una tarea concreta por iteración, con alcance, pruebas y criterio de aceptación. Validación local por el usuario, consolidación en Git y actualización documental del estado vigente. No avanzar sobre fallos sin resolver. La operación se considerará funcionalmente completa cuando admita los parámetros acordados, ambas fuentes de material, herramientas planas y toroidales, entradas y contorneado, y supere las pruebas de integración y NC. Las limitaciones físicas y numéricas que permanezcan se documentarán expresamente.
