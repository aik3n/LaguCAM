# Hoja de ruta — Desbaste por niveles Z

## Objetivo y alcance

Incorporar a LaguCAM una operación completa de desbaste de tres ejes sobre STL, desde el material de entrada hasta una trayectoria XYZ validada y su NC. Retirar material accesible respetando el modelo, sobrematerial, montaje, área y profundidad axial; favorecer continuidad, controlar la carga geométrica y reducir desplazamientos improductivos. La continuidad no es obligatoria cuando perjudica la validez o la cobertura. La carga estimada no equivale a fuerza, potencia ni garantía de carga constante.

Referencia funcional: [`lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html`](../lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html), blob Git `7ea1f60219d4fab3a81d22e839dfbccfea9a5d3d`. Base de desarrollo: 0.1.277. El laboratorio admite cambios justificados mediante pruebas; no se exige una traducción literal. El informe incluido en el HTML es una referencia histórica, no una prueba nueva ni una certificación 3D.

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

La fase 1 y los núcleos de la fase 2 están implementados de forma aislada. El banco integral de 0.1.275 ha ejecutado 20 configuraciones de los 11 casos del laboratorio en la copia del usuario. Los informes aportados no registran infracciones geométricas, pero revelan fragmentación, accesibilidad y cobertura insuficientes. El banco queda como referencia A/B, no como aceptación de la estrategia. El ensayo aportado de 0.1.277 para el cuadrado girado ejecuta 48 pasadas principales en dos cadenas, 11 entradas y 9 complementos (un contorno cerrado y ocho recuperaciones), 2953,08 mm de recorrido XY a nivel, 24 paradas marcadas y cobertura nominal del 99,9484 %, con 3 mm² de residual según muestreo independiente de 0,5 mm y cero infracciones detectadas. El contorno mide 131,03 mm frente a 130,85 mm de la referencia histórica. La recuperación añade ocho entradas para una retirada marginal; el resultado sigue siendo inferior al laboratorio en continuidad. No se acepta la equivalencia funcional ni se dispone de los registros completos de Cargo o de los otros 19 ensayos de esta revisión. La fase 2 sigue abierta; las fases 3 a 6 están pendientes. Cada fase puede requerir varias revisiones; no asignar números de versión por adelantado. La aceptación se basa en pruebas reproducibles, no solo en inspección visual.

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

### Fase 2 — núcleo de un nivel en desarrollo

`src/strategies/rough_z/passes.rs` construye intervalos X/Y mediante envolventes conservadoras de segmentos y subdivisión adaptativa. Conserva los tramos no certificados y distingue presencia potencial de material de tránsito inicial. El grafo conecta intervalos solapados de filas adyacentes como candidatos topológicos, no como movimientos autorizados. La resolución de frontera y los límites de consultas, filas y aristas son parámetros internos; agotar recursos produce error.

`src/strategies/rough_z/material.rs` mantiene material nominal de un nivel en una rejilla interna refinada sin perder las fronteras de las celdas de entrada. Distingue la estimación por muestras de la evidencia conservadora por celdas completas y barridos registrados. Evalúa y confirma recorridos XY de segmentos rectos con validación geométrica, presupuestos y cancelación; las evaluaciones provisionales y los errores no consolidan modificaciones. La carga estimada es área nueva retirada dividida por diámetro nominal y longitud de muestra; no representa fuerzas de corte. El disco inicial se contabiliza aparte bajo una hipótesis explícita de entrada, todavía no validada en XYZ. Las áreas de material incluyen modelo, reserva y material fuera de operación, por lo que no constituyen una medida de cobertura accesible. La representación nominal no es material físico transferible entre operaciones.

Como referencia y regresión del planificador anterior, `src/strategies/rough_z/planning.rs` selecciona un orden provisional de pasadas X/Y, unidireccional (sentido positivo) o bidireccional. Evalúa una semilla pendiente y los vecinos pendientes de la última pasada, con anticipación local de hasta dos pasadas y presupuestos explícitos. Compara retirada estimada, longitud por encima de la carga objetivo, pico de carga, vecindad y distancia entre extremos. La anticipación es transaccional y contabiliza discos de entrada hipotéticos sin barrer el hueco entre pasadas. Solo confirma la primera pasada en material privado del plan. No acredita accesibilidad, enlaces, cobertura completa ni optimalidad global; no concatenar sus puntos como trayectoria.

La ruta anterior de `src/strategies/rough_z/turns.rs` genera candidatos de enlace tangente entre extremos de pasadas completas, con arcos y rectas, radio nominal mínimo, tolerancia de flecha y límite de longitud. Discretiza los arcos en segmentos rectos, comprueba los segmentos frente al dominio geométrico y compara longitud por encima de la carga objetivo, pico de carga y longitud de enlace. Repite el orden provisional sobre material inicial fresco y confirma los barridos nominales de enlaces y pasadas; si no hay enlace admisible, conserva una entrada independiente pendiente. No acredita la accesibilidad XYZ ni optimiza conjuntamente el orden de las pasadas y los giros. No concatenar los grupos separados por entradas pendientes.

La ruta anterior de `src/strategies/rough_z/entries.rs` reproduce el plan enlazado desde material inicial fresco y valida accesos locales con descenso en vacío, aproximación lateral preferente y alternativa explícita vertical, rampa o hélice discretizada. Certifica conservadoramente la proyección XY a la Z final y comprueba la profundidad axial frente a las alturas superiores del material inicial. Solo confirma material del nivel desde los puntos a Z final; no estima la carga del descenso ni proyecta su barrido completo a esa cota. Las pasadas no certificadas quedan pendientes y no aportan material retirado ni continuidad. La búsqueda de candidatos es acotada; un rechazo no acredita inaccesibilidad física. Los accesos comienzan de forma independiente a una cota de aproximación; quedan pendientes los traslados entre cadenas, las transiciones multinivel y la aptitud física de la herramienta para penetración.

El plan integral de `src/strategies/rough_z/contours.rs` utiliza `entries::plan_chains` para seleccionar semillas accesibles y encadenar pasadas vecinas, ajustando sus extremos antes del giro certificado mediante semicircunferencias o giros compactos de `turns.rs`. Consulta material nominal retirado para buscar accesos, sin acreditar traslados entre cadenas ni seguridad de máquina. Mantiene el mismo material nominal para el contorneado opcional y la recuperación posterior. El contorno aproxima la frontera implícita de centros consultada al ContactSolver, con refinamiento subcelda, simplificación y certificación de los segmentos; reduce progresivamente solo la reserva radial y conserva las paradas explícitas que correspondan. La recuperación recorta las pasadas secundarias X/Y a las inmediaciones de muestras nominales pendientes. Los complementos todavía requieren entradas independientes; no se garantiza continuidad entre etapas ni radio mínimo de curvatura en todos los contornos. El material restante se clasifica por muestras en modelo protegido, banda de reserva, exterior de operación, restricciones de montaje o espacio de trabajo y residual sin resolver. La banda de reserva pendiente con contorneado habilitado no equivale a reserva intencional. No se acredita cobertura exhaustiva, accesibilidad física ni fluidez de todos los contornos.

Siguiente tarea: conservar las cadenas principales y el contorno geométrico, trasladar la continuidad entre cadenas y contorno de entryPlan/executeEntry/tangentLink del laboratorio y evitar entradas residuales de aportación marginal mediante un criterio geométrico y de coste explícito, sin ocultar el residual. Certificar el recorrido XY completo, distinguir tránsito sin retirada de ataque en corte y conservar entradas independientes cuando no exista enlace válido; no autorizar descenso XYZ a partir de evidencia nominal insuficiente. Objetivo del cuadrado girado: aproximarse a las dos entradas del laboratorio sin degradar cobertura ni protección; comparar con auditoría común, por etapas, longitud y paradas. Eliminar la fragmentación antes de ampliar a los otros 19 ensayos. Después completar anticipación, entradas interiores, límites axiales y control de carga. No cerrar la fase 2 ni integrar UI, persistencia, NC o multinivel hasta obtener resultados funcionales satisfactorios.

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
