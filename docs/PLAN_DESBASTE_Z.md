# Hoja de ruta — Desbaste por niveles Z

## Objetivo y alcance

Incorporar a LaguCAM una operación completa de desbaste de tres ejes sobre STL, desde el material de entrada hasta una trayectoria XYZ validada y su NC. Retirar material accesible respetando el modelo, sobrematerial, montaje, área y profundidad axial; favorecer continuidad, controlar la carga geométrica y reducir desplazamientos improductivos. La continuidad no es obligatoria cuando perjudica la validez o la cobertura. La carga estimada no equivale a fuerza, potencia ni garantía de carga constante.

Referencia funcional: [`lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html`](../lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html), blob Git `7ea1f60219d4fab3a81d22e839dfbccfea9a5d3d`. Base de desarrollo: 0.1.283. Portar directamente la lógica funcional del laboratorio a Rust y adaptar solo lo exigido por los STL reales, la certificación conservadora, el material irregular y los contratos de LaguCAM. No rediseñar soluciones ya resueltas ni introducir comparadores independientes. El informe incluido en el HTML es una referencia histórica, no una prueba nueva ni una certificación 3D.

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

La fase 1 y el núcleo de un nivel están implementados de forma aislada. La fase 2 sigue abierta: el selector de seis candidatos, la anticipación de hasta tres pasadas y el redondeo con reevaluación ya están incorporados; falta trasladar los avances efectivos del laboratorio y validar el resultado completo. La compilación de 0.1.283 y la limpieza de avisos de compilación han sido aceptadas localmente por el usuario. El último banco integral comunicado corresponde a 0.1.282 (20 configuraciones ejecutadas); no se ha revisado su informe ni ejecutado un banco integral nuevo para 0.1.283. El banco existente se utilizará para validar el portado completo, sin repetir rondas de ensayo independientes por cada ajuste. Las fases 3 a 6 están pendientes. No asignar versiones futuras por adelantado. Los resultados del núcleo no acreditan seguridad de máquina, cobertura exhaustiva ni equivalencia funcional.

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

`src/strategies/rough_z/passes.rs` construye intervalos X/Y mediante envolventes conservadoras y subdivisión adaptativa. Aplica la restricción axial del material inicial al grafo principal y al secundario antes de planificar; conserva los tramos no certificados y distingue presencia potencial de material de tránsito inicial. El grafo conecta intervalos solapados de filas adyacentes como candidatos topológicos, no como movimientos autorizados. La resolución de frontera y los límites de consultas, filas y aristas son parámetros internos; agotar recursos produce error.

`src/strategies/rough_z/material.rs` mantiene material nominal de un nivel en una rejilla interna refinada sin perder las fronteras de las celdas de entrada. Distingue la estimación por muestras de la evidencia conservadora por celdas completas y barridos registrados. Evalúa y confirma recorridos XY de segmentos rectos con validación geométrica, presupuestos y cancelación; las evaluaciones provisionales y los errores no consolidan modificaciones. La carga estimada es área nueva retirada dividida por diámetro nominal y longitud de muestra; no representa fuerzas de corte. El disco inicial se contabiliza aparte bajo una hipótesis explícita de entrada, todavía no validada en XYZ. Las áreas de material incluyen modelo, reserva y material fuera de operación, por lo que no constituyen una medida de cobertura accesible. La representación nominal no es material físico transferible entre operaciones.

`src/strategies/rough_z/planning.rs` conserva las métricas de retirada, carga y longitud, así como la histéresis del laboratorio: reducir avance si la carga supera el objetivo más cinco puntos porcentuales y recuperar el nominal cuando vuelve al objetivo o por debajo. Las métricas acumuladas distinguen ambos estados iniciales y la longitud con carga superior al 95 %. Los avances efectivos por movimiento aún no se publican. El plan provisional anterior se conserva para regresiones, no es la ruta activa del plan integral.

`src/strategies/rough_z/turns.rs` aporta los giros alineados normales/compactos y enlaces tangentes entre direcciones arbitrarias, discretizados en cuerdas con radio mínimo, tolerancia y límite de longitud. Los extremos de las pasadas se ajustan antes de confirmar el giro. Se certifican los segmentos reales; no se supone que un arco o enlace sea admisible por su forma analítica. Los puntos de entrada obsoletos del plan provisional se han retirado, conservando las pruebas pertinentes.

`src/strategies/rough_z/entries.rs` selecciona semillas y candidatos de enlace del grafo mediante las políticas base/distancia del laboratorio y anticipación en eventos topológicos hasta tres pasadas. Resuelve accesos mediante descenso en vacío, aproximación lateral preferente y alternativa explícita vertical, rampa o hélice discretizada. La hélice prueba extremos y posiciones interiores del intervalo sin cambiar su radio o descenso configurados. Certifica conservadoramente la proyección XY a Z final y la restricción axial; solo confirma material del nivel desde los puntos a Z final. No estima la carga del descenso XYZ. Las pasadas no certificadas quedan pendientes y no aportan retirada ni continuidad. Los traslados entre cadenas y las transiciones multinivel siguen pendientes.

El plan integral de `src/strategies/rough_z/contours.rs` evalúa desde material inicial independiente las seis combinaciones del HTML: base/distancia, normal/compacto y densidad nominal/80 %. Utiliza `entries::plan_chains` y conserva el contorneado opcional mediante frontera implícita certificada sobre STL, con reducción progresiva de la reserva radial, y recuperación localizada del residual. Los complementos enlazan cuando es posible; distinguen vacío nominal certificado de ataque de corte. Sin contorno se agrupan por proximidad y se admiten enlaces cortos con paradas explícitas, sin retirar reserva. El filtro marginal no elimina el residual del balance. El portado de `roundTentative` y `replaySlice` ensaya redondeo a escala 1 y 0,5 de esquinas de al menos 60°, limitado por el radio mínimo y la certificación de los segmentos, en ataques laterales a Z final, enlaces con parada y tramos complementarios. No redondea descensos ni une fases con distinta reserva. Reevalúa el recorrido completo modificado sobre material inicial fresco, vuelve a comprobar accesos, enlaces, retirada y carga, y conserva el original si no cumple los criterios de aceptación internos. La selección usa residual, esquinas y coste equivalente, con avances de referencia internos todavía no aplicados a movimientos. El informe registra candidato y redondeos seleccionados. No se acredita cobertura exhaustiva, accesibilidad física ni fluidez universal. La validación funcional del redondeo está pendiente.

Siguiente tarea: portar la regulación efectiva de avance de `replaySlice` al recorrido real a Z final, preservando la histéresis y los avances configurables; validar el núcleo completo con el banco existente. Después, fase 3 multinivel y fase 4 integración en LaguCAM según el orden original. El usuario ha descartado adelantar la integración experimental al visor. Mantener el núcleo aislado, sin exportación CNC ni simulación NC a partir del recorrido CAM. No modificar contratos comunes sin una necesidad demostrada.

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
