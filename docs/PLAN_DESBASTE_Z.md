# Hoja de ruta — Desbaste por niveles Z

## Objetivo y alcance

Incorporar a LaguCAM una operación completa de desbaste de tres ejes sobre STL, desde el material de entrada hasta una trayectoria XYZ validada y su NC. Retirar material accesible respetando el modelo, sobrematerial, montaje, área y profundidad axial; favorecer continuidad, controlar la carga geométrica y reducir desplazamientos improductivos. La continuidad no es obligatoria cuando perjudica la validez o la cobertura. La carga estimada no equivale a fuerza, potencia ni garantía de carga constante.

Referencia funcional: [`lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html`](../lab/LaguCAM_Desbaste_Z_Entrada_helicoidal.html), blob Git `7ea1f60219d4fab3a81d22e839dfbccfea9a5d3d`. Base de aplicación: 0.1.267. El laboratorio admite cambios justificados mediante pruebas; no se exige una traducción literal. El informe incluido en el HTML es una referencia histórica, no una prueba nueva ni una certificación 3D.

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

Todas las fases están pendientes de implementación en LaguCAM. Cada fase puede requerir varias revisiones; no asignar números de versión por adelantado. La aceptación se basa en pruebas reproducibles, no solo en inspección visual.

| Fase | Entregable | Criterio de aceptación |
| --- | --- | --- |
| 1. Geometría y material | Dominio de centros a una Z desde STL y material inicial parametrizado | Casos analíticos: caja, isla, pendiente, terraza, cavidad, obstáculo, límites y sobrematerial; distinguir material a retirar y espacio de tránsito; rechazar datos no válidos |
| 2. Núcleo de un nivel | Pasadas X/Y, ambos sentidos, grafo, anticipación, giros, entradas, contorneado, carga y residual | Comparación con casos del HTML; verificar continuidad, cobertura accesible, interferencias, cambios de avance y entradas imposibles; probar bruto irregular |
| 3. Multinivel | Niveles, transiciones XYZ, entradas laterales, verticales, rampas, hélices, retirada final | Paso axial máximo respetado también sobre material irregular; validar barridos y accesos superiores; terrazas y pendientes; detenerse sin entrada viable |
| 4. Integración de operación | Parámetros, herramienta, persistencia, procedencia, cálculo cancelable, visualización y resultados | Calcular desde proyectos STL reales; comprobar invalidación, cancelación, límites de memoria y estados incompletos; primera integración puede limitarse al bruto original con opción restante no disponible explícitamente |
| 5. Material restante | Selector por operación y servicio de material CAM acumulado | Desbastes sucesivos con herramientas distintas; respetar perfil físico real, orden y activación; invalidar resultados dependientes y rechazar prefijos ausentes o inválidos; sin sustitución silenciosa por bruto original |
| 6. NC y aceptación final | Conversión de curvas, validación final, simulación y optimización | Comparar recorrido neutral con NC interpretado, avances y redondeos; comprobar errores de discretización, cobertura, recursos y regresiones; evaluar elegibilidad de exportación |

### Fase 1 — primera tarea

Definir entradas geométricas efectivas y sistema de coordenadas. Obtener la protección conservadora de la herramienta a la cota elegida, teniendo en cuenta la geometría superior, no solo la intersección horizontal del STL. Distinguir dominio de centros, material real y obstáculos. Probar con geometrías sintéticas y transformaciones del proyecto; registrar tolerancias y límites de la representación. No generar todavía una trayectoria completa ni modificar la UI. Proponer representación de alturas para intercambio de material, contrastándola con dominios poligonales; no fijar una resolución de 0,25 mm por herencia del laboratorio.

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
