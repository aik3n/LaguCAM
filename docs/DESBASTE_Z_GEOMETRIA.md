# Desbaste Z — preparación geométrica y material

Referencia del dominio continuo de `src/strategies/rough_z/geometry.rs`,
conservada para regresiones y futura validación geométrica. No describe una
segunda estrategia de producción: LaguCAM planifica el desbaste Z por
secciones horizontales 2D con proyección superior acumulada, trayectoria multinivel
y simulación experimental; la validación de la revisión 0.1.296 está pendiente.
Véase [PLAN_DESBASTE_Z.md](PLAN_DESBASTE_Z.md) para el alcance vigente.
Las consultas de contacto superior descritas a continuación pertenecen al
modelo continuo de referencia y no certifican el recorrido 2D publicado.

## Entradas físicas y protección

- Todas las longitudes están en mm en las coordenadas del modelo transformado.
  Se recibe la transformación afín del STL original y no la malla del visor.
  El futuro adaptador resolverá área de operación, bruto, espacio de trabajo y
  cajas de los obstáculos activos (su visibilidad no interviene).
- La punta de la herramienta se evalúa a una Z dentro del bruto y del intervalo
  Z de operación. Fresas planas y toroidales se planifican mediante el cilindro
  vertical de radio nominal R, sin alterar la geometría física de la herramienta.
- Para un centro XY se consulta el máximo Z de la geometría STL que cae en un
  disco de radio R + sobrematerial + reserva radial + margen numérico. Se usa
  `ContactSolver` con perfil plano; el sobrematerial también eleva la cota de
  protección. La reserva complementaria es exclusivamente radial. Se exige que
  la cota superior devuelta por el solver no exceda la Z de la punta.
- El espacio de trabajo XY contiene el disco físico completo. Las cajas de
  obstáculos cuya cara superior alcanza o supera Z bloquean su proyección XY
  ampliada por el radio físico. Esto incluye obstáculos suspendidos. El modelo
  superior se protege aunque no intersecte el plano horizontal del nivel.
- El área de operación delimita el material que se permite retirar. El centro
  puede salir del bruto dentro del espacio de trabajo; el material exterior al
  área, tanto XY como por encima de su Z superior, no se presupone retirado.
  Esto permite entradas laterales sin convertir el área por defecto (bruto) en
  una caja que impida mecanizar sus bordes. Una cota superior más baja que el
  material presente exige un estado de entrada compatible. El paso axial y la
  accesibilidad desde cotas superiores se validarán en fases posteriores.

## Representaciones separadas

El dominio geométrico se representa implícitamente por consultas de centros,
no por un polígono aproximado ni por un raster fijo. `classify_cell` amplía el
radio del disco por la máxima distancia del centro a las esquinas de la celda;
si acepta la envolvente, no se ha deducido espacio libre de una única muestra.
El rechazo de una celda no demuestra el rechazo de todos sus puntos; se puede
subdividir. La conectividad, los intervalos de pasada y las validaciones de
segmentos pertenecen a la fase 2.

El bruto original es una caja exacta y no requiere ninguna discretización.
`UpperHeightCells` permite ensayar material irregular con una rejilla de
columnas, de extensión igual al bruto, dimensiones explícitas, orden X rápido y
cotas superiores absolutas en f64. Cada altura debe ser una cota conservadora
para toda la celda (no solo una muestra central). La altura del fondo representa
una columna vacía; no hay valores desconocidos ni sustitución automática por el
bruto. La consulta de material usa el rectángulo completo de cada celda. La
rejilla recibida se toma prestada: no se duplica ni modifica.

Una altura por celda puede sobreestimar material, pero evita declarar retirado
material del que no se dispone de evidencia suficiente. El módulo no certifica
por sí mismo la procedencia ni la validez física de las alturas suministradas.
El adaptador del prefijo activo, la actualización por barridos físicos y la
invalidación se mantienen pendientes de la fase 5. No se consume simulación NC.
El perfil toroidal deberá respetarse en el material transferido entre operaciones.

La ventaja del dominio poligonal del laboratorio es disponer de intervalos de
pasada y topología explícita; requiere construir el contorno protegido de cada
nivel desde el STL y controlar los errores de offset y simplificación. Las
consultas continuas evitan esa conversión como fuente de autoridad geométrica.
El coste es consultar el índice al construir intervalos o refinar celdas. La
representación de material mediante alturas es adecuada para 2,5D, no representa
volúmenes con múltiples tramos verticales. La resolución se elegirá con pruebas
según herramienta, cobertura, precisión y presupuesto; no se hereda 0,25 mm.

## Resultados de consulta y tolerancias

| Resultado | Significado |
| --- | --- |
| `OutsideWorkspace` | No cabe toda la envolvente horizontal dentro del espacio de trabajo. |
| `Obstacle` | Interferencia posible con una caja activa en o por encima del nivel. |
| `ProtectedModel` | La cota superior de contacto excede el nivel. |
| `OutsideOperationMaterial` | La envolvente podría afectar material fuera del área XYZ. |
| `PossibleCut` | La envolvente es admisible según estas pruebas y podría alcanzar material a retirar. |
| `Transit` | La envolvente es admisible y no alcanza material presente según las entradas. |

`material_at_center` consulta por separado la presencia potencial dentro y fuera
del área, sin descontar el modelo ni inflar el radio físico por sobrematerial.
La presencia de material no prueba que exista una entrada realizable ni que la
carga resulte adecuada. En celdas, `PossibleCut` no afirma que todos los centros
corten material; `Transit` requiere ausencia de material en toda la envolvente.

El margen XY adicional es el mayor de 1e-6 mm y 64 veces epsilon de f64 por la
escala de la consulta. La cota superior del solver se compara sin restar una
tolerancia Z para aceptar interferencias; la igualdad exacta es admisible.
El solver BVH existente usa tolerancia de optimización de 1e-6 mm; estos valores
son guardas numéricas, no tolerancias metrológicas ni garantías físicas.

Se validan finitud y rango numérico, dimensiones, tipo de herramienta, cotas,
transformación, tamaño y alturas de la rejilla y cancelación cooperativa. Los
límites de memoria del índice STL se suministran por el llamante. La protección
contra escrituras concurrentes del STL en `ContactSolver` sigue siendo la de la
base existente: la apertura de ese servicio está disponible en Windows.
No se verifica estanqueidad del STL ni topología volumétrica de mallas dañadas,
ni mango, portaherramientas, cinemática de máquina o colisión completa.

## Regresiones previstas para aceptación

- Caja/isla y bruto, pendiente, terraza, cavidad, geometría superior, obstáculo
  suspendido, límites XY y Z, sobrematerial, reserva y equivalencia plana/toroidal.
- Material irregular por celdas, centro libre frente a celda no certificada,
  datos inválidos y cancelación. Comparación de referencia exhaustiva mediante
  el servicio geométrico plano analítico existente.
- STL binario sintético con el `ContactSolver` real, rotación, escala y
  traslación. Comprobar la misma geometría con la transformación del proyecto.
- Barrera de arquitectura y regresiones existentes. Rendimiento en STL grandes,
  resolución de material, cobertura y enlaces quedan pendientes de medición.
