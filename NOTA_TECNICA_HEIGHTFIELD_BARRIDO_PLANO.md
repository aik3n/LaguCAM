# Nota técnica — Optimización del barrido Heightfield con herramientas de base plana

**Proyecto:** LaguCAM  
**Estado:** propuesta de investigación; implementación aplazada  
**Fecha:** 2026-12-07  
**Referencia de código inspeccionada:** `c48a769842a98355745f473ed060868ba9ca57cf` (`src/sparse_material.rs`)

## 1. Objetivo

Investigar si el cálculo de material restante puede acelerarse aprovechando las regiones de altura constante de las fresas planas y toroidales, evitando cálculos geométricos redundantes y actualizaciones repetidas de material ya eliminado.

La hipótesis es que el incremento del diámetro de la herramienta no debería traducirse necesariamente en un incremento cuadrático del trabajo geométrico por movimiento. El objetivo es reducir el trabajo, no la resolución ni la precisión numérica.

No iniciar esta investigación hasta que la estrategia de desbaste esté suficientemente avanzada. Mantener el simulador actual como referencia.

## 2. Situación de partida

Heightfield representa el material mediante alturas Z en una rejilla XY dispersa organizada en teselas. Las alturas almacenadas son `f32` relativas al fondo del bruto; las coordenadas y los cálculos geométricos relevantes se realizan en `f64`.

El motor dispone de barrido continuo de segmentos, paralelización por teselas, poda geométrica y de alturas, y una vía híbrida para pasadas monótonas compatibles. En la revisión del commit de referencia, `apply_profiled_region()` recorre muestras candidatas mediante bucles XY y dispone de casos específicos según el perfil de herramienta. No se identificó en ese kernel un tratamiento general mediante intervalos planos o diferencias de barridos consecutivos.

Antes de experimentar, revisar el código vigente y comprobar qué vías se utilizan realmente con las herramientas de biblioteca (incluida la representación `CutterShape::Profile`). No asumir que una optimización observada en un caso especializado se aplica a todos los perfiles nominales.

## 3. Fundamento geométrico

### 3.1. Fresa plana a Z constante

Sea `R = D/2` el radio de la fresa, `L` la longitud de un segmento horizontal y `s` el paso de una rejilla XY uniforme.

La huella barrida por una fresa plana durante ese segmento es una cápsula: la unión de todos los discos de radio R centrados sobre el segmento.

```text
                  desplazamiento L
                  ───────────────►
              ╭───────────────────╮
            ╭─┤                   ├─╮
            │ ●───────────────────● │  diámetro D
            ╰─┤                   ├─╯
              ╰───────────────────╯
              disco inicial + barrido
```

Área del disco inicial: `A₀ = π R²`.

Área de la cápsula completa: `A = π R² + 2 R L`.

Si el disco inicial ya fue mecanizado a una cota igual o inferior a la del segmento, solo es necesario considerar la diferencia entre la cápsula y ese disco: `ΔA = 2 R L = D L`.

La fórmula corresponde al barrido **continuo**, no únicamente a la diferencia entre los discos de inicio y fin. Evaluar solo una circunferencia de grosor cero dejaría material interior sin actualizar.

Ejemplo idealizado, `s = 0,1 mm` y `L = 0,1 mm`:

| Diámetro | Muestras equivalentes del disco | Muestras equivalentes de la cápsula | Muestras equivalentes nuevas |
|---:|---:|---:|---:|
| 2 mm | 314 | 334 | 20 |
| 6 mm | 2.827 | 2.887 | 60 |
| 10 mm | 7.854 | 7.954 | 100 |
| 20 mm | 31.416 | 31.616 | 200 |
| 40 mm | 125.664 | 126.064 | 400 |

Son áreas divididas por `s²`, redondeadas; no son recuentos exactos de muestras discretas ni estimaciones de aceleración del motor real. El coste del kernel actual depende también de la longitud de los segmentos, las teselas, las podas y la distribución de material.

### 3.2. Fresa toroidal

Para una fresa toroidal de radio exterior `R` y radio de esquina `r`, con `0 < r < R`, el núcleo plano tiene radio `a = R - r`.

Perfil axial respecto a la punta, siendo `ρ` la distancia al eje:

- `h(ρ) = 0`, si `0 ≤ ρ ≤ a`.
- `h(ρ) = r - sqrt(r² - (ρ - a)²)`, si `a < ρ ≤ R`.
- Fuera de R no hay contacto nominal.

```text
             sección axial                 vista XY
          │                 │              ╭───────────╮
          ╰──╮           ╭──╯             │ ╭───────╮ │
             ╰───────────╯                 │ │ plano │ │
             ←── 2a ───→                   │ ╰───────╯ │
          ←────── 2R ──────→                ╰───────────╯
```

La fracción de superficie plana es `(R-r)²/R²`. Para D20 y r2 resulta un 64 %.

A Z constante, el núcleo plano barre una cápsula de radio a. En dicha región no es necesario resolver el perfil curvo. En la zona restante de la cápsula exterior, calcular la altura según la distancia mínima al segmento y el perfil toroidal. Una muestra alcanzada por el núcleo plano no necesita también evaluar la corona para ese mismo segmento horizontal.

No omitir la corona simplemente porque estuviera bajo la herramienta en el movimiento anterior: la altura de contacto puede disminuir al acercarse el eje. En rampas, incluso el mínimo aportado por la corona puede ser inferior al aportado por el núcleo plano en otro instante.

## 4. Líneas de investigación

### A. Actualización por intervalos de altura constante

Primera opción a evaluar por su sencillez y alcance limitado.

Para un disco centrado en `(xc, yc)`, calcular una sola vez por fila Y sus límites:

`x± = xc ± sqrt(R² - (y-yc)²)`.

Para un segmento horizontal, obtener los intervalos correspondientes a la cápsula completa. En pasadas paralelas a X, por ejemplo, se prolonga el intervalo del disco a lo largo del segmento. Los intervalos de una cápsula oblicua deben calcularse con su geometría real.

- Convertir los límites geométricos en índices XY, respetando las convenciones numéricas del kernel de referencia.
- Recortar por bruto y tesela.
- Aplicar `H[i] = min(H[i], Zrel)` en todo el intervalo interior.
- Evaluar las posibilidades de actualización de bloques o teselas completos, si su cobertura está demostrada.

No usar un `fill(Zrel)` incondicional: podría elevar material ya mecanizado a una cota inferior. El mínimo preserva el carácter irreversible de la eliminación de material.

La geometría puede pasar de un cálculo por muestra a un cálculo por fila; las escrituras interiores siguen siendo necesarias salvo que se puedan omitir o representar de forma equivalente. Valorar autovectorización después de medir el coste del recorrido de memoria.

### B. Especialización del núcleo plano toroidal

Reutilizar A para la cápsula interior de radio `R-r`; reservar la evaluación del perfil a las muestras de la cápsula exterior que no pertenezcan a la interior.

Validar la transición entre núcleo y corona y los casos límite admitidos por la biblioteca de herramientas. No introducir una segunda definición incompatible del perfil nominal.

### C. Barrido incremental a Z constante

Aprovechar la continuidad entre segmentos de una misma herramienta y cota. Una vez garantizado que la huella inicial de un segmento ya está a Z o por debajo, actualizar únicamente la superficie nueva barrida.

En cada fila se puede estudiar la diferencia entre los intervalos del barrido y la huella inicial. Para secuencias largas, investigar también la unión de cápsulas o la acumulación de intervalos por tesela y nivel.

La vía cronológica puede aprovechar el estado anterior confirmado. La vía de cálculo final por teselas no debe asumir que el segmento anterior se ha procesado: deberá demostrar la cobertura previa local o construir una unión geométrica equivalente.

La operación MIN permite reordenar y combinar aportaciones al **resultado final** cuando se conservan todas las contribuciones. La reproducción progresiva y sus checkpoints deben respetar los prefijos y fracciones temporales solicitados.

## 5. Restricciones y casos de respaldo

- Primera huella: actualizar toda la superficie afectada si no existe garantía de eliminación previa.
- Movimientos verticales o inclinados: usar inicialmente el kernel general. En un descenso, la superficie interior puede requerir una nueva reducción de altura.
- Cambios de herramienta, discontinuidades, fracciones de segmentos, saltos del cursor y cambios de estado: no reutilizar una garantía de cobertura que ya no sea válida.
- Mantener la semántica actual de qué movimientos retiran material, incluido el tratamiento de los rápidos y el estado del husillo.
- Conservar las convenciones de coordenadas, tolerancias de tangencia, recorte del bruto, longitud efectiva de corte y tratamiento de errores.
- Mantener la resolución XY, las alturas almacenadas en `f32` y la geometría en `f64`.
- Preservar el carácter disperso del Heightfield, el presupuesto de memoria, el paralelismo, la cancelación y la publicación de estados completos.
- No mezclar material CAM de planificación con material NC de simulación. Compartir únicamente el núcleo matemático cuando proceda.
- No introducir GPU, SIMD explícito ni cambios generales de arquitectura como requisito previo.

## 6. Validación experimental

Utilizar la vía general existente como referencia y complementar con resultados analíticos independientes. Comparar todas las muestras de altura resultantes; exigir igualdad cuando sea alcanzable y documentar explícitamente cualquier discrepancia numérica antes de aceptar una variante. No admitir sobremecanizado adicional ni ocultar diferencias mediante recortes o tolerancias arbitrarias.

| Grupo | Casos mínimos |
|---|---|
| Perfiles | Plana; toroidal con distintos radios de esquina; perfiles sin núcleo plano como regresión |
| Diámetros | D2, D6, D10, D20, D40 mm |
| Resoluciones XY | 0,5; 0,225; 0,1 mm; pasos efectivos distintos por eje si procede |
| Trayectorias | Disco inicial, segmentos cortos/largos, X/Y, oblicuos, zigzag, retorno exacto, cruce, discontinuidad |
| Variación Z | Nivel constante, descenso vertical, rampa ascendente y descendente, cambio de nivel |
| Material | Bruto virgen, material previamente rebajado, teselas parcialmente ocupadas, bordes y tangencias |
| Ejecución | Secuencial, teselas, híbrido cuando sea compatible, varios trabajadores, cancelación |
| Simulación | Resultado final, prefijos, reproducción fraccionaria, checkpoints y cambios de herramienta |

### Métricas

- Tiempo total y tiempo por fase, con y sin optimización.
- Muestras candidatas, evaluaciones geométricas y evaluaciones del perfil radial.
- Intervalos procesados, muestras comparadas/escritas, teselas omitidas o actualizadas.
- Memoria contabilizada y pico de RAM real cuando sea posible.
- Máxima diferencia de altura, número de muestras diferentes, material retirado adicional u omitido.

Ejecutar en release, con entradas idénticas, número de trabajadores registrado, calentamiento y varias repeticiones. Separar el coste de preparación del barrido. Incluir un desbaste real con muchas pasadas horizontales y comparar distintos diámetros manteniendo controladas las demás variables. Los contadores de geometría no sustituyen al tiempo total medido.

## 7. Orden propuesto y criterios de aceptación

1. Inspeccionar el kernel vigente y registrar una referencia reproducible.
2. Prototipar A de manera aislada, conservando el respaldo general.
3. Evaluar B reutilizando el tratamiento plano.
4. Estudiar C solo si las mediciones muestran que persiste un coste significativo de solapamiento entre segmentos.
5. Integrar exclusivamente las variantes que demuestren equivalencia y una mejora relevante en casos representativos, sin regresiones importantes en el resto.

**Decisión vigente:** investigación aplazada. No modificar Heightfield, simulación ni estrategias por esta nota. El orden A → B → C es una propuesta de evaluación, no una decisión de implementación definitiva. La viabilidad matemática no implica una aceleración real demostrada; el rendimiento y la compatibilidad con las vías existentes están pendientes de pruebas.
