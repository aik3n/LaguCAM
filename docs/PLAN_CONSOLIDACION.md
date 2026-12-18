# LaguCAM — plan de consolidación del producto

## Objetivo vigente

Consolidar LaguCAM como CAM funcional, estable y ampliable para fresado CNC de tres ejes sobre STL. Mantener operativas e independientes las dos estrategias existentes: acabado paralelo y desbaste por niveles Z. No introducir nuevas estrategias ni funcionalidades experimentales hasta completar la consolidación.

## Hoja de ruta

La lista establece objetivos, no acredita que estén pendientes en su totalidad ni que estén completados. La auditoría inicial determinará el estado real de cada punto.

1. [ ] **Auditoría del código:** identificar dependencias, duplicidades, deuda técnica y componentes pendientes.
2. [ ] **Desacoplamiento de módulos:** independizar geometría, estrategias, trayectorias, simulación, interfaz y postprocesado.
3. [ ] **Gestión de proyectos:** consolidar creación, guardado, apertura y recuperación de proyectos.
4. [ ] **Importación de geometría:** garantizar importación, validación y posicionamiento de modelos STL.
5. [ ] **Configuración del mecanizado:** consolidar bruto, sistema de coordenadas, límites y planos de seguridad.
6. [ ] **Biblioteca de herramientas:** completar gestión de herramientas y parámetros tecnológicos.
7. [ ] **Gestión de operaciones:** crear, editar, duplicar, eliminar, ordenar y recalcular operaciones.
8. [ ] **Acabado paralelo:** consolidar la estrategia existente y corregir deficiencias verificadas.
9. [ ] **Desbaste por niveles Z:** consolidar la segunda estrategia y garantizar su funcionamiento independiente.
10. [ ] **Material residual:** transmitir el estado de material CAM entre operaciones cuando corresponda, separado del simulador NC.
11. [ ] **Validación de trayectorias:** verificar límites, colisiones, penetraciones y movimientos inseguros dentro del alcance validado.
12. [ ] **Calidad de trayectorias:** mejorar continuidad, suavidad y fluidez de movimientos.
13. [ ] **Simulación:** consolidar retirada de material, navegación temporal y detección de incidencias.
14. [ ] **Postprocesadores:** consolidar arquitectura independiente y configurable para controles CNC.
15. [ ] **Exportación NC:** garantizar generación de programas válidos conforme a las políticas de exportación y validación aplicables.
16. [ ] **Interfaz:** unificar controles, diálogos, iconografía y comportamiento.
17. [ ] **Experiencia de usuario:** simplificar flujo de trabajo y mejorar respuesta de la aplicación.
18. [ ] **Gestión de errores:** proporcionar mensajes comprensibles y mecanismos de recuperación.
19. [ ] **Rendimiento:** optimizar tiempos de cálculo, memoria y procesamiento en segundo plano.
20. [ ] **Pruebas automatizadas:** consolidar pruebas unitarias, de integración y regresión.
21. [ ] **Validación práctica:** verificar el flujo completo con piezas representativas y pruebas de mecanizado autorizadas por el usuario.
22. [ ] **Documentación técnica:** mantener arquitectura y criterios de desarrollo actualizados.
23. [ ] **Documentación de usuario:** elaborar manual y ejemplos prácticos.
24. [ ] **Distribución:** preparar instalador, versiones y actualizaciones.
25. [ ] **Versión estable:** publicar una primera versión completa con funcionalidades verificadas.

## Criterios de ejecución

- Empezar por la auditoría del código real; determinar qué está resuelto, qué requiere validación y qué falta.
- Respetar [AGENTS.md](../AGENTS.md) y [RESPONSABILIDADES_CAM_NC.md](RESPONSABILIDADES_CAM_NC.md).
- Desacoplar solo cuando aporte valor; priorizar independencia de estrategias sobre reutilización y conservar algoritmos operativos salvo defecto justificado.
- Mantener la aplicación operativa tras cada cambio; trabajar en iteraciones pequeñas con pruebas y commits independientes.
- La simulación y las verificaciones parciales no certifican seguridad física. No habilitar exportación ni mecanizado sin la validación y autorización correspondientes.

## Siguiente paso

Auditar el estado real del repositorio y contrastarlo con esta hoja de ruta antes de modificar código. Actualizar los estados únicamente con evidencia de implementación y validación.
