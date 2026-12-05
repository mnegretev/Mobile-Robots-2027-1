# Guion del video (≈ 5 min)

**Montaje sugerido:** Gazebo grande a la izquierda y RViz a la derecha, con la imagen
`/final_project/detections` en una esquina. Abajo, una franja con los subtítulos.
Graba con OBS (pantalla y micrófono) para que se escuchen tu voz y la del robot.

Los subtítulos explicativos ya están en `subtitulos.srt`. El nodo además genera
`~/final_project_logs/dialogo_<fecha>.srt` con lo que dijeron tú y el robot.
Puedes usar las dos pistas en tu editor (Shotcut, Kdenlive, DaVinci o CapCut).

| # | Tiempo | Lo que dices | Lo que debe verse | Resultado que hay que resaltar |
|---|---|---|---|---|
| 0 | 0:00–0:06 | — | `portada.png` | Título, nombre, curso |
| 1 | 0:06–0:20 | — | `arquitectura.png` | Voz → Whisper → intérprete → habilidades → Piper |
| 2 | 0:20–0:35 | (arranque) | Terminales con el launch. El robot dice "Hola, soy Lira…" | Todos los nodos activos |
| 3 | 0:35–0:55 | "¿Cómo te llamas?" / "¿Qué puedes hacer?" | Texto sobre el robot en RViz | **Contestar preguntas** |
| 4 | 0:55–1:15 | "¿Qué tan lejos está la mesa de la cocina?" | Ruta en RViz, el robot no se mueve | **Ruta planeada con A\*** y su longitud |
| 5 | 1:15–2:00 | "Ve a la mesa de la cocina" | Ruta A* (roja) y suavizada (verde); el robot avanza en Gazebo (acelera el video ×4) | **Navegar a un punto**, "Llegué…" |
| 6 | 2:00–2:20 | "¿Qué ves?" | Imagen con cajas de YOLO | **Objetos reconocidos** con su confianza |
| 7 | 2:20–2:40 | "Busca la mostaza" | Caja verde y esfera en RViz | Objeto y distancia a la cámara |
| 8 | 2:40–3:05 | "Toma la mostaza" | El brazo se acerca al objeto | **Mover el manipulador** con IK |
| 9 | 3:05–3:25 | "Levanta el brazo" → "Saluda" → "Baja el brazo" | El xArm se mueve | Poses articulares |
| 10 | 3:25–4:00 | "Ve a la zapatera y luego busca la taza" | Navega y reconoce sin otra orden | Orden compuesta |
| 11 | 4:00–4:40 | "Ve al baño" · "Vuela" · "Busca el martillo" · "Abre la puerta" | El robot no se mueve y explica | **Indica que no puede**, y por qué |
| 12 | 4:40–4:55 | "¿Dónde estás?" · "¿Qué viste?" | Respuesta con coordenadas y objetos vistos | Memoria del estado |
| 13 | 4:55–5:05 | — | Lámina final | Resumen de habilidades |

### Consejos de producción
- Habla claro y espera a que el robot termine de hablar antes de dar otra orden (el nodo ignora lo que oye mientras habla).
- En navegación, deja ver primero que aparece la ruta y luego acelera el trayecto.
- Haz zoom (o un recuadro) sobre la imagen con detecciones cuando reconozca algo.
- Graba cada escena por separado y elige la mejor toma. Si Whisper transcribe mal una frase, repite la toma.
- Exporta en 1080p, 30 fps, H.264.
