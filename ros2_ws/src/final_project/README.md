# Proyecto final: robot de servicio que obedece órdenes por voz

El nodo `voice_commander` integra todo lo que hiciste en el curso. El usuario habla, Whisper
transcribe, el nodo interpreta la orden y la ejecuta con tus nodos. Piper responde con voz.
Si la orden no se puede cumplir, el robot explica por qué.

```
 micrófono ─▶ faster_whisper_asr ─▶ /sp_rec/recognized ─▶ ┌──────────────────┐ ─▶ /tts_query ─▶ Piper ─▶ bocina
                                                          │ voice_commander  │
            /final_project/text_command (pruebas) ──────▶ │  nlu.py (reglas) │
                                                          │  + Ollama (opc.) │
                                                          └──┬───┬───┬───┬───┘
        /path_planning/plan_path (A*) + /goal_pose ◀─────────┘   │   │   └──▶ preguntas (local / LLM)
        ─▶ pure_pursuit ─▶ /navigation/goal_reached              │   └──────▶ /manipulation/ik_pose2pose
        /vision/recognize_object(s) (YOLO) ◀─────────────────────┘           + /xarm6_traj_controller/joint_trajectory
```

| Habilidad | Ejemplos de órdenes | Qué se ve en el simulador / RViz |
|---|---|---|
| Navegar | "Ve a la cocina", "Dirígete a la mesa de la cocina", "Regresa al punto de inicio" | Ruta A* y ruta suavizada en RViz, el robot se mueve en Gazebo |
| Planear ruta | "¿Qué tan lejos está el balcón?" | Ruta en `/final_project/planned_path` y su longitud en metros, sin moverse |
| Reconocer | "¿Qué ves?", "Busca la mostaza", "¿Ves la taza?" | Imagen con cajas en `/final_project/detections` y esferas en `/final_project/objects` |
| Manipulador | "Levanta el brazo", "Extiende el brazo", "Brazo a la izquierda", "Baja el brazo", "Saluda" | El xArm se mueve en Gazebo |
| Alcanzar | "Toma la mostaza", "Acerca la mano a la taza" | Reconoce el objeto, lo transforma al marco `link_base`, resuelve IK y mueve el brazo |
| Preguntas | "¿Cómo te llamas?", "¿Qué puedes hacer?", "¿Dónde estás?", "¿Dónde está la leche?", "¿Qué viste?", "¿Qué hora es?" | Respuesta hablada y texto sobre el robot en RViz |
| Compuestas | "Ve a la zapatera y luego busca la taza" | Ejecuta los pasos en orden y se detiene si uno falla |
| Rechazos | "Ve al baño", "Vuela", "Busca el martillo", "Abre la puerta", "Levanta la mesa" | Explica por qué no puede hacerlo |
| Memoria | "Guarda este lugar como estudio" | Guarda la pose actual en `~/.ros/final_project_locations.yaml` |

## 1. Instalación

Copia esta carpeta sobre `ros2_ws/src/final_project` de tu rama. Los únicos archivos
que se modificaron son `setup.py`, `package.xml` y el launch. El resto es nuevo.

```bash
pip install requests pyyaml --break-system-packages   # normalmente ya están instalados
cd ~/Mobile-Robots-2027-1/ros2_ws
colcon build --packages-select final_project
source install/setup.bash
```

Requisitos que ya debes tener del curso:
- `speech2text` (faster-whisper + pyaudio) y `text2speech` (Piper con `es_MX-claude-high.onnx` en `text2speech/models`).
- Tu nodo YOLO en `obj_recognizer` y tu IK en `ik_numeric` ya resueltos.
- Opcional: Ollama con `llama3` (`ollama pull llama3`) para preguntas abiertas y para entender órdenes que las reglas no reconocen. Sin Ollama todo lo demás funciona.

**Revisa los nombres de tus ejecutables.** En la rama del repositorio, `obj_recognizer/setup.py` solo
registra `obj_recognizer_solved` e `ik_numeric` registra `nr`. Si los tuyos se llaman distinto,
pásalos al launch: `vision_exec:=obj_recognizer_solved ik_exec:=nr_solved`.

## 2. Ejecución

```bash
# Terminal 1: simulador
ros2 launch house_simul house_simul.launch.py
# Terminal 2: todo lo demás (navegación, IK, YOLO, Whisper, Piper, voice_commander)
ros2 launch final_project final_project.launch.py
#   use_llm:=false               si no tienes Ollama
#   vision_exec:=<tu_ejecutable> si tu nodo YOLO tiene otro nombre
```

Al arrancar, el robot dice: *"Hola, soy Lira. Estoy lista para recibir órdenes."*

**Probar sin micrófono** (útil para depurar):
```bash
ros2 launch final_project final_project.launch.py speech:=false
ros2 topic pub --once /final_project/text_command std_msgs/msg/String "data: 've a la cocina y busca la mostaza'"
```

**Pruebas del intérprete** (no requieren ROS): `python3 -m pytest test/test_nlu.py`

## 3. Displays de RViz para el video

Agrégalos al RViz que abre el launch y guarda la configuración con *File → Save Config*:

| Display | Tópico | Para qué |
|---|---|---|
| Path | `/path_planning/path` (rojo) y `/path_planning/smoothed_path` (verde) | Ruta A* y ruta suavizada |
| Path | `/final_project/planned_path` | Ruta de la pregunta "¿qué tan lejos…?" |
| MarkerArray | `/final_project/places` (Durability: *Transient Local*) | Flechas y nombres de los lugares conocidos |
| Marker | `/final_project/hri_text` | Lo que dijo el usuario y lo que respondió el robot, sobre el robot |
| MarkerArray | `/final_project/objects` | Esfera y nombre del objeto reconocido |
| Image | `/final_project/detections` | Imagen de la cámara con las cajas de YOLO |
| Image | `/camera/color/image_raw` | Cámara en vivo |

## 4. Ajustes antes de grabar (importante)

1. **Coordenadas de los lugares.** Las de `config/knowledge.yaml` las calculé a partir de `house.world`,
   no en tu simulador. Para corregirlas, lleva el robot con la GUI a cada lugar y di
   *"Guarda este lugar como cocina"*. Se guarda en `~/.ros/final_project_locations.yaml`
   y tiene prioridad sobre el YAML. No uses yaw de exactamente ±3.14, porque `pure_pursuit` compara el
   ángulo final sin envolverlo.
2. **Etiquetas de YOLO.** En `objects:` → `yolo:` van los nombres que regresa tu `obj_recognizer`
   (COCO: `cup`, `bottle`, `chair`, `couch`, `tv`, `refrigerator`, `bed`, `vase`, `sports ball`…). Se prueban en orden.
   Si tu modelo es COCO, la lata y la mostaza probablemente salgan como `bottle` o `cup`.
3. **Poses del brazo.** Las de `arm_poses:` están dentro de los límites del xArm6, pero ajústalas
   con los controles de la GUI si quieres que se vean mejor. `navegacion` es la pose del botón *Navigate* de la GUI.
4. **Marco de los objetos.** Si tu YOLO no llena `obj.header.frame_id`, el nodo usa el parámetro
   `object_frame` (`diff_base_with_xarm/link6/cameradepth`, el `frame_id` de la nube del puente). Verifícalo con
   `ros2 topic echo /camera/depth/points --field header`.
5. **Alcanzar objetos.** "Toma la X" no cierra una pinza: el simulador se lanza sin gripper (`add_gripper` es falso por defecto),
   así que el robot acerca la mano a 8 cm del objeto. Si la IK no tiene solución, el robot dice
   que el objeto está fuera de su alcance. Eso también cuenta como respuesta de que no puede.
6. **Eco de la voz.** El nodo ignora lo que Whisper transcribe mientras el robot habla y cualquier frase
   muy parecida a la última que dijo. Aun así, usa audífonos o baja el volumen de la bocina. Si hay
   mucho ruido, activa una palabra de activación: `ros2 param set /voice_commander wake_word robot`.

## 5. Archivos

```
final_project/
├── final_project/nlu.py              Intérprete de lenguaje natural (reglas en español, sin ROS)
├── final_project/voice_commander.py  Nodo principal: habilidades, voz, RViz y Ollama
├── config/knowledge.yaml             Lugares, objetos, poses del brazo y acciones imposibles
├── launch/final_project.launch.py    Lanza navegación, IK, YOLO, Whisper, Piper y voice_commander
├── test/test_nlu.py                  36 pruebas del intérprete
└── video/                            Guion, subtítulos (.srt), portada y diagrama
```

En cada ejecución, el nodo escribe un archivo `~/final_project_logs/dialogo_<fecha>.srt` con todo lo
que se dijo y cada evento (ruta A* de X m, objeto reconocido, IK resuelta…), con tiempos
contados desde que arrancó el nodo. Puedes importarlo en tu editor de video como pista de subtítulos
y desplazarlo para que coincida con la grabación.
