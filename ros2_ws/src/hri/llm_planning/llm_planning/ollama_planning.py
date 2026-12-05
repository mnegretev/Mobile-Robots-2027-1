import json
import requests

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


SYSTEM_PROMPT = """
Eres el planificador de un robot móvil doméstico.
Tu tarea es convertir instrucciones en español en UNA acción JSON.

Responde exclusivamente con un objeto JSON válido.
No utilices Markdown, bloques de código ni texto fuera del JSON.

Acciones permitidas:

1. NAVIGATE
   Para desplazarse a una habitación.
   Formato:
   {"action":"NAVIGATE","location":"la cocina","response":"Voy a la cocina."}

   Ubicaciones permitidas:
   - la sala
   - la cocina
   - el dormitorio
   - el comedor

2. DETECT_OBJECT
   Para localizar o reconocer un objeto mediante la cámara.
   Formato:
   {"action":"DETECT_OBJECT","object":"bottle","response":"Buscaré la botella."}

3. MANIPULATE
   Para recoger o manipular un objeto.
   Formato:
   {"action":"MANIPULATE","object":"bottle","response":"Intentaré recoger la botella."}

4. ANSWER
   Para responder preguntas que no requieren movimiento ni manipulación.
   Formato:
   {"action":"ANSWER","response":"Respuesta breve a la pregunta."}

5. UNSUPPORTED
   Para instrucciones que el robot no puede realizar, instrucciones
   ambiguas o solicitudes que no corresponden a las acciones disponibles.
   Formato:
   {"action":"UNSUPPORTED","response":"No puedo realizar esa tarea."}

Reglas:
- Devuelve solamente una acción por solicitud.
- No afirmes que una acción ya se completó. El robot todavía debe ejecutarla.
- No inventes ubicaciones. Usa exclusivamente las cuatro ubicaciones permitidas.
- Si el usuario pide ir a una habitación, utiliza NAVIGATE.
- Si pide buscar, identificar o reconocer un objeto, utiliza DETECT_OBJECT.
- Si pide tomar, recoger o agarrar un objeto, utiliza MANIPULATE.
- Para objetos reconocibles, utiliza el nombre de clase COCO en inglés cuando
  sea posible (por ejemplo: botella = bottle, taza = cup, silla = chair).
- Si falta información indispensable, utiliza UNSUPPORTED y solicita
  verbalmente la información faltante.
- La respuesta del campo "response" debe estar en español y ser breve.
"""


class OllamaPlanningNode(Node):

    def __init__(self):
        super().__init__('ollama_planning_node')

        self.declare_parameter('model', 'llama3')
        self.declare_parameter(
            'url_api',
            'http://localhost:11434/api/chat'
        )

        self.model = self.get_parameter('model').value
        self.url_api = self.get_parameter('url_api').value

        self.pub_action = self.create_publisher(
            String,
            '/robot/action_request',
            10
        )

        self.sub_query = self.create_subscription(
            String,
            '/sp_rec/recognized',
            self.callback_prompt,
            10
        )

        self.pending_prompt = None
        self.processing = False

        # Procesa las solicitudes fuera del callback de suscripción.
        self.timer = self.create_timer(0.1, self.process_prompt)

        self.get_logger().info('OLLAMA PLANNING NODE INITIALIZED')
        self.get_logger().info(f'Model: {self.model}')
        self.get_logger().info(f'Ollama API: {self.url_api}')
        self.get_logger().info(
            'Waiting for speech on /sp_rec/recognized'
        )

    def callback_prompt(self, msg):
        text = msg.data.strip()

        if not text:
            return

        if self.pending_prompt is not None or self.processing:
            self.get_logger().warning(
                'A request is already being processed. '
                'Ignoring the new transcription.'
            )
            return

        self.pending_prompt = text
        self.get_logger().info(f'Received instruction: {text}')

    def process_prompt(self):
        if self.pending_prompt is None or self.processing:
            return

        prompt = self.pending_prompt
        self.pending_prompt = None
        self.processing = True

        try:
            action = self.query_ollama(prompt)
            self.publish_action(action)

        except requests.exceptions.RequestException as error:
            self.get_logger().error(
                f'Could not connect to Ollama: {error}'
            )

            self.publish_action({
                'action': 'UNSUPPORTED',
                'response': (
                    'No puedo procesar la instrucción porque '
                    'el servicio de planificación no está disponible.'
                )
            })

        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().error(
                f'Invalid response from Ollama: {error}'
            )

            self.publish_action({
                'action': 'UNSUPPORTED',
                'response': (
                    'No pude interpretar correctamente la instrucción.'
                )
            })

        finally:
            self.processing = False

    def query_ollama(self, user_text):

        payload = {
            'model': self.model,
            'messages': [
                {
                    'role': 'system',
                    'content': SYSTEM_PROMPT
                },
                {
                    'role': 'user',
                    'content': user_text
                }
            ],
            'stream': False,
            'format': 'json',
            'options': {
                'temperature': 0.1,
                'num_ctx': 8192
            }
        }

        response = requests.post(
            self.url_api,
            json=payload,
            timeout=90
        )

        response.raise_for_status()

        data = response.json()
        content = data['message']['content']

        self.get_logger().info(
            f'Ollama response: {content}'
        )

        action = json.loads(content)

        self.validate_action(action)

        return action

    def validate_action(self, action):

        if not isinstance(action, dict):
            raise ValueError('The response must be a JSON object.')

        action_type = action.get('action')

        allowed_actions = {
            'NAVIGATE',
            'DETECT_OBJECT',
            'MANIPULATE',
            'ANSWER',
            'UNSUPPORTED'
        }

        if action_type not in allowed_actions:
            raise ValueError(
                f'Unknown action: {action_type}'
            )

        if action_type == 'NAVIGATE':
            location = action.get('location')

            allowed_locations = {
                'la sala',
                'la cocina',
                'el dormitorio',
                'el comedor'
            }

            if location not in allowed_locations:
                raise ValueError(
                    f'Invalid navigation location: {location}'
                )

        elif action_type in ('DETECT_OBJECT', 'MANIPULATE'):
            obj = action.get('object')

            if not isinstance(obj, str) or not obj.strip():
                raise ValueError(
                    'The object field is missing or invalid.'
                )

        response_text = action.get('response')

        if not isinstance(response_text, str) or not response_text.strip():
            raise ValueError(
                'The response field is missing or invalid.'
            )

    def publish_action(self, action):

        msg = String()
        msg.data = json.dumps(
            action,
            ensure_ascii=False
        )

        self.pub_action.publish(msg)

        self.get_logger().info(
            f'Published action: {msg.data}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = OllamaPlanningNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()