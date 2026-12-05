#
# MOBILE ROBOTS - FI-UNAM, 2027-1
# FINAL PROJECT - Natural language understanding (Spanish)
#
# Converts a sentence (as transcribed by Whisper) into one or more
# Intent objects. It does NOT depend on ROS, so it can be tested with:
#     python3 -m pytest test/test_nlu.py
#
import re
import unicodedata
from dataclasses import dataclass, field
from typing import List, Optional


def normalize(text: str) -> str:
    """Lowercase, remove accents and punctuation, collapse spaces."""
    text = unicodedata.normalize('NFD', text.lower())
    text = ''.join(c for c in text if unicodedata.category(c) != 'Mn')
    text = re.sub(r'[^a-z0-9\s]', ' ', text)
    return re.sub(r'\s+', ' ', text).strip()


def contains(text: str, phrase: str) -> bool:
    """True if 'phrase' appears in 'text' as complete words."""
    return re.search(r'\b' + re.escape(phrase) + r'\b', text) is not None


def contains_any(text: str, phrases) -> bool:
    return any(contains(text, p) for p in phrases)


@dataclass
class Intent:
    action: str                    # navigate, recognize, find, reach, arm, wave,
                                   # distance, question, remember, impossible,
                                   # unknown_place, unknown_object, unknown
    place: Optional[str] = None    # key of a location in the knowledge base
    obj: Optional[str] = None      # key of an object in the knowledge base
    pose: Optional[str] = None     # key of an arm pose
    topic: Optional[str] = None    # question type
    text: str = ''                 # original (normalized) text
    reply: str = ''                # predefined answer (impossible actions)
    unknown_word: str = ''         # unknown place/object mentioned
    extra: dict = field(default_factory=dict)


NAV_VERBS = ['ve', 'vete', 'ir', 'vaya', 'vayas', 'anda', 'camina', 'dirigete', 'navega',
             'muevete', 'desplazate', 'regresa', 'vuelve', 'llevame', 'acercate', 'avanza',
             'puedes ir', 'podrias ir', 'quiero que vayas', 've hacia']
RECOG_PHRASES = ['que ves', 'que objetos', 'que hay enfrente', 'que hay frente', 'que hay en la mesa',
                 'que tienes enfrente', 'que tienes frente', 'reconoce', 'identifica', 'que observas',
                 'describe lo que ves', 'que hay aqui', 'mira lo que hay', 'que estas viendo']
FIND_VERBS = ['busca', 'buscar', 'encuentra', 'encontrar', 'localiza', 'localizar', 'mira',
              'observa', 'ves', 'ubica', 'detecta', 'reconoce', 'identifica']
REACH_VERBS = ['toma', 'tomar', 'agarra', 'agarrar', 'alcanza', 'alcanzar', 'toca', 'tocar',
               'recoge', 'recoger', 'acerca la mano', 'acerca el brazo', 'acerca tu mano',
               'acerca tu brazo', 'senala', 'apunta', 'trae', 'traeme', 'dame', 'pasame']
ARM_WORDS = ['brazo', 'mano', 'manipulador', 'pinza']
WAVE_WORDS = ['saluda', 'saludame', 'saludar', 'di adios', 'despidete', 'mueve la mano para saludar']
DISTANCE_PHRASES = ['que tan lejos', 'a que distancia', 'cuanto falta', 'cuantos metros',
                    'que distancia', 'cual es la distancia', 'que tan cerca', 'calcula la ruta',
                    'planea una ruta', 'planea la ruta', 'cual es la ruta', 'como llego']
REMEMBER_PHRASES = ['guarda este lugar como', 'recuerda este lugar como', 'memoriza este lugar como',
                    'este lugar se llama', 'guarda esta posicion como', 'aqui es']
QUESTION_STARTS = ['que', 'cual', 'cuales', 'como', 'quien', 'quienes', 'donde', 'cuando', 'cuanto',
                   'cuantos', 'cuantas', 'por que', 'porque', 'sabes', 'puedes decirme', 'dime',
                   'me puedes decir', 'conoces', 'eres', 'tienes', 'hay', 'explica', 'explicame']

QUESTION_TOPICS = [
    ('name',         ['como te llamas', 'cual es tu nombre', 'quien eres', 'tu nombre', 'presentate']),
    ('capabilities', ['que puedes hacer', 'que sabes hacer', 'cuales son tus habilidades', 'para que sirves',
                      'que haces', 'en que me puedes ayudar', 'que tareas']),
    ('places',       ['que lugares conoces', 'a donde puedes ir', 'que lugares', 'cuales lugares',
                      'que cuartos', 'que habitaciones']),
    ('objects',      ['que objetos conoces', 'que objetos puedes reconocer', 'que cosas conoces',
                      'que puedes reconocer', 'que cosas puedes reconocer']),
    ('where_am_i',   ['donde estas', 'en donde estas', 'en que lugar estas', 'cual es tu posicion',
                      'donde te encuentras', 'en que cuarto estas']),
    ('last_seen',    ['que viste', 'que encontraste', 'que reconociste', 'que fue lo ultimo que viste']),
    ('time',         ['que hora es', 'me dices la hora', 'dime la hora']),
    ('date',         ['que dia es', 'que fecha es', 'cual es la fecha', 'dime la fecha']),
    ('how_are_you',  ['como estas', 'como te sientes', 'que tal estas']),
    ('creator',      ['quien te hizo', 'quien te creo', 'quien te programo', 'quien te construyo',
                      'quienes te programaron']),
    ('arm_info',     ['cuantas articulaciones', 'cuantos grados de libertad', 'que brazo tienes']),
    ('thanks',       ['gracias', 'muchas gracias']),
    ('greeting',     ['hola', 'buenos dias', 'buenas tardes', 'buenas noches']),
]

SPLIT_RE = re.compile(r'\s+(?:y luego|y despues|luego|despues|y entonces|y)\s+')
UNKNOWN_PLACE_RE = re.compile(
    r'\b(?:a|al|hacia|hasta|para)\s+(?:la|el|los|las|mi|tu)?\s*([a-z]+(?:\s(?:de|del)\s[a-z]+)?)')
ARTICLE_OBJ_RE = re.compile(r'\b(?:la|el|los|las|un|una|unos|unas|mi|tu)\s+([a-z]+)')


class NLU:
    def __init__(self, knowledge: dict):
        self.kb = knowledge
        self.locations = knowledge.get('locations', {})
        self.objects = knowledge.get('objects', {})
        self.arm_poses = knowledge.get('arm_poses', {})
        self.impossible = knowledge.get('impossible', [])
        self._build_alias_tables()

    def _build_alias_tables(self):
        def table(d):
            out = []
            for key, val in d.items():
                aliases = [key.replace('_', ' ')] + list(val.get('aliases', []))
                for a in aliases:
                    out.append((normalize(a), key))
            out.sort(key=lambda t: -len(t[0]))   # longest alias first
            return out
        self.place_aliases = table(self.locations)
        self.object_aliases = table(self.objects)
        self.pose_aliases = table(self.arm_poses)

    def add_location(self, key, value):
        self.locations[key] = value
        self._build_alias_tables()

    # --- entity extraction ------------------------------------------------
    @staticmethod
    def _find(text, aliases):
        for alias, key in aliases:
            if alias and contains(text, alias):
                return key
        return None

    def find_place(self, text):
        return self._find(text, self.place_aliases)

    def find_object(self, text):
        return self._find(text, self.object_aliases)

    def find_pose(self, text):
        return self._find(text, self.pose_aliases)

    # --- main entry point -------------------------------------------------
    def parse(self, sentence: str) -> List[Intent]:
        text = normalize(sentence)
        if not text:
            return []
        # Composite orders: "ve a la cocina y busca la mostaza"
        pieces = [p for p in SPLIT_RE.split(text) if p]
        if len(pieces) > 1:
            intents = [self.parse_single(p) for p in pieces]
            if all(i.action not in ('unknown',) for i in intents):
                return intents
        return [self.parse_single(text)]

    def parse_single(self, text: str) -> Intent:
        text = normalize(text)
        for prefix in ['robot ', 'oye ', 'por favor ', 'porfavor ', 'quiero que ', 'podrias ',
                       'puedes ', 'me puedes ', 'necesito que ']:
            if text.startswith(prefix) and len(text) > len(prefix) + 2:
                text = text[len(prefix):]
        text = re.sub(r'\s+por favor$', '', text)

        # 1. Remember the current place
        for p in REMEMBER_PHRASES:
            if contains(text, p):
                name = text.split(p, 1)[1].strip()
                name = re.sub(r'^(la|el|los|las)\s+', '', name)
                return Intent('remember', text=text, unknown_word=name)

        # 2. Impossible actions (defined in the knowledge base)
        for item in self.impossible:
            if contains_any(text, [normalize(p) for p in item.get('patterns', [])]):
                return Intent('impossible', text=text, reply=item.get('reply', ''))

        place = self.find_place(text)
        obj = self.find_object(text)

        # 3. Where is an object?
        if (contains(text, 'donde esta') or contains(text, 'donde estan') or contains(text, 'donde hay')) and obj:
            return Intent('question', topic='where_object', obj=obj, text=text)

        # 4. Distance / route questions
        if contains_any(text, DISTANCE_PHRASES):
            if place:
                return Intent('distance', place=place, text=text)
            return Intent('unknown_place', text=text, unknown_word=self._guess_unknown_place(text))

        # 5. Recognition of everything in front of the robot
        if contains_any(text, RECOG_PHRASES) and not obj:
            return Intent('recognize', text=text)

        # 6. Reach an object with the arm
        if contains_any(text, REACH_VERBS):
            if obj:
                return Intent('reach', obj=obj, text=text)
            if not contains_any(text, ARM_WORDS):
                return Intent('unknown_object', text=text, unknown_word=self._guess_unknown_object(text))

        # 7. Find / recognize a specific object
        if contains_any(text, FIND_VERBS) and not contains_any(text, ARM_WORDS):
            if obj:
                return Intent('find', obj=obj, place=place, text=text)
            if not place:
                return Intent('unknown_object', text=text, unknown_word=self._guess_unknown_object(text))

        # 8. Arm
        if contains_any(text, WAVE_WORDS):
            return Intent('wave', text=text)
        pose = self.find_pose(text)
        if contains_any(text, ARM_WORDS) or (pose and self._pose_is_explicit(text, pose)):
            if pose:
                return Intent('arm', pose=pose, text=text)
            return Intent('unknown_pose', text=text)

        # 9. Navigation
        if place and (contains_any(text, NAV_VERBS) or text.startswith('a ') or text.startswith('al ')):
            return Intent('navigate', place=place, text=text)
        if contains_any(text, NAV_VERBS):
            if place:
                return Intent('navigate', place=place, text=text)
            return Intent('unknown_place', text=text, unknown_word=self._guess_unknown_place(text))

        # 10. Questions
        for topic, phrases in QUESTION_TOPICS:
            if contains_any(text, phrases):
                return Intent('question', topic=topic, text=text)
        if any(text.startswith(q + ' ') or text == q for q in QUESTION_STARTS):
            return Intent('question', topic='open', text=text)

        return Intent('unknown', text=text)

    def _pose_is_explicit(self, text, pose_key):
        # Pose words like "arriba" only count as an arm command when combined with a verb
        return contains_any(text, ['levanta', 'baja', 'extiende', 'estira', 'pon', 'coloca',
                                   'mueve', 'gira', 'regresa el', 'dobla', 'recoge el'])

    @staticmethod
    def _guess_unknown_place(text):
        m = UNKNOWN_PLACE_RE.search(text)
        return m.group(1) if m else ''

    @staticmethod
    def _guess_unknown_object(text):
        m = ARTICLE_OBJ_RE.search(text)
        return m.group(1) if m else ''
