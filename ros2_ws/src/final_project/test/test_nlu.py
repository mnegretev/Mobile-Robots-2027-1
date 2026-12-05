import os
import yaml
import pytest
from final_project.nlu import NLU

KB = os.path.join(os.path.dirname(__file__), '..', 'config', 'knowledge.yaml')


@pytest.fixture(scope='module')
def nlu():
    with open(KB) as f:
        return NLU(yaml.safe_load(f))


def one(nlu, s):
    r = nlu.parse(s)
    assert len(r) == 1, r
    return r[0]


@pytest.mark.parametrize('s,place', [
    ('Ve a la cocina.', 'cocina'),
    ('Robot, dirígete a la mesa de la cocina por favor', 'mesa_cocina'),
    ('¿Puedes ir a la recámara?', 'recamara'),
    ('Regresa al punto de inicio', 'inicio'),
    ('Vete al balcón', 'balcon'),
    ('Llévame a la entrada', 'entrada'),
])
def test_navigate(nlu, s, place):
    i = one(nlu, s)
    assert i.action == 'navigate' and i.place == place


def test_unknown_place(nlu):
    i = one(nlu, 'Ve al baño')
    assert i.action == 'unknown_place' and i.unknown_word == 'bano'


@pytest.mark.parametrize('s', ['¿Qué ves?', 'Reconoce los objetos', '¿Qué hay enfrente de ti?'])
def test_recognize(nlu, s):
    assert one(nlu, s).action == 'recognize'


@pytest.mark.parametrize('s,obj', [('Busca la mostaza', 'mostaza'), ('Encuentra la taza', 'taza'),
                                   ('¿Ves la lata de refresco?', 'lata')])
def test_find(nlu, s, obj):
    i = one(nlu, s)
    assert i.action == 'find' and i.obj == obj


def test_unknown_object(nlu):
    i = one(nlu, 'Busca el martillo')
    assert i.action == 'unknown_object' and i.unknown_word == 'martillo'


@pytest.mark.parametrize('s,pose', [('Levanta el brazo', 'arriba'), ('Baja el brazo', 'navegacion'),
                                    ('Extiende el brazo', 'frente'),
                                    ('Mueve el brazo a la izquierda', 'izquierda'),
                                    ('Pon el brazo en posición inicial', 'inicio')])
def test_arm(nlu, s, pose):
    i = one(nlu, s)
    assert i.action == 'arm' and i.pose == pose


def test_wave(nlu):
    assert one(nlu, 'Saluda').action == 'wave'


def test_reach(nlu):
    i = one(nlu, 'Toma la lata')
    assert i.action == 'reach' and i.obj == 'lata'


@pytest.mark.parametrize('s,topic', [('¿Cómo te llamas?', 'name'), ('¿Qué puedes hacer?', 'capabilities'),
                                     ('¿Dónde estás?', 'where_am_i'), ('¿Qué hora es?', 'time'),
                                     ('¿Dónde está la mostaza?', 'where_object'),
                                     ('¿Quién te programó?', 'creator'),
                                     ('¿Cuál es la capital de Francia?', 'open')])
def test_questions(nlu, s, topic):
    i = one(nlu, s)
    assert i.action == 'question' and i.topic == topic


def test_distance(nlu):
    i = one(nlu, '¿Qué tan lejos está la cocina?')
    assert i.action == 'distance' and i.place == 'cocina'


@pytest.mark.parametrize('s', ['Vuela', 'Sube las escaleras', 'Abre la puerta', 'Levanta la mesa'])
def test_impossible(nlu, s):
    i = one(nlu, s)
    assert i.action == 'impossible' and i.reply


def test_composite(nlu):
    r = nlu.parse('Ve a la cocina y luego busca la mostaza')
    assert [i.action for i in r] == ['navigate', 'find']


def test_remember(nlu):
    i = one(nlu, 'Guarda este lugar como estudio')
    assert i.action == 'remember' and i.unknown_word == 'estudio'


def test_nonsense(nlu):
    assert one(nlu, 'Patito azul').action == 'unknown'
