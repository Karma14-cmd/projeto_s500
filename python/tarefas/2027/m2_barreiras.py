"""Painéis 3 × 2 m da M2: fronteiras internas, sorteio reproduzível e sensores.

Regulamento EletroQuad 2027 v1.0, § 5.6.4.3 e C.3: os painéis ficam nas
fronteiras internas entre zonas, com 3 m de altura por 2 m de largura. A
quantidade e a posição não são informadas à equipe; apenas o painel com o
gabarito, na fronteira S–C mais próxima da decolagem, fica em posição
conhecida, com a face voltada para S e os símbolos entre 1,5 m e 2,5 m.

A montagem é determinística para uma semente: a mesma semente gera as mesmas
posições. Os painéis nunca se sobrepõem e cada um deixa pelo menos
``FOLGA_LATERAL`` livre em cada ponta da fronteira, para haver passagem.
"""
import math
import random
from collections import namedtuple

from m2_rotas import DECOLAGEM, PONTOS_ZONAS, ZONAS

LARGURA_PAINEL = 2.0
ALTURA_PAINEL = 3.0
ESPESSURA_PAINEL = .06
FOLGA_LATERAL = 1.0
SEMENTE_DEMONSTRACAO = 2027  # fixa para reteste gráfico; o padrão é sortear
QUANTIDADE_PADRAO = 5  # painel do gabarito + quatro sorteados
ZONAS_GABARITO = ("S", "C")
ALTURA_MINIMA_SIMBOLOS = 1.5
ALTURA_MAXIMA_SIMBOLOS = 2.5
ALTURA_SIMBOLOS = 2.0  # centro da faixa permitida pelo regulamento

# HC-SR04 simulado (Tabela 1): três sensores de obstáculo. O TF-Luna continua
# exclusivo para altura, apontado para o solo.
SENSORES_ULTRASSOM = (
    ("frente", .20, 0, 0.0),
    ("esquerda", 0, .20, math.pi / 2),
    ("direita", 0, -.20, -math.pi / 2),
)
ALCANCE_ULTRASSOM = (0.12, 4.0)
FREQUENCIA_ULTRASSOM = 20

Fronteira = namedtuple("Fronteira", "zonas inicio fim comprimento")
Painel = namedtuple("Painel", "zonas inicio fim centro yaw face gabarito")


def _vertice(x, y):
    """Arredonda para reconhecer a mesma aresta em zonas vizinhas."""
    return round(x, 6), round(y, 6)


def _arestas(vertices):
    return [(_vertice(*a), _vertice(*b))
            for a, b in zip(vertices, vertices[1:] + vertices[:1])]


def fronteiras_internas():
    """Arestas compartilhadas por exatamente duas zonas, em ordem estável."""
    ocorrencias = {}
    for zona, vertices in ZONAS.items():
        for a, b in _arestas(vertices):
            if a == b:
                continue
            ocorrencias.setdefault(frozenset((a, b)), []).append(zona)
    fronteiras = []
    for chave, zonas in ocorrencias.items():
        if len(zonas) != 2:
            continue
        a, b = sorted(chave)
        fronteiras.append(Fronteira(tuple(sorted(zonas)), a, b, math.dist(a, b)))
    return sorted(fronteiras)


def _yaw_da_fronteira(inicio, fim):
    return math.atan2(fim[1] - inicio[1], fim[0] - inicio[0]) - math.pi / 2


def _face_para(centro, yaw, alvo):
    """+1 se a face local +X olha para o alvo; -1 se a face -X."""
    normal = (math.cos(yaw), math.sin(yaw))
    return 1 if normal[0] * (alvo[0] - centro[0]) + normal[1] * (alvo[1] - centro[1]) > 0 else -1


def _painel_em(fronteira, distancia, *, gabarito=False):
    inicio, fim = fronteira.inicio, fronteira.fim
    t = distancia / fronteira.comprimento
    centro = (inicio[0] + t * (fim[0] - inicio[0]),
              inicio[1] + t * (fim[1] - inicio[1]))
    yaw = _yaw_da_fronteira(inicio, fim)
    alvo = PONTOS_ZONAS[ZONAS_GABARITO[0]]
    return Painel(fronteira.zonas, inicio, fim, centro, yaw,
                  _face_para(centro, yaw, alvo), gabarito)


def painel_gabarito():
    """Painel com gabarito na fronteira S–C mais próxima da decolagem."""
    candidatos = [f for f in fronteiras_internas() if set(f.zonas) == set(ZONAS_GABARITO)]
    if not candidatos:
        raise RuntimeError("A arena não tem fronteira S–C.")
    escolhida = min(candidatos, key=lambda f: math.dist(
        ((f.inicio[0] + f.fim[0]) / 2, (f.inicio[1] + f.fim[1]) / 2), DECOLAGEM))
    return _painel_em(escolhida, escolhida.comprimento / 2, gabarito=True)


def fronteiras_candidatas():
    """Fronteiras que comportam um painel deixando folga navegável nas pontas."""
    minimo = LARGURA_PAINEL / 2 + FOLGA_LATERAL
    return [f for f in fronteiras_internas()
            if f.comprimento >= 2 * minimo and set(f.zonas) != set(ZONAS_GABARITO)]


def paineis_aleatorios(semente, quantidade):
    """Sorteia painéis em fronteiras distintas, sem sobreposição."""
    if not 0 <= quantidade <= 4:
        raise ValueError("Use de 0 a 4 painéis aleatórios.")
    gerador = random.Random(semente)
    candidatas = fronteiras_candidatas()
    escolhidas = gerador.sample(candidatas, quantidade)
    minimo = LARGURA_PAINEL / 2 + FOLGA_LATERAL
    return [_painel_em(f, gerador.uniform(minimo, f.comprimento - minimo))
            for f in escolhidas]


def paineis(semente=SEMENTE_DEMONSTRACAO, quantidade=QUANTIDADE_PADRAO):
    """Total de painéis: 0 desativa as barreiras; 1 é só o gabarito."""
    if not 0 <= quantidade <= QUANTIDADE_PADRAO:
        raise ValueError(f"Use de 0 a {QUANTIDADE_PADRAO} painéis.")
    if quantidade == 0:
        return []
    return [painel_gabarito()] + paineis_aleatorios(semente, quantidade - 1)


def sortear_semente():
    """Semente nova por sessão; deve ser registrada no log do ensaio."""
    return random.SystemRandom().randrange(1, 1_000_000)


def descrever(painel):
    """Resumo para log/relatório; não é usado pelo controle de voo."""
    return {
        "zonas": list(painel.zonas),
        "centro": [round(valor, 3) for valor in painel.centro],
        "yaw_rad": round(painel.yaw, 4),
        "gabarito": painel.gabarito,
    }
