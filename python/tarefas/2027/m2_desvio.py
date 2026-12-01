"""Desvio lateral reativo da M2 usando só leituras de distância.

O controle não conhece o mapa dos painéis: ele observa os três ultrassons
(frente, esquerda e direita) e, quando a frente fica obstruída, desloca o alvo
para o lado com mais espaço, em passos laterais, até a frente ficar livre.
Em seguida avança mantendo o desvio por uma distância fixa (transposição do
painel) e só então retoma o ponto da zona.

O desvio é limitado às duas zonas da transição: todo ponto lateral precisa
continuar dentro da zona de origem ou da zona de destino. Se nenhum dos lados
oferece folga dentro dessas zonas, o ensaio é abortado com erro explícito.
"""
import math
import time

from m2_rotas import LADO_ARENA, zona_em

TOPICOS_ULTRASSOM = {
    "frente": "/s500/ultrassom/frente",
    "esquerda": "/s500/ultrassom/esquerda",
    "direita": "/s500/ultrassom/direita",
}
DETECCAO_M = 2.2          # distância à frente que dispara o desvio
FOLGA_M = 2.5             # distância à frente considerada livre
PASSO_M = .45             # incremento do deslocamento lateral
MARGEM_LATERAL_M = .20    # distância entre a face do sensor e a borda do drone
DETECCAO_TRANSPOSICAO_M = 1.25
DESVIO_MAXIMO_M = 3.4     # limite lateral de cada manobra
TRANSPOSICAO_M = 3.5      # avanço com o desvio mantido, maior que o painel de 2 m
MARGEM_TRANSICAO_M = .22
TOLERANCIA_PONTO_M = .18  # bem menor que o passo, para o drone realmente se mover
AMOSTRA_ZONA_M = .25      # resolução do teste das zonas ao longo do trecho
LADO_PADRAO = 1           # +1 = esquerda do rumo, -1 = direita


def dentro_da_transicao(x, y, zonas):
    """Dá ao controle margem nas fronteiras com zonas fora do trecho."""
    margem = MARGEM_TRANSICAO_M
    if not (margem <= x <= LADO_ARENA - margem and margem <= y <= LADO_ARENA - margem):
        return False
    return all(zona_em(x + dx, y + dy) in (*zonas, None)
               for dx, dy in ((0, 0), (margem, 0), (-margem, 0), (0, margem), (0, -margem)))
FREIO_S = .8              # espera freando antes do primeiro passo lateral


def leitura_ultrassom(mensagem):
    """Reduz o cone à menor distância; 0.0 na zona cega e None sem retorno."""
    if not mensagem.ranges:
        return None
    minimo, maximo = mensagem.range_min, mensagem.range_max
    if not (math.isfinite(minimo) and math.isfinite(maximo) and 0 < minimo < maximo):
        return None
    # Um raio abaixo do mínimo é obstáculo na zona cega, não ausência de alvo.
    if any(math.isnan(valor) or valor < minimo for valor in mensagem.ranges):
        return 0.0
    validas = [valor for valor in mensagem.ranges
               if math.isfinite(valor) and minimo <= valor <= maximo]
    if not validas:
        return None
    return round(min(validas), 2)


def _normalizar(vetor):
    comprimento = math.hypot(*vetor)
    if comprimento == 0:
        raise ValueError("Direção indefinida.")
    return vetor[0] / comprimento, vetor[1] / comprimento


class LeitorUltrassom:
    """Assina os três ultrassons e separa tópico ausente de leitura sem eco.

    ``None`` como distância é uma leitura válida (sem obstáculo no alcance);
    tópico ausente ou sem mensagens recentes é falha de sensor.
    """

    def __init__(self, node, tipo_mensagem, *, validade=1.5):
        self.validade = validade
        self.estado = {nome: (None, None) for nome in TOPICOS_ULTRASSOM}
        self.assinaturas = {
            nome: node.subscribe(tipo_mensagem, topico,
                                 lambda mensagem, nome=nome: self._receber(nome, mensagem))
            for nome, topico in TOPICOS_ULTRASSOM.items()
        }

    def _receber(self, nome, mensagem):
        self.estado[nome] = (time.monotonic(), leitura_ultrassom(mensagem))

    def topicos(self):
        """Tópicos que aceitaram assinatura (o mundo pode não ter sensores)."""
        return {nome: topico for nome, topico in TOPICOS_ULTRASSOM.items()
                if self.assinaturas.get(nome)}

    def recebeu(self):
        return any(quando is not None for quando, _ in self.estado.values())

    def ativos(self):
        agora = time.monotonic()
        return {nome: quando is not None and agora - quando <= self.validade
                for nome, (quando, _) in self.estado.items()}

    def todas_ativas(self):
        return all(self.ativos().values())

    def exigir_ativas(self):
        """Falha explícita se algum sensor não publica ou parou de publicar."""
        agora = time.monotonic()
        falhas = []
        for nome, (quando, _) in self.estado.items():
            if quando is None:
                falhas.append(f"{nome}: tópico {TOPICOS_ULTRASSOM[nome]} sem mensagens")
            elif agora - quando > self.validade:
                falhas.append(f"{nome}: sem mensagens há {agora - quando:.1f} s")
        if falhas:
            raise RuntimeError("Ultrassons indisponíveis: " + "; ".join(falhas))

    def __call__(self):
        agora = time.monotonic()
        return {nome: (distancia if quando is not None and agora - quando <= self.validade
                       else None)
                for nome, (quando, distancia) in self.estado.items()}


class DesvioReativo:
    """Contorna painéis com passos laterais; não guarda mapa de obstáculos."""

    def __init__(self, zona_permitida, *, deteccao=DETECCAO_M, folga=FOLGA_M,
                 passo=PASSO_M, maximo=DESVIO_MAXIMO_M, transposicao=TRANSPOSICAO_M,
                 tolerancia=TOLERANCIA_PONTO_M):
        self.zona_permitida = zona_permitida
        self.deteccao = deteccao
        self.folga = folga
        self.passo = passo
        self.maximo = maximo
        self.transposicao = transposicao
        self.tolerancia = tolerancia
        self.fase = "seguir"
        self.setpoint = None
        self.ancora = None
        self.direcao = None
        self.distancia_obstaculo = 0.0
        self.lado = LADO_PADRAO
        self.desvio = 0.0
        self.avanco = 0.0
        self.eventos = []
        self._trocou_lado = False
        self._margem = False

    def _registrar(self, evento, **campos):
        self.eventos.append({"evento": evento, **campos})

    def drenar_eventos(self):
        eventos, self.eventos = self.eventos, []
        return eventos

    def avaliar(self, posicao, alvo, leituras):
        """Devolve o ponto lateral a perseguir, ou None para seguir o alvo."""
        frente = leituras.get("frente")
        if self.fase == "desviar":
            if self.setpoint and math.dist(posicao, self.setpoint) > self.tolerancia:
                return self.setpoint
            if frente is None or frente >= self.folga:
                return self._transpor(leituras)
            return self._avancar(leituras)
        if self.fase == "transpor":
            if frente is not None and frente < DETECCAO_TRANSPOSICAO_M:
                return self._iniciar(posicao, alvo, leituras)
            if self.setpoint and math.dist(posicao, self.setpoint) > self.tolerancia:
                return self.setpoint
            # Só retoma quando a reta até o alvo fica na união das duas zonas.
            if self._segmento_permitido(posicao, alvo):
                self._encerrar()
                return None
            ponto = self._retorno(posicao, alvo)
            if ponto is None:
                raise RuntimeError(
                    "Retorno ao alvo cruzaria zona proibida; abortar em vez de sair da rota.")
            self.setpoint = ponto
            self._registrar("retorno", ponto=[round(valor, 2) for valor in ponto])
            return ponto
        if frente is not None and frente < self.deteccao:
            return self._iniciar(posicao, alvo, leituras)
        self.setpoint = None
        return None

    def _iniciar(self, posicao, alvo, leituras):
        self.ancora = posicao
        self.direcao = _normalizar((alvo[0] - posicao[0], alvo[1] - posicao[1]))
        self.distancia_obstaculo = leituras["frente"]
        self.lado = self._escolher_lado(leituras)
        self.desvio = 0.0
        self.avanco = 0.0
        self._trocou_lado = False
        self._margem = False
        self.fase = "desviar"
        self._registrar("inicio", frente_m=leituras.get("frente"),
                        esquerda_m=leituras.get("esquerda"),
                        direita_m=leituras.get("direita"),
                        lado="esquerda" if self.lado > 0 else "direita")
        return self._avancar(leituras)

    def _escolher_lado(self, leituras):
        esquerda, direita = leituras.get("esquerda"), leituras.get("direita")
        if esquerda is None and direita is not None:
            return 1
        if direita is None and esquerda is not None:
            return -1
        if esquerda is not None and direita is not None and abs(esquerda - direita) >= .2:
            return 1 if esquerda > direita else -1
        return LADO_PADRAO

    def _lateral_livre(self, leituras):
        lado = "esquerda" if self.lado > 0 else "direita"
        distancia = leituras.get(lado)
        return distancia is None or distancia >= self.passo + MARGEM_LATERAL_M

    def _ponto(self, desvio, avanco=0.0):
        perpendicular = (-self.direcao[1], self.direcao[0])
        return (self.ancora[0] + avanco * self.direcao[0]
                + self.lado * desvio * perpendicular[0],
                self.ancora[1] + avanco * self.direcao[1]
                + self.lado * desvio * perpendicular[1])

    def _segmento_permitido(self, inicio, fim):
        comprimento = math.dist(inicio, fim)
        passos = max(1, math.ceil(comprimento / AMOSTRA_ZONA_M))
        for i in range(passos + 1):
            t = i / passos
            x = inicio[0] + t * (fim[0] - inicio[0])
            y = inicio[1] + t * (fim[1] - inicio[1])
            if not (0 <= x <= LADO_ARENA and 0 <= y <= LADO_ARENA and self.zona_permitida(x, y)):
                return False
        return True

    def _avancar(self, leituras):
        desvio = self.desvio + self.passo
        ponto = self._ponto(desvio)
        if (desvio <= self.maximo + 1e-9 and self._lateral_livre(leituras)
                and self._segmento_permitido(self._ponto(self.desvio), ponto)):
            self.desvio = desvio
            self.setpoint = ponto
            self._registrar("passo", desvio_m=round(self.desvio, 2),
                            frente_m=leituras.get("frente"),
                            ponto=[round(valor, 2) for valor in ponto])
            return ponto
        return self._alternar_lado(leituras)

    def _alternar_lado(self, leituras):
        if self._trocou_lado:
            raise RuntimeError("Desvio lateral sem folga dentro das duas zonas da transição.")
        self._trocou_lado = True
        self.lado *= -1
        self.desvio = 0.0
        self._margem = False
        self._registrar("troca_lado", lado="esquerda" if self.lado > 0 else "direita")
        return self._avancar(leituras)

    def _transpor(self, leituras):
        """Mantém o desvio enquanto avança para além do painel."""
        if not self._margem:
            self._margem = True
            desvio = self.desvio + self.passo
            ponto = self._ponto(desvio)
            if (desvio <= self.maximo + 1e-9 and self._lateral_livre(leituras)
                    and self._segmento_permitido(self._ponto(self.desvio), ponto)
                    and self._avanco_possivel(desvio) is not None):
                self.desvio = desvio
                self.setpoint = ponto
                self._registrar("margem", desvio_m=round(self.desvio, 2),
                                ponto=[round(valor, 2) for valor in ponto])
                return ponto
        avanco = self._avanco_possivel(self.desvio)
        if avanco is None:
            return self._alternar_lado(leituras)
        ponto = self._ponto(self.desvio, avanco)
        self.fase = "transpor"
        self.avanco = avanco
        self.setpoint = ponto
        self._registrar("transpor", avanco_m=round(avanco, 2),
                        desvio_m=round(self.desvio, 2),
                        ponto=[round(valor, 2) for valor in ponto])
        return ponto

    def _avanco_possivel(self, desvio):
        inicio = self._ponto(desvio)
        avanco = self.transposicao
        minimo = min(avanco, self.distancia_obstaculo + .65)
        while True:
            if self._segmento_permitido(inicio, self._ponto(desvio, avanco)):
                return avanco
            if avanco <= minimo:
                return None
            avanco = max(minimo, avanco - self.passo)

    def _retorno(self, posicao, alvo):
        """Escolhe um ponto de onde a reta ao alvo fique nas duas zonas.

        Primeiro tenta reduzir o desvio já transposto; se a reta ainda cruzar
        zona proibida, avança mais um pouco mantendo o desvio até a reta caber.
        """
        desvios = [self.desvio]
        for k in range(1, int(self.maximo / self.passo) + 1):
            valor = round(self.desvio - k * self.passo, 6)
            if valor <= 1e-9:
                desvios.append(0.0)
                break
            desvios.append(valor)
        for desvio in desvios:
            for extra in (0.0, self.passo, 2 * self.passo, 3 * self.passo,
                          self.transposicao):
                candidato = self._ponto(desvio, self.avanco + extra)
                if (self._segmento_permitido(posicao, candidato)
                        and self._segmento_permitido(candidato, alvo)):
                    self.desvio = desvio
                    self.avanco += extra
                    return candidato
        return None

    def _encerrar(self):
        self._registrar("fim", desvio_m=round(self.desvio, 2))
        self.fase = "seguir"
        self.setpoint = None
        self.desvio = 0.0
        self.avanco = 0.0
