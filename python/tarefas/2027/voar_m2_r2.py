"""Percorre uma rota da M2 no Gazebo + ArduCopter SITL, desviando de painéis.

Nível 1: a rota é declarada pelo operador antes da decolagem. O controle usa
apenas a odometria e os três ultrassons simulados (frente, esquerda e
direita); o TF-Luna continua exclusivo para altura. Nenhum mapa de obstáculos
é lido pelo controle: o desvio é reativo e limitado às duas zonas da
transição.
"""
import argparse
import math
from pathlib import Path
import sys
import time

from m2_desvio import FREIO_S, DesvioReativo, LeitorUltrassom, dentro_da_transicao
from m2_rotas import DECOLAGEM, LADO_ARENA, ROTAS, pontos_rota, zona_em

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "testes/sitl"))
from voo_autonomo import Session

ALTURA = 2.0
TETO = 3.0
MARGEM_TETO = .15
VELOCIDADE_M_S = 1.0
MODO_GUIDED = 4
MODO_LAND = 9
NIVEL_PADRAO = 1
ODOMETRIA = "/model/quadricoptero/odometry"


def alvo_ned(origem, ponto, down):
    """Aplica os mesmos sinais X e Y que a ponte JSON do S500."""
    x, y = ponto
    return origem.x + x - DECOLAGEM[0], origem.y - (y - DECOLAGEM[1]), down


def enviar_alvo(sessao, alvo, yaw):
    """Envia um setpoint de posição em LOCAL_NED com rumo para o alvo final."""
    sessao.c.mav.set_position_target_local_ned_send(
        0, sessao.system, sessao.component, sessao.m.MAV_FRAME_LOCAL_NED, 2552,
        *alvo, 0, 0, 0, 0, 0, 0, yaw, 0,
    )


def configurar_velocidade(sessao, metros_por_segundo=VELOCIDADE_M_S):
    """Limita a velocidade horizontal, com o nome de parâmetro da versão do Copter."""
    # WP_SPD em m/s nas versões novas; WPNAV_SPEED em cm/s nas antigas.
    if sessao.param("WP_SPD", optional=True) is not None:
        nome, valor = "WP_SPD", metros_por_segundo
    else:
        nome, valor = "WPNAV_SPEED", int(metros_por_segundo * 100)
    anterior = sessao.param(nome)
    sessao.set_param(nome, valor)
    sessao.record("velocidade_configurada", parametro=nome, anterior=anterior,
                  valor=valor, metros_por_segundo=metros_por_segundo)
    print(f"Velocidade horizontal limitada a {metros_por_segundo:g} m/s ({nome}={valor}).",
          flush=True)


def _fmt_dist(valor):
    return "livre" if valor is None else f"{valor:.2f} m"


def formatar_decisao_desvio(trecho, evento):
    """Formata um evento do DesvioReativo em texto legível para o terminal."""
    tipo = evento["evento"]
    if tipo == "inicio":
        return (
            f"[M2] Decisão ({trecho}): obstáculo à frente ({_fmt_dist(evento.get('frente_m'))} | "
            f"esq: {_fmt_dist(evento.get('esquerda_m'))}, dir: {_fmt_dist(evento.get('direita_m'))}) "
            f"-> iniciar desvio pela {evento['lado']}"
        )
    if tipo == "passo":
        return (
            f"[M2] Decisão ({trecho}): passo lateral {evento['desvio_m']:.2f} m "
            f"(frente: {_fmt_dist(evento.get('frente_m'))}) -> ponto {evento['ponto']}"
        )
    if tipo == "troca_lado":
        return f"[M2] Decisão ({trecho}): sem folga neste lado -> trocar desvio para {evento['lado']}"
    if tipo == "margem":
        return f"[M2] Decisão ({trecho}): frente livre -> aplicar margem lateral ({evento['desvio_m']:.2f} m) em {evento['ponto']}"
    if tipo == "transpor":
        return (
            f"[M2] Decisão ({trecho}): transpor barreira avançando {evento['avanco_m']:.2f} m "
            f"(desvio {evento['desvio_m']:.2f} m) -> ponto {evento['ponto']}"
        )
    if tipo == "retorno":
        return f"[M2] Decisão ({trecho}): ajustar retorno dentro da rota -> ponto {evento['ponto']}"
    if tipo == "fim":
        return f"[M2] Decisão ({trecho}): barreira superada (desvio {evento['desvio_m']:.2f} m) -> retomar reta ao alvo"
    return f"[M2] Decisão ({trecho}): {tipo} {evento}"


def detectar_mundo(node, timeout=60):
    """Descobre o nome do mundo pelo tópico de estatísticas do Gazebo."""
    limite = time.monotonic() + timeout
    while time.monotonic() < limite:
        for topico in node.topic_list():
            if topico.startswith("/world/") and topico.endswith("/stats"):
                return topico[len("/world/"):-len("/stats")]
        time.sleep(.5)
    raise TimeoutError("Mundo do Gazebo não encontrado; o servidor está ativo?")


def voar_rota(sessao, posicao_gazebo, rota, prazo=280, leituras=None, nivel=NIVEL_PADRAO,
              semente=None, exigir_ultrassons=False):
    mav = sessao.m
    sequencia, custo = ROTAS[rota]
    ocupadas = ["S"]
    altura_maxima = 0.0
    limite = None
    origem_z = 0.0
    manobras = 0
    monitorar = {"sensores": False}

    # A declaração precede qualquer armamento, como exige o Nível 1.
    sessao.record("declaracao", nivel=nivel, rota=rota, sequencia=sequencia,
                  custo_tabela=custo, semente=semente)
    print(f"Declaração antes da decolagem: Nível {nivel}, rota {rota} "
          f"({' → '.join(sequencia)}), semente {semente}.", flush=True)

    def heartbeat(mensagem):
        return mensagem.get_type() == "HEARTBEAT"

    def desarmado(mensagem):
        return heartbeat(mensagem) and not mensagem.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED

    def conferir_posicao():
        nonlocal altura_maxima
        if limite and time.monotonic() > limite:
            raise TimeoutError("Tempo de navegação excedido.")
        if monitorar["sensores"] and leituras is not None:
            leituras.exigir_ativas()
        x, y, z = posicao_gazebo()
        altura_maxima = max(altura_maxima, z)
        # Teto absoluto da arena: a origem odométrica já está acima do piso.
        if z + MARGEM_TETO > TETO:
            raise RuntimeError(f"O S500 ultrapassou o teto de {TETO:g} m.")
        if not (0 <= x <= LADO_ARENA and 0 <= y <= LADO_ARENA):
            raise RuntimeError("O S500 saiu da arena.")
        # Margem zero: qualquer zona proibida na sequência interrompe o ensaio.
        zona = zona_em(x, y)
        if zona and zona != ocupadas[-1]:
            ocupadas.append(zona)
            sessao.record("zona", zona=zona, x=round(x, 2), y=round(y, 2), z=round(z, 2))
            print(f"[M2] Zona atingida: {zona} (pos=[{x:.2f}, {y:.2f}], z={z:.2f} m).", flush=True)
            if not sequencia.startswith("".join(ocupadas)):
                raise RuntimeError(f"Desvio da {rota}: {' -> '.join(ocupadas)}")
        return x, y, z

    def atingiu(ponto):
        x, y, z = conferir_posicao()
        return math.dist((x, y), ponto) <= .35 and abs(z - origem_z - ALTURA) <= .25

    hb = sessao.wait(heartbeat, 45, "Sem heartbeat do SITL")
    if not desarmado(hb):
        raise RuntimeError("O voo deve começar com o S500 desarmado.")
    if sessao.param("SIM_SPEEDUP") <= 0 or sessao.param("SIM_RC_FAIL") != 0:
        raise RuntimeError("Verifique a configuração do SITL e o failsafe RC.")
    sessao.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 100000)
    sessao.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 500000)
    flags_posicao = mav.EKF_ATTITUDE | mav.EKF_VELOCITY_HORIZ | mav.EKF_POS_HORIZ_ABS
    sessao.wait(lambda m: m.get_type() == "EKF_STATUS_REPORT"
                and m.flags & flags_posicao == flags_posicao, 120, "Posição do EKF indisponível.")
    sessao.wait(lambda m: m.get_type() == "LOCAL_POSITION_NED", 30, "Sem posição local.")
    sessao.mode(MODO_GUIDED)
    configurar_velocidade(sessao)
    origem = sessao.wait(lambda m: m.get_type() == "LOCAL_POSITION_NED", 5, "Sem posição inicial.")
    x, y, origem_z = posicao_gazebo()
    if math.dist((x, y), DECOLAGEM) > .35 or origem_z > .45:
        raise RuntimeError("O S500 precisa estar em repouso na base S (1, 9).")
    sessao.record("inicio", rota=rota, x=x, y=y, z=origem_z, altura=ALTURA, nivel=nivel,
                  semente=semente)

    def navegar_ate(ponto, ponto_origem, zona_origem, zona_destino, prazo_trecho=50):
        nonlocal manobras

        def permitida(px, py):
            return dentro_da_transicao(px, py, (zona_origem, zona_destino))

        controlador = DesvioReativo(permitida) if leituras else None
        estado = {"setpoint": None}
        freio = {"ate": 0.0, "ponto": None}
        # Rumo constante no trecho: o cone frontal mede a travessia da fronteira.
        yaw = math.atan2(-(ponto[1] - ponto_origem[1]), ponto[0] - ponto_origem[0])

        def publicar(destino):
            enviar_alvo(sessao, alvo_ned(origem, destino, origem.z - ALTURA), yaw)
            estado["setpoint"] = destino

        publicar(ponto)
        sessao.record("alvo", zona=zona_destino, ponto=list(ponto))
        trecho = f"{zona_origem}-{zona_destino}"
        print(f"[M2] Trecho {trecho}: seguindo para alvo em {zona_destino} {list(ponto)}.", flush=True)
        fim = time.monotonic() + prazo_trecho
        while not atingiu(ponto):
            if time.monotonic() > fim:
                raise TimeoutError(f"Alvo {zona_destino} não atingido no tempo do trecho.")
            if controlador is not None:
                x_atual, y_atual, _ = conferir_posicao()
                novo = controlador.avaliar((x_atual, y_atual), ponto, leituras())
                for evento in controlador.drenar_eventos():
                    if evento["evento"] == "inicio":
                        manobras += 1
                        # Segura a posição por um instante para frear antes do passo lateral.
                        freio.update(ate=time.monotonic() + FREIO_S,
                                     ponto=(x_atual, y_atual))
                    sessao.record("desvio", zona=trecho, **evento)
                    print(formatar_decisao_desvio(trecho, evento), flush=True)
                destino = ponto if novo is None else novo
                if novo is not None and time.monotonic() < freio["ate"]:
                    destino = freio["ponto"]
                if destino != estado["setpoint"]:
                    publicar(destino)
            sessao.receive()

    try:
        sessao.guard = True
        inicio = time.monotonic()
        limite = inicio + prazo
        if exigir_ultrassons:
            if leituras is None:
                raise RuntimeError("O ensaio com barreiras exige os ultrassons simulados.")
            # Antes de armar: os três tópicos precisam estar publicando.
            leituras.exigir_ativas()
            sessao.record("ultrassons_prontos", leituras=leituras())
        print("[M2] Armando motores e decolando para 2.0 m em S...", flush=True)
        sessao.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        sessao.wait(lambda m: heartbeat(m) and not desarmado(m),
                    10, "Armamento não confirmado.")
        monitorar["sensores"] = exigir_ultrassons
        sessao.command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, ALTURA)
        sessao.wait(lambda m: atingiu(DECOLAGEM), 40, "Decolagem não confirmada.")
        print("[M2] Decolagem confirmada. Iniciando navegação autônoma.", flush=True)
        trajeto = pontos_rota(rota)
        for (zona_origem, ponto_origem), (zona, ponto) in zip(trajeto, trajeto[1:]):
            navegar_ate(ponto, ponto_origem, zona_origem, zona)
            sessao.record("alvo_confirmado", zona=zona)
            print(f"[M2] Alvo confirmado em {zona}.", flush=True)

        monitorar["sensores"] = False
        sessao.guard = False
        print("[M2] Rota concluída -> comandando pouso (LAND) na zona G.", flush=True)
        sessao.mode(MODO_LAND)

        def pousou(mensagem):
            conferir_posicao()
            return desarmado(mensagem)

        sessao.wait(pousou, 50, "Desarmamento após o pouso não confirmado.")
        x, y, _ = conferir_posicao()
        if zona_em(x, y) != "G" or "".join(ocupadas) != sequencia:
            raise RuntimeError(f"O pouso ou a sequência de zonas divergiu da {rota}.")
        duracao = round(time.monotonic() - inicio, 2)
        sessao.record("concluido", rota=rota, nivel=nivel, percurso=ocupadas,
                      altura_maxima=round(altura_maxima, 2), manobras=manobras,
                      pouso=[round(x, 2), round(y, 2)], semente=semente,
                      duracao_real_s=duracao)
        print(
            f"[M2] Missão concluída: rota {rota} ({' -> '.join(ocupadas)}) | "
            f"altura máx {altura_maxima:.2f} m | manobras {manobras} | "
            f"pouso [{x:.2f}, {y:.2f}] | duração {duracao:.2f} s.",
            flush=True,
        )
    except (Exception, KeyboardInterrupt):
        sessao.guard = False
        try:
            hb = sessao.wait(heartbeat, 3, "Sem heartbeat para pouso de recuperação.")
            if not desarmado(hb) and hb.custom_mode == MODO_GUIDED:
                sessao.mode(MODO_LAND)
                sessao.wait(desarmado, 50, "Pouso de recuperação não confirmado.")
                sessao.record("pouso_de_recuperacao")
        except Exception as erro:
            sessao.record("recuperacao_nao_confirmada", erro=str(erro))
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executar", action="store_true", help="autoriza o voo no SITL local")
    parser.add_argument("--rota", choices=ROTAS, default="R7")
    parser.add_argument("--semente", type=int, help="semente do cenário, registrada no log")
    parser.add_argument("--exigir-ultrassons", action="store_true",
                        help="aborta se os três ultrassons não estiverem publicando")
    parser.add_argument("--log", type=Path)
    args = parser.parse_args(argv)

    print(f"{args.rota} - " + " -> ".join(f"{zona} {ponto}" for zona, ponto in pontos_rota(args.rota)))
    print(f"Declaração antes da decolagem: Nível {NIVEL_PADRAO}, rota {args.rota} "
          f"({' → '.join(ROTAS[args.rota][0])}), semente {args.semente}.", flush=True)
    if not args.executar:
        return 0

    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node
    from pymavlink import mavutil

    node = Node()
    leitura = None
    ultimo_mundo = None

    def receber_odom(mensagem):
        nonlocal leitura
        p = mensagem.pose.position
        leitura = (time.monotonic(), (p.x, p.y, p.z))

    def receber_mundo(mensagem):
        nonlocal ultimo_mundo
        if not mensagem.paused:
            ultimo_mundo = time.monotonic()

    def posicao_gazebo():
        atual = leitura
        if atual is None or time.monotonic() - atual[0] > 2:
            raise TimeoutError("Odometria do S500 ausente ou desatualizada.")
        if ultimo_mundo is None or time.monotonic() - ultimo_mundo > 3:
            raise TimeoutError("O mundo da M2 não está ativo.")
        return atual[1]

    try:
        mundo = detectar_mundo(node)
    except TimeoutError as erro:
        parser.error(str(erro))
    if not node.subscribe(WorldStatistics, f"/world/{mundo}/stats", receber_mundo):
        parser.error("Falha ao assinar o estado da simulação.")
    if not node.subscribe(Odometry, ODOMETRIA, receber_odom):
        parser.error("Falha ao assinar a odometria.")
    leitor = LeitorUltrassom(node, LaserScan)
    limite = time.monotonic() + 45
    while time.monotonic() < limite and (leitura is None or ultimo_mundo is None):
        time.sleep(.1)
    try:
        posicao_gazebo()
    except TimeoutError as erro:
        parser.error(str(erro))

    arquivo = args.log or Path(f"resultados/m2_{args.rota.lower()}_voo.jsonl")
    arquivo.parent.mkdir(parents=True, exist_ok=True)
    with arquivo.open("a", encoding="utf-8") as log:
        conexao = mavutil.mavlink_connection(
            "udpin:127.0.0.1:14550", source_system=255, source_component=190,
        )
        sessao = Session(conexao, mavutil.mavlink, log)
        sessao.record("cenario", mundo=mundo, ultrassons=leitor.topicos(),
                      exigir_ultrassons=args.exigir_ultrassons)
        try:
            tempo_sensores = time.monotonic() + 20
            if args.exigir_ultrassons:
                while not leitor.todas_ativas() and time.monotonic() < tempo_sensores:
                    time.sleep(.2)
                try:
                    leitor.exigir_ativas()
                except RuntimeError as erro:
                    sessao.record("aborto", erro=str(erro))
                    print(f"Abortado antes da decolagem: {erro}", flush=True)
                    return 1
            elif not leitor.recebeu():
                sessao.record("aviso", mensagem="Sem leituras de ultrassom: desvio reativo "
                                                "inativo; somente a rota declarada será voada.")
                print("Aviso: ultrassons sem leitura; o desvio reativo fica inativo.", flush=True)
            voar_rota(sessao, posicao_gazebo, args.rota, leituras=leitor,
                      semente=args.semente, exigir_ultrassons=args.exigir_ultrassons)
        except KeyboardInterrupt:
            sessao.record("aborto", erro="Interrompido pelo operador.")
            print("[M2] Voo interrompido pelo operador.", file=sys.stderr, flush=True)
            return 130
        except Exception as erro:
            sessao.record("aborto", erro=str(erro))
            print(f"[M2] Abortado: {erro}", file=sys.stderr, flush=True)
            return 1
        finally:
            conexao.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
