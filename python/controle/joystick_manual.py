"""Pilotagem manual e modo de ensaio em GUIDED para o S500 no SITL."""
import argparse
import math
from pathlib import Path
import sys
import time

import pygame
from pygame._sdl2 import controller
from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from comunicacao.mavlink import aguardar, conectar_e_decolar, heartbeat, ler_parametro, pousar_e_fechar

MAV = mavutil.mavlink
ALTURA_DECOLAGEM = 2.0
MAX_VX = 2.0
MAX_VY = 2.0
MAX_VZ = 1.0
MAX_YAW = 1.2
ACELERACAO = 2.5
FPS = 50
PARADO = (0.0, 0.0, 0.0, 0.0)
DESCIDA_POUSO = 0.35
DESCIDA_EMERGENCIA = 0.60
# Alterados só durante a pilotagem manual; restaurados ao sair.
PARAMETROS_MANUAIS = ("DISARM_DELAY", "ARMING_RUDDER")


def aproximar(valor, alvo, velocidade, dt):
    diferenca = alvo - valor
    limite = velocidade * dt
    if abs(diferenca) <= limite:
        return alvo
    return valor + limite if diferenca > 0 else valor - limite


def preparar_guided(veiculo):
    veiculo.mav.request_data_stream_send(
        veiculo.target_system, veiculo.target_component, MAV.MAV_DATA_STREAM_ALL, 10, 1
    )
    print("Aguardando estimador de posição/GPS...", flush=True)
    aguardar(
        veiculo,
        "posição válida no EKF",
        lambda msg: msg.get_type() == "EKF_STATUS_REPORT" and msg.flags & 19 == 19,
        120,
    )
    veiculo.set_mode_apm("GUIDED")
    aguardar(
        veiculo,
        "modo GUIDED",
        lambda msg: msg.get_type() == "HEARTBEAT" and veiculo.flightmode == "GUIDED",
    )


def solicitar_decolagem(veiculo, altura):
    veiculo.mav.command_long_send(
        veiculo.target_system,
        veiculo.target_component,
        MAV.MAV_CMD_NAV_TAKEOFF,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        altura,
    )


def enviar_velocidade_guided(veiculo, vx, vy, vz, yaw_rate):
    veiculo.mav.set_position_target_local_ned_send(
        0,
        veiculo.target_system,
        veiculo.target_component,
        MAV.MAV_FRAME_BODY_NED,
        1479,
        0,
        0,
        0,
        vx,
        vy,
        vz,
        0,
        0,
        0,
        0,
        yaw_rate,
    )


def configurar_parametro(veiculo, nome, valor):
    veiculo.mav.param_set_send(
        veiculo.target_system,
        veiculo.target_component,
        nome.encode("ascii"),
        valor,
        MAV.MAV_PARAM_TYPE_INT8,
    )
    aguardar(
        veiculo,
        f"{nome}={valor}",
        lambda msg: msg.get_type() == "PARAM_VALUE"
        and msg.param_id.rstrip("\x00") == nome
        and msg.param_value == valor,
        prazo=6,
    )


def restaurar_parametros(veiculo, originais):
    for nome, valor in originais.items():
        try:
            configurar_parametro(veiculo, nome, valor)
            print(f"{nome} restaurado para {valor:g}.", flush=True)
        except Exception as erro:
            print(f"Aviso: não foi possível restaurar {nome}={valor:g}: {erro}",
                  file=sys.stderr, flush=True)


def enviar_armamento(veiculo, armar):
    veiculo.mav.command_long_send(
        veiculo.target_system,
        veiculo.target_component,
        MAV.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        int(armar),
        0,
        0,
        0,
        0,
        0,
        0,
    )


def eixo(gamepad, indice):
    valor = gamepad.get_axis(indice) / 32768
    return valor if abs(valor) > 0.12 else 0.0


def atualizar_comandos(velocidades, gamepad, dt):
    if not pygame.key.get_focused():
        return PARADO
    teclas = pygame.key.get_pressed()
    if teclas[pygame.K_q]:
        return PARADO
    vx = teclas[pygame.K_w] - teclas[pygame.K_s]
    vy = teclas[pygame.K_d] - teclas[pygame.K_a]
    vz = teclas[pygame.K_DOWN] - teclas[pygame.K_UP]
    guinada = teclas[pygame.K_RIGHT] - teclas[pygame.K_LEFT]
    if gamepad:
        vx = vx or -eixo(gamepad, pygame.CONTROLLER_AXIS_LEFTY)
        vy = vy or eixo(gamepad, pygame.CONTROLLER_AXIS_LEFTX)
        vz = vz or eixo(gamepad, pygame.CONTROLLER_AXIS_RIGHTY)
        guinada = guinada or eixo(gamepad, pygame.CONTROLLER_AXIS_RIGHTX)

    diagonal = max(1.0, math.hypot(vx, vy))
    alvos = (
        vx * MAX_VX / diagonal,
        vy * MAX_VY / diagonal,
        DESCIDA_POUSO if teclas[pygame.K_l] else vz * MAX_VZ,
        guinada * MAX_YAW,
    )
    return tuple(aproximar(atual, alvo, ACELERACAO, dt) for atual, alvo in zip(velocidades, alvos))


def pilotar(veiculo):
    pygame.init()
    controller.init()
    tela = pygame.display.set_mode((720, 450))
    pygame.display.set_caption("S500 | Controle manual")
    titulo = pygame.font.Font(None, 36)
    fonte = pygame.font.Font(None, 25)
    relogio = pygame.time.Clock()
    gamepad = next(
        (controller.Controller(i) for i in range(controller.get_count()) if controller.is_controller(i)),
        None,
    )
    velocidades = PARADO
    status = "Enter para armar."
    ultimo_heartbeat = 0.0
    ultimo_heartbeat_sitl = time.monotonic()
    ultimo_estado_solo = 0.0
    estado_solo = MAV.MAV_LANDED_STATE_UNDEFINED
    pedido_armamento = None
    limite_decolagem = None
    inicio_emergencia = None
    executar = True

    while executar:
        dt = min(relogio.tick(FPS) / 1000, 0.10)
        agora = time.monotonic()
        if gamepad and not gamepad.attached():
            gamepad = None
            status = "Gamepad desconectado. O teclado está disponível."

        while msg := veiculo.recv_match(blocking=False):
            if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == veiculo.target_system:
                ultimo_heartbeat_sitl = agora
            elif msg.get_type() == "EXTENDED_SYS_STATE":
                ultimo_estado_solo = agora
                estado_solo = msg.landed_state
            elif msg.get_type() == "STATUSTEXT":
                status = msg.text
                print(status, flush=True)
            elif (
                msg.get_type() == "COMMAND_ACK"
                and msg.command in (MAV.MAV_CMD_NAV_TAKEOFF, MAV.MAV_CMD_COMPONENT_ARM_DISARM)
                and msg.result not in (MAV.MAV_RESULT_ACCEPTED, MAV.MAV_RESULT_IN_PROGRESS)
            ):
                codigo = MAV.enums["MAV_RESULT"].get(msg.result)
                status = f"Comando recusado pelo ArduCopter ({codigo.name if codigo else msg.result})."
                if msg.command == MAV.MAV_CMD_NAV_TAKEOFF:
                    limite_decolagem = None
                else:
                    pedido_armamento = None

        conectado = agora - ultimo_heartbeat_sitl < 4
        armado = veiculo.motors_armed()
        guided = conectado and veiculo.flightmode == "GUIDED"
        estado_recente = agora - ultimo_estado_solo < 3
        no_chao = estado_recente and estado_solo == MAV.MAV_LANDED_STATE_ON_GROUND
        no_ar = estado_recente and estado_solo in (
            MAV.MAV_LANDED_STATE_IN_AIR,
            MAV.MAV_LANDED_STATE_TAKEOFF,
            MAV.MAV_LANDED_STATE_LANDING,
        )
        local = veiculo.messages.get("GLOBAL_POSITION_INT")
        altura = local.relative_alt / 1000 if local else None

        if pedido_armamento and (agora >= pedido_armamento[1] or armado == pedido_armamento[0]):
            pedido_armamento = None
        if limite_decolagem:
            if not armado or agora >= limite_decolagem:
                limite_decolagem = None
                status = "Decolagem sem confirmação. Verifique o estado do drone."
            elif no_ar and altura is not None and altura >= ALTURA_DECOLAGEM - 0.2:
                limite_decolagem = None
                status = "Controle de velocidade disponível."
        if inicio_emergencia is not None:
            if not guided or not armado or not (no_chao or no_ar):
                inicio_emergencia = None
                status = "Pouso de emergência interrompido por perda do estado de voo."
                print(status, flush=True)
            elif no_chao and agora - inicio_emergencia >= 1:
                inicio_emergencia = None
                status = "No chão. O drone continua armado."
                print(status, flush=True)

        if agora - ultimo_heartbeat >= 1:
            heartbeat(veiculo)
            ultimo_heartbeat = agora

        frear = False
        for evento in pygame.event.get():
            tecla = evento.key if evento.type == pygame.KEYDOWN else None
            botao = evento.button if evento.type == pygame.CONTROLLERBUTTONDOWN else None
            if evento.type == pygame.QUIT or tecla == pygame.K_ESCAPE or botao == pygame.CONTROLLER_BUTTON_START:
                if armado or pedido_armamento:
                    status = "Desarme após pousar para fechar o controle."
                else:
                    executar = False
            elif tecla == pygame.K_RETURN or botao == pygame.CONTROLLER_BUTTON_A:
                if guided and no_chao and not armado and not pedido_armamento:
                    enviar_armamento(veiculo, True)
                    pedido_armamento = (True, agora + 3)
                elif not armado:
                    status = "Aguarde GUIDED e a identificação de solo para armar."
            elif tecla == pygame.K_p or botao == pygame.CONTROLLER_BUTTON_Y:
                if inicio_emergencia is None:
                    if guided and armado and (no_ar or (no_chao and limite_decolagem)):
                        inicio_emergencia = agora
                        limite_decolagem = None
                        status = "Pouso de emergência acionado. Q cancela a descida."
                        print(status, flush=True)
                    else:
                        status = "O pouso de emergência requer GUIDED e o drone em voo ou decolando."
            elif tecla == pygame.K_q and inicio_emergencia is not None:
                inicio_emergencia = None
                frear = True
                status = "Pouso de emergência cancelado. Controle manual retomado."
                print(status, flush=True)
            elif tecla == pygame.K_t or botao == pygame.CONTROLLER_BUTTON_X:
                if (
                    guided
                    and armado
                    and no_chao
                    and not limite_decolagem
                    and not pedido_armamento
                    and inicio_emergencia is None
                ):
                    solicitar_decolagem(veiculo, ALTURA_DECOLAGEM)
                    limite_decolagem = agora + 60
                    status = "Decolando sob comando do piloto."
                else:
                    status = "A decolagem requer GUIDED, armamento e o drone no chão."
            elif tecla == pygame.K_BACKSPACE or botao == pygame.CONTROLLER_BUTTON_B:
                if (
                    conectado
                    and armado
                    and no_chao
                    and not pedido_armamento
                    and not limite_decolagem
                    and inicio_emergencia is None
                ):
                    enviar_armamento(veiculo, False)
                    pedido_armamento = (False, agora + 3)
                elif armado:
                    status = "Aguarde a indicação NO CHÃO para desarmar."

        if inicio_emergencia is not None:
            velocidades = (0.0, 0.0, DESCIDA_EMERGENCIA, 0.0) if no_ar else PARADO
            enviar_velocidade_guided(veiculo, *velocidades)
        elif executar and guided and armado and not limite_decolagem and (no_ar or frear):
            velocidades = PARADO if frear else atualizar_comandos(velocidades, gamepad, dt)
            enviar_velocidade_guided(veiculo, *velocidades)
        else:
            velocidades = PARADO

        if conectado:
            estado = ("ARMADO" if armado else "DESARMADO") + "  |  " + veiculo.flightmode
            if inicio_emergencia is not None:
                estado += "  |  POUSO DE EMERGÊNCIA"
            elif limite_decolagem:
                estado += "  |  DECOLANDO"
            elif no_chao:
                estado += "  |  NO CHÃO"
        else:
            estado = "LINK MAVLink INDISPONÍVEL"

        alt_str = f"{altura:.2f} m" if altura is not None else "—"
        angulo = veiculo.messages.get("ATTITUDE")
        rumo = f"{math.degrees(angulo.yaw) % 360:.0f}°" if angulo else "—"
        vx, vy, vz, _ = velocidades

        tela.fill((14, 22, 34))
        linhas = (
            ("S500  |  Controle manual", titulo, (234, 242, 250), 20),
            (estado, fonte, (132, 210, 231), 64),
            (f"Altitude {alt_str}    Rumo {rumo}", fonte, (234, 242, 250), 100),
            (f"Comandos (m/s)    Frente {vx:+.1f}    Direita {vy:+.1f}    Subida {-vz:+.1f}", fonte, (234, 242, 250), 132),
            ("W A S D   Deslocar     ↑ / ↓   Subir / descer     ← / →   Girar", fonte, (234, 242, 250), 178),
            ("Q   Frear     L segurado   Descer devagar", fonte, (234, 242, 250), 212),
            ("Enter   Armar     T   Decolar     Backspace   Desarmar no chão", fonte, (234, 242, 250), 246),
            ("P   Pouso de emergência     Q   Cancelar descida", fonte, (249, 211, 129), 280),
            ("Esc   Encerrar com o drone desarmado", fonte, (234, 242, 250), 314),
            (
                "Gamepad  |  A arma  •  X decola  •  Y pouso de emergência  •  B desarma"
                if gamepad
                else "Teclado ativo",
                fonte,
                (132, 210, 231),
                358,
            ),
            (status, fonte, (249, 211, 129), 400),
        )
        for texto, estilo, cor, y in linhas:
            tela.blit(estilo.render(texto, True, cor), (24, y))
        pygame.display.flip()


def executar_ensaio(aguardar_enter):
    pygame.init()
    tela = pygame.display.set_mode((560, 220))
    pygame.display.set_caption("S500 | Ensaio automatizado")
    fonte_titulo = pygame.font.Font(None, 34)
    fonte = pygame.font.Font(None, 25)

    if aguardar_enter:
        tela.fill((14, 22, 34))
        tela.blit(fonte_titulo.render("S500  |  Demonstração", True, (234, 242, 250)), (24, 28))
        tela.blit(fonte.render("Pressione Enter aqui para armar e iniciar o voo.", True, (249, 211, 129)), (24, 90))
        pygame.display.flip()
        while True:
            evento = pygame.event.wait()
            if evento.type == pygame.QUIT:
                pygame.quit()
                return 0
            if evento.type == pygame.KEYDOWN and evento.key == pygame.K_RETURN:
                break

    veiculo = conectar_e_decolar("udpin:127.0.0.1:14550", ALTURA_DECOLAGEM)
    relogio = pygame.time.Clock()
    roteiro = (
        (2, "pairar", (0.0, 0.0, 0.0, 0.0)),
        (7, "avançar", (0.60, 0.0, 0.0, 0.0)),
        (10, "parar", (0.0, 0.0, 0.0, 0.0)),
        (14, "girar", (0.0, 0.0, 0.0, 0.54)),
        (18, "subir", (0.0, 0.0, -0.30, 0.0)),
        (22, "descer", (0.0, 0.0, 0.30, 0.0)),
        (25, "pairar", (0.0, 0.0, 0.0, 0.0)),
    )
    velocidades = PARADO
    etapa_atual = None
    inicio = time.monotonic()
    ultimo_tempo = inicio
    ultimo_heartbeat = 0.0

    try:
        while True:
            agora = time.monotonic()
            dt = min(agora - ultimo_tempo, 0.10)
            ultimo_tempo = agora
            tempo = agora - inicio

            if any(evento.type == pygame.QUIT for evento in pygame.event.get()):
                break

            alvo = None
            for fim, etapa, cmd in roteiro:
                if tempo < fim:
                    alvo = cmd
                    break
            if alvo is None:
                break

            if etapa != etapa_atual:
                print(f"{tempo:5.1f}s | Ensaio | {etapa}", flush=True)
                etapa_atual = etapa

            velocidades = tuple(aproximar(v, a, ACELERACAO, dt) for v, a in zip(velocidades, alvo))
            if agora - ultimo_heartbeat > 1:
                heartbeat(veiculo)
                ultimo_heartbeat = agora
            enviar_velocidade_guided(veiculo, *velocidades)

            tela.fill((14, 22, 34))
            tela.blit(fonte_titulo.render("S500  |  Ensaio em execução", True, (234, 242, 250)), (24, 24))
            tela.blit(fonte.render(f"Etapa: {etapa_atual}  ({tempo:.1f} s)", True, (132, 210, 231)), (24, 80))
            vx, vy, vz, yaw = velocidades
            tela.blit(
                fonte.render(f"VX {vx:+.2f}  VY {vy:+.2f}  VZ {vz:+.2f}  YAW {yaw:+.2f}", True, (234, 242, 250)),
                (24, 130),
            )
            pygame.display.flip()
            relogio.tick(FPS)

        enviar_velocidade_guided(veiculo, *PARADO)
        time.sleep(0.5)
        print("Mudando para LAND...", flush=True)
        veiculo.set_mode_apm("LAND")
        aguardar(
            veiculo,
            "pouso e desarmamento automático",
            lambda msg: msg.get_type() == "HEARTBEAT" and not veiculo.motors_armed(),
            90,
        )
        print("Pouso e desarmamento confirmados.", flush=True)
    finally:
        pygame.quit()
        pousar_e_fechar(veiculo)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ensaio", action="store_true", help="Executar roteiro automatizado de bancada")
    parser.add_argument("--aguardar", action="store_true", help="Aguardar Enter antes de iniciar o ensaio")
    args = parser.parse_args()

    if args.ensaio:
        return executar_ensaio(args.aguardar)

    print("Aguardando o ArduCopter SITL em 127.0.0.1:14550...", flush=True)
    veiculo = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255)
    originais = {}
    try:
        if veiculo.wait_heartbeat(timeout=45) is None:
            raise RuntimeError("Sem resposta do SITL em 127.0.0.1:14550.")
        if veiculo.motors_armed():
            raise RuntimeError("Inicie o modo manual com o SITL desarmado.")
        # Guardados antes de alterar, para não deixar o SITL sem desarme automático.
        for nome in PARAMETROS_MANUAIS:
            originais[nome] = ler_parametro(veiculo, nome)
            configurar_parametro(veiculo, nome, 0)
        preparar_guided(veiculo)
        veiculo.mav.command_long_send(
            veiculo.target_system,
            veiculo.target_component,
            MAV.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            MAV.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
            500_000,
            0,
            0,
            0,
            0,
            0,
        )
        print("Modo manual pronto em GUIDED. Desarme pelo painel após o pouso.", flush=True)
        pilotar(veiculo)
    finally:
        pygame.quit()
        pousar_e_fechar(veiculo, depois=lambda: restaurar_parametros(veiculo, originais))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
