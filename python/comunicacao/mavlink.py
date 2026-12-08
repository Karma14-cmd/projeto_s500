"""Inicialização com prazos, telemetria e pouso de segurança para o SITL local."""
import atexit
import sys
import time
from pymavlink import mavutil

PRAZO_POUSO_S = 90


def heartbeat(veiculo):
    mav = mavutil.mavlink
    veiculo.mav.heartbeat_send(mav.MAV_TYPE_GCS,mav.MAV_AUTOPILOT_INVALID,0,0,0)


def aguardar(veiculo, descricao, condicao, prazo=45):
    limite=time.monotonic()+prazo
    ultimo=0
    while time.monotonic()<limite:
        if time.monotonic()-ultimo>1:
            heartbeat(veiculo)
            ultimo=time.monotonic()
        msg=veiculo.recv_match(blocking=True,timeout=.2)
        if msg and msg.get_type()=='STATUSTEXT':
            print(msg.text,flush=True)
        if msg and condicao(msg):
            return msg
    raise TimeoutError(f'Tempo esgotado: {descricao}')


def _heartbeat_do_veiculo(veiculo, msg):
    return (msg.get_type() == 'HEARTBEAT'
            and msg.get_srcSystem() == veiculo.target_system
            and msg.type != mavutil.mavlink.MAV_TYPE_GCS)


def pousar_se_armado(veiculo, prazo=PRAZO_POUSO_S):
    """Comanda LAND se o S500 estiver armado em GUIDED e espera o desarme.

    Um modo escolhido fora do script (LOITER, RTL...) é preservado: o piloto
    pode ter assumido o controle. Devolve True se o drone terminou desarmado.
    """
    try:
        aguardar(veiculo, 'heartbeat do autopiloto',
                 lambda msg: _heartbeat_do_veiculo(veiculo, msg), 3)
    except TimeoutError:
        print('Pouso de segurança: sem heartbeat; estado do S500 desconhecido.',
              file=sys.stderr, flush=True)
        return False
    if not veiculo.motors_armed():
        return True
    if veiculo.flightmode not in ('GUIDED', 'LAND'):
        print(f'Pouso de segurança: S500 armado em {veiculo.flightmode}; '
              'modo externo preservado.', file=sys.stderr, flush=True)
        return False
    print('Pouso de segurança: script encerrado com o S500 armado -> LAND.',
          file=sys.stderr, flush=True)

    def pousado(msg):
        if not _heartbeat_do_veiculo(veiculo, msg):
            return False
        if veiculo.flightmode == 'GUIDED':
            veiculo.set_mode_apm('LAND')  # reenvia até o modo ser aceito
        return not veiculo.motors_armed()

    veiculo.set_mode_apm('LAND')
    aguardar(veiculo, 'pouso de segurança e desarme', pousado, prazo)
    print('Pouso de segurança: S500 pousado e desarmado.', file=sys.stderr, flush=True)
    return True


def pousar_e_fechar(veiculo, prazo=PRAZO_POUSO_S, antes=None, depois=None):
    """Pousa se preciso e fecha a conexão; nunca levanta exceção.

    ``antes`` roda antes do pouso (ex.: parar threads de comando) e ``depois``
    roda com o drone já no chão, antes de fechar (ex.: restaurar parâmetros).
    """
    try:
        if antes is not None:
            antes()
        pousar_se_armado(veiculo, prazo)
    except BaseException as erro:  # inclui Ctrl+C durante a espera; LAND já foi enviado
        print(f'Pouso de segurança não confirmado: {erro!r}', file=sys.stderr, flush=True)
    try:
        if depois is not None:
            depois()
    except BaseException as erro:
        print(f'Finalização após o pouso falhou: {erro!r}', file=sys.stderr, flush=True)
    finally:
        veiculo.close()


def registrar_pouso_ao_sair(veiculo, antes=None, depois=None, prazo=PRAZO_POUSO_S):
    """Pouso de segurança para scripts escritos no nível do módulo.

    Usa ``atexit``: roda no fim normal, em erro não tratado e em Ctrl+C. Em
    scripts com função principal, chame ``pousar_e_fechar`` num ``finally``.
    """
    atexit.register(pousar_e_fechar, veiculo, prazo, antes, depois)


def ler_parametro(veiculo, nome, prazo=6):
    veiculo.mav.param_request_read_send(veiculo.target_system, veiculo.target_component,
                                        nome.encode('ascii'), -1)
    msg = aguardar(veiculo, f'leitura de {nome}',
                   lambda x: x.get_type() == 'PARAM_VALUE'
                   and x.param_id.rstrip('\x00') == nome, prazo)
    return msg.param_value


def conectar_e_decolar(conexao, altura):
    """Prepara o voo simulado; não força armamento nem desabilita verificações."""
    if conexao not in ('udp:127.0.0.1:14550','udpin:127.0.0.1:14550'):
        raise ValueError('Este inicializador é restrito ao SITL local em UDP 14550.')
    m=mavutil.mavlink_connection(conexao)
    mav=mavutil.mavlink
    print('Aguardando SITL local...',flush=True)
    if m.wait_heartbeat(timeout=30) is None:
        m.close()
        raise TimeoutError('Sem heartbeat: inicie gazebo/windows/iniciar_sitl.py')
    m.mav.request_data_stream_send(m.target_system,m.target_component,mav.MAV_DATA_STREAM_ALL,10,1)
    try:
        print('Aguardando estimador de posição/GPS...',flush=True)
        aguardar(m,'posição válida no EKF',lambda x:x.get_type()=='EKF_STATUS_REPORT' and x.flags&19==19,120)
        m.set_mode_apm('GUIDED')
        aguardar(m,'modo GUIDED',lambda x:x.get_type()=='HEARTBEAT' and m.flightmode=='GUIDED')
        m.mav.command_long_send(m.target_system,m.target_component,mav.MAV_CMD_COMPONENT_ARM_DISARM,0,1,0,0,0,0,0,0)
        aguardar(m,'armamento',lambda x:x.get_type()=='HEARTBEAT' and m.motors_armed(),30)
        print(f'Decolando para {altura:.1f} m...',flush=True)
        m.mav.command_long_send(m.target_system,m.target_component,mav.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,0,altura)
        aguardar(m,'decolagem',lambda x:x.get_type()=='GLOBAL_POSITION_INT' and x.relative_alt/1000>=altura-.2,60)
        return m
    except BaseException:  # inclui Ctrl+C durante a decolagem
        pousar_e_fechar(m)
        raise
