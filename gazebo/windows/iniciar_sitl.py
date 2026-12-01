"""Inicia o S500 dinâmico, ponte JSON e ArduCopter no ambiente Pixi Windows."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import psutil

RAIZ = Path(__file__).resolve().parents[2]
PASTA_SCRIPT = Path(__file__).resolve().parent


def processos_ativos(registro, pasta):
    if not registro.exists():
        return {}
    ativos = {}
    for nome, info in json.loads(registro.read_text(encoding="utf-8")).items():
        try:
            pid = info if isinstance(info, int) else info["pid"]
            proc = psutil.Process(pid)
            if isinstance(info, dict) and abs(proc.create_time() - info["criado"]) > 0.01:
                continue
            cmd = " ".join(proc.cmdline())
            if any(m in cmd for m in (str(pasta), str(RAIZ), "gz sim -g")):
                ativos[nome] = {"pid": pid, "criado": proc.create_time()}
        except psutil.Error:
            continue
    return ativos


def encerrar_ativos(ativos, registro):
    for info in ativos.values():
        try:
            proc = psutil.Process(info["pid"])
            for filho in proc.children(recursive=True):
                filho.terminate()
            proc.terminate()
        except psutil.Error:
            pass
    registro.write_text("{}", encoding="utf-8")


def argumentos_gui(pasta, pose_customizada, demonstracao_ou_manual):
    config = Path.home() / ".gz/sim/8/gui.config"
    if not config.exists():
        return []
    padrao = "5 -6 4.6 0 0.38 2.16" if demonstracao_ou_manual else "3 -3 2.8 0 0.3 2.35619449"
    pose = pose_customizada or padrao
    texto = re.sub(
        r"<camera_pose>.*?</camera_pose>",
        f"<camera_pose>{pose}</camera_pose>",
        config.read_text(encoding="utf-8"),
    ).replace('show_again="true"', 'show_again="false"')
    copia = pasta / "gui_voo.config"
    copia.write_text(texto, encoding="utf-8")
    return ["--gui-config", str(copia)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demonstracao", action="store_true", help="Painel ao vivo e voo iniciado por Enter")
    parser.add_argument("--ensaio", action="store_true", help="Executar ensaio automatizado e resumir sensores")
    parser.add_argument("--manual", action="store_true", help="Pilotagem manual com pouso de emergência e registro")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--controle", action="store_true", help="Abrir joystick gráfico de teclado; decola a 2 m")
    parser.add_argument("--painel-sensores", action="store_true", help="Abrir painel Pygame de leitura")
    parser.add_argument("--telemetria-local", action="store_true",
                        help="Faz o painel escutar em loopback e desativa as seriais TCP sem uso")
    parser.add_argument("--conectar", action="store_true", help="Usar os processos já iniciados")
    parser.add_argument("--parar", action="store_true", help="Encerrar somente os processos registrados desta sessão")
    parser.add_argument("--runtime", type=Path, default=Path.home() / "gz-s500")
    parser.add_argument("--pasta-sessao", type=Path, help="Diretório separado para processos e logs")
    parser.add_argument("--particao", default="s500_voo_local")
    parser.add_argument("--camera-gui", help="Pose inicial da câmera: x y z roll pitch yaw")
    parser.add_argument("--mundo", type=Path, help="SDF de voo gerado para um cenário específico")
    args = parser.parse_args()

    if args.manual and (args.ensaio or args.demonstracao or args.conectar or args.parar or args.controle):
        parser.error("Use --manual sozinho ou com --gui.")
    if args.demonstracao:
        args.ensaio = args.gui = True
    if args.manual:
        args.gui = True

    runtime = args.runtime
    if args.pasta_sessao:
        pasta = args.pasta_sessao.resolve()
    elif args.ensaio or args.manual:
        pasta = RAIZ / "resultados/voo"
    else:
        pasta = runtime / "voo"
    pasta.mkdir(exist_ok=True, parents=True)

    binario = runtime / "ardupilot/arducopter.exe"
    if not binario.is_file() or not shutil.which("gz"):
        parser.error("Binários SITL ou ambiente Gazebo ausentes; consulte gazebo/windows/README_voo.md")

    registro = pasta / "processos.json"
    ativos = processos_ativos(registro, pasta)
    if args.parar:
        encerrar_ativos(ativos, registro)
        print("Sessão de voo encerrada.")
        return 0
    if args.conectar:
        if not all(n in ativos for n in ("gazebo", "ponte", "sitl")):
            parser.error("Não há sessão completa ativa.")
    elif ativos:
        parser.error("Já há sessão ativa. Use --conectar ou --parar.")

    mundo = args.mundo.resolve() if args.mundo else pasta / "s500_voo.sdf"
    if not args.conectar:
        teste = subprocess.run(
            [str(binario), "--help"],
            cwd=pasta,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=10,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        if teste.returncode:
            mensagem = teste.stdout.decode(errors="replace")
            (pasta / "sitl-inicio.log").write_text(mensagem, encoding="utf-8")
            parser.exit(1, f"ArduCopter nao abriu: {mensagem}")
        if args.mundo and not mundo.is_file():
            parser.error(f"Mundo SDF não encontrado: {mundo}")
        if not args.mundo:
            spec = importlib.util.spec_from_file_location("mundo_voo", PASTA_SCRIPT / "gerar_mundo_voo.py")
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            mod.gerar(mundo)

    env = os.environ.copy()
    env.update(
        GZ_PARTITION=args.particao,
        GZ_SIM_RESOURCE_PATH=(RAIZ / "gazebo/modelos").as_posix(),
        QT_OPENGL="desktop",
        QT_OPENGL_DLL=str(Path(env["CONDA_PREFIX"]) / "Library/bin/opengl32.dll"),
        GALLIUM_DRIVER="llvmpipe",
        QSG_RENDER_LOOP="basic",
    )
    gz = [shutil.which("ruby"), str(Path(shutil.which("gz")).with_suffix(""))]
    processos = dict(ativos)
    filhos = {}

    def iniciar(nome, comando, *, cwd=pasta):
        if nome in ativos:
            return
        flags = subprocess.CREATE_NEW_CONSOLE if nome == "controle" else subprocess.CREATE_NO_WINDOW
        with (pasta / f"{nome}.log").open("w", encoding="utf-8") as log:
            proc = subprocess.Popen(
                comando,
                cwd=cwd,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                creationflags=flags,
            )
        if proc.poll() is not None:
            parser.error(f"{nome} encerrou ao iniciar. Consulte {pasta}/{nome}.log")
        filhos[nome] = proc
        processos[nome] = {"pid": proc.pid, "criado": psutil.Process(proc.pid).create_time()}
        registro.write_text(json.dumps(processos, indent=2), encoding="utf-8")

    if not args.conectar:
        iniciar("gazebo", gz + ["sim", "-r", "-s", "-v", "4", str(mundo)])
        iniciar("ponte", [sys.executable, str(RAIZ / "python/comunicacao/ponte_gazebo_json.py")])
        pasta_sitl = pasta / "sitl-manual" if args.manual else pasta
        pasta_sitl.mkdir(exist_ok=True)
        seriais = ["--serial1", "tcp:1"]
        if args.telemetria_local:
            destino = "tcpclient:127.0.0.1:5761" if args.painel_sensores else "none:1"
            seriais = ["--serial1", destino, "--serial2", "none:2"]
        iniciar(
            "sitl",
            [
                str(binario),
                "--model", "JSON",
                "--rate", "100",
                "--speedup", "1",
                "--home", "-5.36,-49.12,100,0",
                "--defaults", str(PASTA_SCRIPT / "s500_sitl.parm"),
                "--serial0", "udpclient:127.0.0.1:14550",
            ] + seriais,
            cwd=pasta_sitl,
        )

    if args.gui:
        iniciar(
            "gui",
            gz + ["sim", "-g", "--render-engine-gui", "ogre"]
            + argumentos_gui(pasta, args.camera_gui, args.demonstracao or args.manual),
        )

    if args.ensaio or args.manual:
        inicio_registro = time.time()
        fim_ensaio = pasta / "fim-ensaio"
        fim_ensaio.unlink(missing_ok=True)
        registrar = [
            sys.executable,
            "-B",
            "-u",
            str(RAIZ / "python/tarefas/testes/registrar_sensores.py"),
            "--segundos", "0" if args.demonstracao or args.manual else "330",
            "--ate", str(fim_ensaio),
            "--particao", args.particao,
            "--saida", str(pasta),
        ]
        if args.demonstracao or args.manual:
            registrar.append("--painel")
        iniciar("registro", registrar)
    elif args.painel_sensores:
        painel = [sys.executable, "-B", "-u", str(RAIZ / "python/controle/painel_sensores.py")]
        if args.telemetria_local:
            painel.append("--escutar-telemetria-local")
        iniciar("painel", painel)

    if args.manual:
        iniciar("controle", [sys.executable, "-B", "-u", str(RAIZ / "python/controle/joystick_manual.py")])
    elif args.ensaio:
        comando = [sys.executable, "-B", "-u", str(RAIZ / "python/controle/joystick_manual.py"), "--ensaio"]
        if args.demonstracao:
            comando.append("--aguardar")
        iniciar("controle", comando)
    elif args.controle:
        iniciar("controle", [sys.executable, "-u", str(RAIZ / "python/controle/joystick_gui.py")])

    print("Sessão SITL iniciada. Logs:", pasta)
    print("MAVLink: saída UDP 127.0.0.1:14550; TCP secundário 127.0.0.1:5761.")
    if not (args.ensaio or args.manual):
        return 0

    try:
        limite = float("inf") if args.manual else time.monotonic() + 390
        while filhos["controle"].poll() is None and time.monotonic() < limite:
            for nome in ("gazebo", "ponte", "sitl", "registro"):
                if filhos[nome].poll() is not None:
                    raise RuntimeError(f"{nome} encerrou. Consulte {pasta / nome}.log")
            time.sleep(0.5)
        if filhos["controle"].poll() != 0:
            raise RuntimeError(f'Ensaio incompleto. Consulte {pasta / "controle.log"}')
        if args.demonstracao and sys.stdin.isatty():
            try:
                input("Voo encerrado. Pare a gravação no OBS e pressione Enter aqui para fechar o Gazebo e o painel. ")
            except EOFError:
                pass
    finally:
        fim_ensaio.touch()
        try:
            codigo = filhos["registro"].wait(timeout=65)
            if codigo:
                print(f"Registro encerrou com código {codigo}. Consulte registro.log.")
        finally:
            for processo in reversed(list(filhos.values())):
                if processo.poll() is None:
                    processo.terminate()
            registro.write_text("{}", encoding="utf-8")

    if args.manual:
        return 0

    gravacoes = [arq for arq in pasta.glob("sensores-*.jsonl") if arq.stat().st_mtime >= inicio_registro]
    if not gravacoes:
        raise RuntimeError("Nenhum registro gravado pelo ensaio.")
    arquivo = max(gravacoes, key=lambda arq: arq.stat().st_mtime)
    resultado = subprocess.run(
        [sys.executable, "-B", str(RAIZ / "python/tarefas/testes/registrar_sensores.py"), "--avaliar", str(arquivo)],
        env=env,
        check=False,
    )
    return resultado.returncode


if __name__ == "__main__":
    sys.exit(main())
