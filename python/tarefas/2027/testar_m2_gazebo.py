"""Valida a arena M2 com painéis e executa a rota declarada no Gazebo + SITL."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import time

from m2_barreiras import QUANTIDADE_PADRAO
from m2_rotas import ROTAS
from voar_m2_r2 import main as voar

PASTA = Path(__file__).resolve().parent
RAIZ = PASTA.parents[2]
INICIADOR = RAIZ / "gazebo/windows/iniciar_sitl.py"
ROTA_DEMONSTRACAO = "R7"


def conferir_portas(*, painel=False):
    portas = [(9002, socket.SOCK_DGRAM, "UDP"), (14550, socket.SOCK_DGRAM, "UDP")]
    if painel:
        portas.append((5761, socket.SOCK_STREAM, "TCP"))
    for porta, tipo, protocolo in portas:
        with socket.socket(socket.AF_INET, tipo) as conexao:
            conexao.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            try:
                conexao.bind(("127.0.0.1", porta))
            except OSError as erro:
                raise RuntimeError(f"{protocolo} {porta} indisponível. Confira se há outra sessão SITL aberta.") from erro


def conferir_processos(pasta, nomes):
    import psutil

    dados = json.loads((pasta / "processos.json").read_text(encoding="utf-8"))
    for nome in nomes:
        try:
            registro = dados[nome]
            processo = psutil.Process(registro["pid"])
            if abs(processo.create_time() - registro["criado"]) < .01 and processo.is_running():
                continue
        except (KeyError, psutil.Error):
            pass
        raise RuntimeError(f"O processo {nome} encerrou. Consulte {pasta / (nome + '.log')}")


def listar_rotas():
    print("\nRotas da M2")
    for rota, (zonas, _) in ROTAS.items():
        print(f"  {rota[1:]}: {' → '.join(zonas)}")


def selecionar_rota():
    listar_rotas()
    while True:
        try:
            numero = input("Escolha 1 a 8 para decolar, ou 0 para cancelar: ").strip()
        except EOFError:
            return None
        if numero == "0":
            return None
        rota = f"R{numero}"
        if rota in ROTAS:
            return rota
        print("Digite um número de 1 a 8 ou 0.")


def conferir_cenario(mundo):
    """Lê o resumo dos painéis gerado junto com o SDF, só para relatório."""
    resumo = mundo.with_suffix(".json")
    if not resumo.is_file():
        return {"semente": None, "barreiras": 0, "paineis": []}
    return json.loads(resumo.read_text(encoding="utf-8"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, default=Path.home() / "gz-s500")
    parser.add_argument("--sem-janela", action="store_true", help="Roda o servidor sem abrir o Gazebo gráfico ou o painel")
    parser.add_argument("--so-preparar", action="store_true", help="Gera o cenário e verifica o SDF")
    parser.add_argument("--rota", choices=ROTAS, help="Seleciona a rota antecipadamente para executar sem o menu")
    parser.add_argument("--barreiras", type=int, choices=range(QUANTIDADE_PADRAO + 1),
                        default=QUANTIDADE_PADRAO,
                        help="Total de painéis: 0 desativa; 1 é só o gabarito na S–C")
    parser.add_argument("--semente", type=int, help="Semente do sorteio; sem ela, sorteia e registra")
    args = parser.parse_args()

    ruby, gz = shutil.which("ruby"), shutil.which("gz")
    if not ruby or not gz:
        parser.error("Execute este script dentro do ambiente Pixi do S500.")

    saida = RAIZ / "resultados/m2-voos"
    saida.mkdir(exist_ok=True, parents=True)
    prefixo = datetime.now().strftime("%Y%m%d-%H%M%S-")
    pasta = Path(tempfile.mkdtemp(prefix=prefixo, dir=saida))
    mundo = pasta / "mundo_m2.sdf"
    particao = f"s500_m2_{pasta.name}"
    os.environ["GZ_PARTITION"] = particao
    print(f"Resultados deste ensaio: {pasta}", flush=True)

    python = [sys.executable, "-B", "-u"]
    iniciar = python + [str(INICIADOR), "--runtime", str(args.runtime.resolve()),
                        "--pasta-sessao", str(pasta), "--particao", particao]
    parametros = ["--mundo", str(mundo), "--telemetria-local"]
    processos_voo = ["gazebo", "ponte", "sitl"]
    nomes = processos_voo.copy()
    if not args.sem_janela:
        parametros += ["--gui", "--camera-gui", "9 9 17 0 1.5707 1.57079633", "--painel-sensores"]
        nomes += ["gui", "painel"]

    try:
        gerar = python + [str(PASTA / "gerar_cenario.py"), "m2", "--barreiras", str(args.barreiras),
                          "--saida", str(mundo)]
        if args.semente is not None:
            gerar += ["--semente", str(args.semente)]
        subprocess.run(gerar, check=True)
        subprocess.run([ruby, str(Path(gz).with_suffix("")), "sdf", "-k", str(mundo)], check=True)

        cenario = conferir_cenario(mundo)
        print(f"Semente do cenário: {cenario['semente']} | painéis: {len(cenario['paineis'])}", flush=True)
        rota = args.rota
        if args.so_preparar:
            # As coordenadas ficam no manifesto; o terminal só as mostra no preparo.
            for painel in cenario["paineis"]:
                marca = " (gabarito)" if painel["gabarito"] else ""
                print(f"  {''.join(painel['zonas'])} centro {painel['centro']}{marca}", flush=True)
            listar_rotas()
            return voar(["--rota", rota or ROTA_DEMONSTRACAO, "--semente", str(cenario["semente"])])

        conferir_portas(painel=not args.sem_janela)
        subprocess.run(iniciar + parametros, check=True)
        time.sleep(2)
        conferir_processos(pasta, nomes)
        rota = rota or selecionar_rota()
        if rota is None:
            print("Ensaio cancelado antes da decolagem.")
            return 0

        conferir_processos(pasta, processos_voo)
        arquivo = pasta / f"m2_{rota.lower()}_voo.jsonl"
        argumentos = ["--executar", "--rota", rota, "--semente", str(cenario["semente"]),
                      "--log", str(arquivo)]
        if cenario["barreiras"]:
            argumentos.append("--exigir-ultrassons")
        return voar(argumentos)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as erro:
        print(f"Falha no ensaio: {erro}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Ensaio interrompido.", file=sys.stderr)
        return 130
    finally:
        if (pasta / "processos.json").is_file():
            subprocess.run(iniciar + ["--parar"], check=False)


if __name__ == "__main__":
    sys.exit(main())
