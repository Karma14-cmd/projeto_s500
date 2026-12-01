"""Registra os tópicos do Gazebo, a telemetria do SITL e avalia ensaios de voo."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ / "python"))

from controle.leitura_infravermelho_s500 import distancia_valida


def salvar_ppm(caminho, frame):
    cabecalho = f"P6\n{frame.width} {frame.height}\n255\n".encode("ascii")
    caminho.write_bytes(cabecalho + frame.data)


def converter_ppm_para_png(ffmpeg, snapshot):
    if not snapshot.exists():
        return
    convertido = subprocess.run(
        [
            ffmpeg,
            "-hide_banner",
            "-loglevel",
            "error",
            "-i",
            str(snapshot),
            "-frames:v",
            "1",
            str(snapshot.with_suffix(".png")),
        ],
        creationflags=subprocess.CREATE_NO_WINDOW,
        check=False,
    )
    if convertido.returncode == 0:
        snapshot.unlink()


def abrir_gravador_video(ffmpeg, frame, destino):
    return subprocess.Popen(
        [
            ffmpeg,
            "-hide_banner",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            f"{frame.width}x{frame.height}",
            "-framerate",
            "5",
            "-i",
            "pipe:0",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "ultrafast",
            "-pix_fmt",
            "yuv420p",
            str(destino),
        ],
        stdin=subprocess.PIPE,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )


def avaliar(registro):
    linhas = [json.loads(line) for line in registro.read_text(encoding="utf-8").splitlines() if line.strip()]
    gz = [row["gazebo"] for row in linhas]
    sitl = [row["sitl"] for row in linhas]

    def valores(amostras, *caminho):
        for item in amostras:
            for chave in caminho:
                item = item.get(chave) if isinstance(item, dict) else None
            if isinstance(item, (float, int)) and math.isfinite(item):
                yield item

    def variacao(amostras, *caminho):
        dados = list(valores(amostras, *caminho))
        return None if not dados else max(dados) - min(dados)

    altitudes = list(valores(sitl, "GLOBAL_POSITION_INT", "relative_alt"))
    armado = [bool(valor & 128) for valor in valores(sitl, "HEARTBEAT", "base_mode")]
    quadros = {row["camera"]["hash"] for row in gz if "camera" in row}
    medida = {
        "imu_aceleracao_x_m_s2": variacao(gz, "imu", "linear_acceleration", "x"),
        "imu_aceleracao_y_m_s2": variacao(gz, "imu", "linear_acceleration", "y"),
        "imu_aceleracao_z_m_s2": variacao(gz, "imu", "linear_acceleration", "z"),
        "imu_giro_z_rad_s": variacao(gz, "imu", "angular_velocity", "z"),
        "gps_latitude_graus": variacao(gz, "gps", "latitude_deg"),
        "gps_longitude_graus": variacao(gz, "gps", "longitude_deg"),
        "bussola_x_gauss": variacao(gz, "bussola", "field_tesla", "x"),
        "barometro_pa": variacao(gz, "barometro", "pressure"),
        "tf_luna_m": variacao(gz, "tf_luna", "distancia_valida_m"),
        "camera_quadros_distintos": len(quadros),
        "sitl_rumo_rad": variacao(sitl, "ATTITUDE", "yaw"),
        "sitl_pressao_hpa": variacao(sitl, "SCALED_PRESSURE", "press_abs"),
    }
    amplitude_acel = max(medida[f"imu_aceleracao_{eixo}_m_s2"] or 0 for eixo in "xyz")
    aprovacao = {
        "voo": bool(altitudes and max(altitudes) >= 1800 and altitudes[-1] < 350 and any(armado) and not armado[-1]),
        "imu": amplitude_acel > 0.1 and (medida["imu_giro_z_rad_s"] or 0) > 0.05,
        "gps": max(medida["gps_latitude_graus"] or 0, medida["gps_longitude_graus"] or 0) > 1e-6,
        "bussola": (medida["bussola_x_gauss"] or 0) > 0.001,
        "barometro": (medida["barometro_pa"] or 0) > 5,
        "tf_luna": (medida["tf_luna_m"] or 0) > 0.25,
        "camera": len(quadros) >= 3,
    }
    return {
        "amostras": len(linhas),
        "altitude_maxima_sitl_m": max(altitudes) / 1000 if altitudes else None,
        "mensagens_sitl": sorted(set().union(*sitl)),
        "variacoes_observadas": medida,
        "criterios_minimos": aprovacao,
        "aprovado": all(aprovacao.values()),
    }


def registrar(args):
    from google.protobuf.json_format import MessageToDict
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.magnetometer_pb2 import Magnetometer
    from gz.msgs10.navsat_pb2 import NavSat
    from gz.transport13 import Node
    from pymavlink import mavutil

    os.environ["GZ_PARTITION"] = args.particao
    output = args.saida.resolve()
    output.mkdir(exist_ok=True, parents=True)
    lock = threading.Lock()
    latest = {}
    image = None

    def receive(name, message):
        nonlocal image
        with lock:
            if name == "camera":
                image = message
                return
            data = MessageToDict(message, preserving_proto_field_name=True)
            if name == "tf_luna":
                data["distancia_valida_m"] = distancia_valida(message)
            latest[name] = data

    node = Node()
    topicos = (
        ("imu", "imu", IMU),
        ("gps", "gps", NavSat),
        ("bussola", "bussola", Magnetometer),
        ("barometro", "barometro", FluidPressure),
        ("tf_luna", "infravermelho/scan", LaserScan),
        ("camera", "camera", Image),
    )
    for name, topic, msg in topicos:
        if not node.subscribe(msg, f"/s500/{topic}", lambda data, name=name: receive(name, data)):
            raise RuntimeError(f"Falha ao assinar {topic}")

    sitl = mavutil.mavlink_connection("tcp:127.0.0.1:5761", source_system=254, retries=25)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    if sitl.wait_heartbeat(timeout=50) is None:
        sitl.close()
        raise RuntimeError("SITL sem heartbeat")

    mav = mavutil.mavlink
    sitl.mav.request_data_stream_send(sitl.target_system, sitl.target_component, mav.MAV_DATA_STREAM_ALL, 10, 1)
    types = ["HEARTBEAT", "ATTITUDE", "GPS_RAW_INT", "SCALED_PRESSURE", "RAW_IMU", "GLOBAL_POSITION_INT"]
    painel = None
    if args.painel:
        types.append("EKF_STATUS_REPORT")
        from controle.painel_sensores import PainelSensores

        painel = PainelSensores()

    start = time.monotonic()
    primeiro_quadro_em = None
    ultimo_tempo_imagem = None
    video = None
    ffmpeg = shutil.which("ffmpeg")
    quadro_inicial = output / f"camera-{stamp}.ppm"
    quadro_final = output / f"camera-final-{stamp}.ppm"
    arquivo_jsonl = output / f"sensores-{stamp}.jsonl"

    print("Registrando sensores. Ctrl+C encerra o registro.", flush=True)
    try:
        with arquivo_jsonl.open("w", encoding="utf-8") as stream:
            while not args.ate or not args.ate.exists():
                elapsed = time.monotonic() - start
                if args.segundos and elapsed >= args.segundos:
                    break

                limite_leitura = time.monotonic() + 0.03
                while time.monotonic() < limite_leitura and sitl.recv_msg() is not None:
                    pass
                sitl_data = {kind: sitl.messages[kind].to_dict() for kind in types if kind in sitl.messages}

                with lock:
                    gazebo = latest.copy()
                    frame = image

                if painel and not painel.atualizar(gazebo, sitl_data, frame):
                    painel = None

                if frame is not None:
                    tempo_sim = frame.header.stamp.sec + frame.header.stamp.nsec / 1e9
                    gazebo["camera"] = {
                        "largura": frame.width,
                        "altura": frame.height,
                        "tempo_simulado": tempo_sim,
                        "hash": hashlib.blake2s(frame.data, digest_size=8).hexdigest(),
                    }
                    if len(frame.data) == frame.width * frame.height * 3:
                        if ffmpeg and ultimo_tempo_imagem != tempo_sim:
                            if video is None:
                                video = abrir_gravador_video(ffmpeg, frame, output / f"camera-{stamp}.mp4")
                            video.stdin.write(frame.data)
                            ultimo_tempo_imagem = tempo_sim
                        if primeiro_quadro_em is None:
                            primeiro_quadro_em = time.monotonic()
                            salvar_ppm(quadro_inicial, frame)
                        elif time.monotonic() - primeiro_quadro_em > 5:
                            salvar_ppm(quadro_final, frame)

                stream.write(json.dumps({"tempo_s": round(elapsed, 3), "gazebo": gazebo, "sitl": sitl_data}) + "\n")
                stream.flush()
                time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        sitl.close()
        if painel:
            import pygame

            pygame.quit()
        if video:
            try:
                video.stdin.close()
            finally:
                if video.wait(timeout=15):
                    raise RuntimeError("Falha ao salvar o clipe da câmera")
        if ffmpeg:
            converter_ppm_para_png(ffmpeg, quadro_inicial)
            converter_ppm_para_png(ffmpeg, quadro_final)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--avaliar", type=Path, help="Avalia um arquivo sensores-*.jsonl existente")
    parser.add_argument("--segundos", type=int, default=90, help="0 aguarda o arquivo de --ate")
    parser.add_argument("--ate", type=Path)
    parser.add_argument("--painel", action="store_true")
    parser.add_argument("--particao", default=os.environ.get("GZ_PARTITION", "s500_voo_local"))
    parser.add_argument("--saida", type=Path, default=RAIZ / "resultados/voo")
    args = parser.parse_args()

    if args.avaliar:
        dados = avaliar(args.avaliar)
        destino = args.avaliar.with_suffix(".resumo.json")
        destino.write_text(json.dumps(dados, indent=2), encoding="utf-8")
        print(f"Resultado do ensaio: {destino}")
        return 0 if dados["aprovado"] else 1

    if args.segundos < 0 or (args.segundos == 0 and args.ate is None):
        parser.error("Use um tempo positivo ou --segundos 0 com --ate.")
    return registrar(args)


if __name__ == "__main__":
    raise SystemExit(main())
