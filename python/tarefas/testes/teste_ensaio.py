"""Testes unitários da leitura do TF-Luna, rampa GUIDED e avaliação de ensaio."""
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

RAIZ = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RAIZ / "python"))
sys.path.insert(0, str(RAIZ / "python/tarefas/testes"))

from controle.joystick_manual import aproximar
from controle.leitura_infravermelho_s500 import distancia_valida
from registrar_sensores import avaliar


class TesteBancadaSensores(unittest.TestCase):
    def test_leituras_tf_luna(self):
        casos = [
            ([1.405, 1.4, 1.41], 0.2, 8.0, 1.4),
            ([0.2], 0.2, 8.0, 0.2),
            ([8.0], 0.2, 8.0, 8.0),
            ([1.0, math.inf], 0.2, 8.0, 1.0),
            ([], 0.2, 8.0, None),
            ([math.inf], 0.2, 8.0, None),
            ([-math.inf, 1.0], 0.2, 8.0, None),
            ([math.nan, 1.0], 0.2, 8.0, None),
            ([0.1, 1.0], 0.2, 8.0, None),
            ([8.01], 0.2, 8.0, None),
            ([1.0], 0.0, 8.0, None),
            ([1.0], 8.0, 0.2, None),
            ([1.0], 0.2, math.inf, None),
        ]
        for raios, minimo, maximo, esperado in casos:
            with self.subTest(raios=raios, minimo=minimo, maximo=maximo):
                msg = SimpleNamespace(ranges=raios, range_min=minimo, range_max=maximo)
                self.assertEqual(distancia_valida(msg), esperado)

    def test_aproximar_rampa(self):
        self.assertAlmostEqual(aproximar(0.0, 2.0, 2.5, 0.1), 0.25)
        self.assertAlmostEqual(aproximar(1.9, 2.0, 2.5, 0.1), 2.0)
        self.assertAlmostEqual(aproximar(0.0, -2.0, 2.5, 0.1), -0.25)

    def test_avaliar_registro_aprovado(self):
        amostras = [
            {
                "tempo_s": 0.0,
                "gazebo": {
                    "imu": {"linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.8}, "angular_velocity": {"z": 0.0}},
                    "gps": {"latitude_deg": -5.360000, "longitude_deg": -49.120000},
                    "bussola": {"field_tesla": {"x": 0.20}},
                    "barometro": {"pressure": 101325.0},
                    "tf_luna": {"distancia_valida_m": 0.25},
                    "camera": {"hash": "h1"},
                },
                "sitl": {"GLOBAL_POSITION_INT": {"relative_alt": 0}, "HEARTBEAT": {"base_mode": 128}},
            },
            {
                "tempo_s": 10.0,
                "gazebo": {
                    "imu": {"linear_acceleration": {"x": 0.5, "y": 0.0, "z": 11.2}, "angular_velocity": {"z": 0.4}},
                    "gps": {"latitude_deg": -5.359980, "longitude_deg": -49.119995},
                    "bussola": {"field_tesla": {"x": 0.35}},
                    "barometro": {"pressure": 101300.0},
                    "tf_luna": {"distancia_valida_m": 2.10},
                    "camera": {"hash": "h2"},
                },
                "sitl": {"GLOBAL_POSITION_INT": {"relative_alt": 2100}, "HEARTBEAT": {"base_mode": 128}},
            },
            {
                "tempo_s": 20.0,
                "gazebo": {
                    "imu": {"linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.8}, "angular_velocity": {"z": 0.0}},
                    "gps": {"latitude_deg": -5.359980, "longitude_deg": -49.119995},
                    "bussola": {"field_tesla": {"x": 0.35}},
                    "barometro": {"pressure": 101324.0},
                    "tf_luna": {"distancia_valida_m": 0.25},
                    "camera": {"hash": "h3"},
                },
                "sitl": {"GLOBAL_POSITION_INT": {"relative_alt": 50}, "HEARTBEAT": {"base_mode": 0}},
            },
        ]
        with tempfile.TemporaryDirectory() as tmp:
            arq = Path(tmp) / "sensores.jsonl"
            arq.write_text("\n".join(json.dumps(x) for x in amostras), encoding="utf-8")
            resumo = avaliar(arq)
            self.assertTrue(resumo["aprovado"])
            self.assertEqual(resumo["amostras"], 3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
